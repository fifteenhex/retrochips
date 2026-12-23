/*
 * scn2681_shim.cpp - retrochips_scn2681.h over the verilated SCN2681 core.
 *
 * Plumbing only; the chip is rtl/scn2681/, built with SYNC_INPUTS = 0 (the
 * host is synchronous, so a pin set here is the level the next X1 sees).
 * One X1 period is one core clock with x1_en; a register access is one
 * core clock with stb and no x1_en.
 *
 * The far ends are a transmitter on RxD and a receiver on TxD, each
 * timed in X1 periods from the line's baud rate (or from the guest's own
 * BRG divisor, read from a shadow of the register writes that pass through
 * here, when the line follows the guest).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_scn2681.h"
#include "Vscn2681.h"
#include "verilated.h"
#include <cmath>

namespace {

// BRG 16X divisors of X1 (data sheet p. 2-198 and Table 3, p. 2-201)
const int div_set1[13] = {4608, 2096, 1712, 1152, 768, 384, 192, 220, 96, 48, 32, 24, 6};
const int div_set2[13] = {3072, 2096, 1712, 1536, 768, 384, 192, 115, 96, 48, 128, 24, 12};

struct Fmt { double bit; int bits, par, stop; bool ok; };
struct Seg { uint8_t level; uint32_t ticks; };
struct Item { uint8_t kind; uint8_t byte; uint32_t ticks; };   // kind 0 byte, 1 idle, 2 break

int parity_of(unsigned v, const Fmt &f) {
    int ones = 0;
    for (int i = 0; i < f.bits; i++) ones += (v >> i) & 1;
    switch (f.par) {
    case RETROCHIPS_SCN2681_PAR_EVEN: return ones & 1;
    case RETROCHIPS_SCN2681_PAR_ODD: return !(ones & 1);
    case RETROCHIPS_SCN2681_PAR_MARK: return 1;
    default: return 0;
    }
}

}  // namespace

struct Chan {
    RetrochipsScn2681Line far;
    uint8_t mr1, mr2, csr, ptr;     // shadows of the guest's writes
    int rxd_level;
    // RxD: the far end's transmitter
    Item q[256];
    unsigned q_head, q_n;
    Seg segs[16];
    int nseg, seg;
    uint32_t left;
    bool busy;
    // TxD: the far end's receiver
    int st;                         // 0 idle (armed when 1 seen), 1 in a character, 2 wait for mark
    bool armed;
    uint64_t t;
    Fmt f;
    unsigned k, data;
    int par;
    uint8_t out_b[256], out_f[256];
    unsigned out_head, out_n;
};

struct RetrochipsScn2681 {
    Vscn2681 *m;
    uint64_t ticks;
    uint32_t x1_hz;
    uint8_t acr;
    Chan ch[2];
};

// one core clock. The strobes are cleared afterwards without an eval: the
// next edge's clk = 0 evaluation settles them before its rising edge, and
// everything that reads an output (peek, get_pins, irq) evaluates first.
static void edge(RetrochipsScn2681 *d) {
    Vscn2681 *m = d->m;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->x1_en = 0; m->stb = 0; m->cs = 0;
}

static Fmt fmt_of(const RetrochipsScn2681 *d, int c, bool rx) {
    const Chan &h = d->ch[c];
    Fmt f{};
    if (h.far.baud) {
        f.bit = (double)d->x1_hz / h.far.baud;
        f.bits = h.far.bits < 5 ? 5 : h.far.bits > 8 ? 8 : h.far.bits;
        f.par = h.far.parity;
        f.stop = h.far.stop == 2 ? 2 : 1;
        f.ok = true;
        return f;
    }
    int code = rx ? h.csr >> 4 : h.csr & 15;
    if (code >= 13) return f;
    f.bit = 16.0 * ((d->acr & 0x80) ? div_set2[code] : div_set1[code]);
    f.bits = 5 + (h.mr1 & 3);
    int pm = (h.mr1 >> 3) & 3, t = (h.mr1 >> 2) & 1;
    if (pm == 0) f.par = t ? RETROCHIPS_SCN2681_PAR_ODD : RETROCHIPS_SCN2681_PAR_EVEN;
    else if (pm == 2) f.par = RETROCHIPS_SCN2681_PAR_NONE;
    else f.par = t ? RETROCHIPS_SCN2681_PAR_MARK : RETROCHIPS_SCN2681_PAR_SPACE;
    f.stop = (h.mr2 & 15) >= 8 ? 2 : 1;
    f.ok = true;
    return f;
}

static void set_rxd(RetrochipsScn2681 *d, int c, int level) {
    if (c) d->m->rxdb = level; else d->m->rxda = level;
}

// the length in X1 periods of bits [k, k + n) of a character
static uint32_t span(double bit, int k, int n) {
    return (uint32_t)(std::floor((k + n) * bit) - std::floor(k * bit));
}

static void in_start(RetrochipsScn2681 *d, int c) {
    Chan &h = d->ch[c];
    const Item &it = h.q[h.q_head];
    int n = 0;
    if (it.kind == 1) {
        h.segs[n++] = {1, it.ticks};
    } else if (it.kind == 2) {
        h.segs[n++] = {0, it.ticks};
    } else {
        Fmt f = fmt_of(d, c, true);
        int k = 0;
        h.segs[n++] = {0, span(f.bit, k++, 1)};
        for (int i = 0; i < f.bits; i++) h.segs[n++] = {(uint8_t)((it.byte >> i) & 1), span(f.bit, k++, 1)};
        if (f.par) h.segs[n++] = {(uint8_t)parity_of(it.byte, f), span(f.bit, k++, 1)};
        h.segs[n++] = {1, span(f.bit, k, f.stop)};
    }
    h.nseg = n;
    h.seg = 0;
    h.left = h.segs[0].ticks;
    h.busy = true;
}

/* before an X1 period: what the far end puts on RxD for it */
static void in_tick(RetrochipsScn2681 *d, int c) {
    Chan &h = d->ch[c];
    while (true) {
        if (!h.busy) {
            if (!h.q_n) { set_rxd(d, c, h.rxd_level); return; }
            in_start(d, c);
        }
        while (h.seg < h.nseg && h.left == 0) {
            if (++h.seg < h.nseg) h.left = h.segs[h.seg].ticks;
        }
        if (h.seg < h.nseg) break;
        h.busy = false;
        h.q_head = (h.q_head + 1) & 255;
        h.q_n--;
    }
    set_rxd(d, c, h.segs[h.seg].level);
    // the item is off the queue as soon as its last X1 period is on the line
    if (--h.left == 0 && h.seg == h.nseg - 1) {
        h.busy = false;
        h.q_head = (h.q_head + 1) & 255;
        h.q_n--;
    }
}

/* after an X1 period: the far end's receiver looks at TxD */
static void out_tick(RetrochipsScn2681 *d, int c, int s) {
    Chan &h = d->ch[c];
    switch (h.st) {
    case 0:
        if (s) { h.armed = true; return; }
        if (!h.armed) return;
        h.f = fmt_of(d, c, false);
        if (!h.f.ok) return;
        h.st = 1; h.t = 0; h.k = 0; h.data = 0; h.par = 0; h.armed = false;
        return;
    case 2:
        if (s) { h.st = 0; h.armed = true; }
        return;
    }
    h.t++;
    if (h.t != (uint64_t)std::llround((h.k + 0.5) * h.f.bit)) return;
    unsigned k = h.k++;
    const Fmt &f = h.f;
    if (k == 0) {
        if (s) { h.st = 0; h.armed = true; }     // a false start
    } else if ((int)k <= f.bits) {
        h.data |= (unsigned)s << (k - 1);
    } else if (f.par && (int)k == f.bits + 1) {
        h.par = s;
    } else {
        unsigned fl = 0;
        if (!s) fl |= RETROCHIPS_SCN2681_FE;
        if (f.par && h.par != parity_of(h.data, f)) fl |= RETROCHIPS_SCN2681_PE;
        if (!s && h.data == 0 && !(f.par && h.par)) fl |= RETROCHIPS_SCN2681_BREAK;
        if (h.out_n < 256) {
            unsigned i = (h.out_head + h.out_n) & 255;
            h.out_b[i] = (uint8_t)h.data;
            h.out_f[i] = (uint8_t)fl;
            h.out_n++;
        }
        h.st = s ? 0 : 2;
        h.armed = s;
    }
}

static void shadow_write(RetrochipsScn2681 *d, int reg, uint8_t v) {
    int c = (reg >> 3) & 1;
    Chan &h = d->ch[c];
    switch (reg & 15) {
    case 0x0: case 0x8:
        if (h.ptr) h.mr2 = v; else h.mr1 = v;
        h.ptr = 1;
        break;
    case 0x1: case 0x9: h.csr = v; break;
    case 0x2: case 0xa: if (((v >> 4) & 7) == 1) h.ptr = 0; break;
    case 0x4: d->acr = v; break;
    }
}

extern "C" {

RetrochipsScn2681 *retrochips_scn2681_new(void) {
    RetrochipsScn2681 *d = new RetrochipsScn2681();
    d->m = new Vscn2681;
    d->x1_hz = 3686400;
    d->m->ip = 0x7f;
    for (int c = 0; c < 2; c++) {
        d->ch[c].rxd_level = 1;
        d->ch[c].far = RetrochipsScn2681Line{0, 8, 0, 1};
    }
    d->m->rxda = 1; d->m->rxdb = 1;
    retrochips_scn2681_reset(d);
    return d;
}

void retrochips_scn2681_free(RetrochipsScn2681 *d) {
    delete d->m;
    delete d;
}

void retrochips_scn2681_reset(RetrochipsScn2681 *d) {
    d->m->rst = 1;
    for (int i = 0; i < 3; i++) edge(d);
    d->m->rst = 0;
    edge(d);
    d->acr = 0x60;
    for (int c = 0; c < 2; c++) {
        d->ch[c].mr1 = d->ch[c].mr2 = d->ch[c].csr = 0;
        d->ch[c].ptr = 0;
    }
}

void retrochips_scn2681_set_x1_hz(RetrochipsScn2681 *d, uint32_t hz) {
    if (hz) d->x1_hz = hz;
}

void retrochips_scn2681_tick(RetrochipsScn2681 *d, uint64_t n) {
    Vscn2681 *m = d->m;
    for (uint64_t i = 0; i < n; i++) {
        in_tick(d, 0);
        in_tick(d, 1);
        m->x1_en = 1;
        edge(d);
        out_tick(d, 0, m->txda);
        out_tick(d, 1, m->txdb);
        d->ticks++;
    }
}

uint64_t retrochips_scn2681_ticks(const RetrochipsScn2681 *d) { return d->ticks; }

uint8_t retrochips_scn2681_read(RetrochipsScn2681 *d, int reg) {
    Vscn2681 *m = d->m;
    m->cs = 1; m->rw = 1; m->addr = reg & 15;
    m->eval();
    uint8_t v = m->dout;
    if ((reg & 7) == 0) d->ch[(reg >> 3) & 1].ptr = 1;
    m->stb = 1;
    edge(d);
    return v;
}

void retrochips_scn2681_write(RetrochipsScn2681 *d, int reg, uint8_t val) {
    Vscn2681 *m = d->m;
    shadow_write(d, reg & 15, val);
    m->cs = 1; m->rw = 0; m->addr = reg & 15; m->din = val; m->stb = 1;
    edge(d);
}

uint8_t retrochips_scn2681_peek(RetrochipsScn2681 *d, int reg) {
    Vscn2681 *m = d->m;
    m->cs = 1; m->rw = 1; m->addr = reg & 15;
    m->eval();
    uint8_t v = m->dout;
    m->cs = 0;
    m->eval();
    return v;
}

void retrochips_scn2681_set_rxd(RetrochipsScn2681 *d, int ch, int level) {
    Chan &h = d->ch[ch & 1];
    h.rxd_level = !!level;
    if (!h.busy && !h.q_n) set_rxd(d, ch & 1, h.rxd_level);
    d->m->eval();
}

void retrochips_scn2681_set_ip(RetrochipsScn2681 *d, uint8_t ip6_0) {
    d->m->ip = ip6_0 & 0x7f;
    d->m->eval();
}

void retrochips_scn2681_get_pins(RetrochipsScn2681 *d, RetrochipsScn2681Pins *p) {
    Vscn2681 *m = d->m;
    m->eval();
    p->txda = m->txda;
    p->txdb = m->txdb;
    p->op = m->op;
    p->op_od = m->op_od;
    p->intr_pull = m->intr_pull;
}

int retrochips_scn2681_irq(RetrochipsScn2681 *d) {
    d->m->eval();
    return d->m->intr_pull;
}

void retrochips_scn2681_set_line(RetrochipsScn2681 *d, int ch, const RetrochipsScn2681Line *l) {
    Chan &h = d->ch[ch & 1];
    if (l) h.far = *l;
    else h.far = RetrochipsScn2681Line{0, 8, 0, 1};
}

static int put(RetrochipsScn2681 *d, int ch, Item it) {
    Chan &h = d->ch[ch & 1];
    if (h.q_n >= 256) return 0;
    h.q[(h.q_head + h.q_n) & 255] = it;
    h.q_n++;
    return 1;
}

int retrochips_scn2681_rx_put(RetrochipsScn2681 *d, int ch, uint8_t byte) {
    if (!fmt_of(d, ch & 1, true).ok) return 0;
    return put(d, ch, Item{0, byte, 0});
}

int retrochips_scn2681_rx_idle(RetrochipsScn2681 *d, int ch, uint32_t ticks) {
    return ticks ? put(d, ch, Item{1, 0, ticks}) : 0;
}

int retrochips_scn2681_rx_break(RetrochipsScn2681 *d, int ch, uint32_t ticks) {
    return ticks ? put(d, ch, Item{2, 0, ticks}) : 0;
}

unsigned retrochips_scn2681_rx_pending(const RetrochipsScn2681 *d, int ch) {
    return d->ch[ch & 1].q_n;
}

int retrochips_scn2681_tx_get(RetrochipsScn2681 *d, int ch, uint8_t *byte, unsigned *flags) {
    Chan &h = d->ch[ch & 1];
    if (!h.out_n) return 0;
    if (byte) *byte = h.out_b[h.out_head];
    if (flags) *flags = h.out_f[h.out_head];
    h.out_head = (h.out_head + 1) & 255;
    h.out_n--;
    return 1;
}

uint64_t retrochips_scn2681_char_ticks(const RetrochipsScn2681 *d, int ch) {
    Fmt f = fmt_of(d, ch & 1, false);
    if (!f.ok) return 0;
    int n = 1 + f.bits + (f.par != 0) + f.stop;
    return (uint64_t)std::ceil(n * f.bit);
}

}  /* extern "C" */
