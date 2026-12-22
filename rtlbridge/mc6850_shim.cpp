/*
 * mc6850_shim.cpp - retrochips_mc6850.h over the verilated MC6850 core.
 *
 * Plumbing only; the chip is rtl/mc6850/mc6850.sv, built with
 * SYNC_INPUTS = 0 (the host is synchronous, so a pin set here is the
 * level the next edge sees). A register access is one core clock with
 * e_en; a TX CLK falling edge or an RX CLK rising edge is one core clock
 * with txc_en or rxc_en. An E tick with neither costs no evaluation.
 *
 * The serial helpers are a terminal at the other end of the wires: a
 * transmitter on Rx Data clocked by RX CLK, and a receiver on Tx Data
 * clocked by TX CLK, both reading the format and divide ratio from a
 * shadow of the control-register writes that pass through here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc6850.h"
#include "Vmc6850.h"
#include "verilated.h"

namespace {

struct Seg { uint8_t level; uint32_t clocks; };

// word select, CR4..2 (data sheet p.3-501)
struct Fmt { int bits, par, stops; };   // par: 0 none, 1 even, 2 odd
Fmt fmt_of(uint8_t cr) {
    static const Fmt t[8] = { {7, 1, 2}, {7, 2, 2}, {7, 1, 1}, {7, 2, 1},
                              {8, 0, 2}, {8, 0, 1}, {8, 1, 1}, {8, 2, 1} };
    return t[(cr >> 2) & 7];
}
uint32_t div_of(uint8_t cr) {
    switch (cr & 3) { case 0: return 1; case 1: return 16; case 2: return 64; }
    return 0;   // master reset
}
int parity_of(unsigned d, const Fmt &f) {
    int ones = 0;
    for (int i = 0; i < f.bits; i++) ones += (d >> i) & 1;
    return f.par == 1 ? (ones & 1) : !(ones & 1);
}

}  // namespace

struct RetrochipsMc6850 {
    Vmc6850 *m;
    uint64_t ticks;
    uint8_t cr;                     // shadow of the control writes
    uint32_t tx_num, rx_num, den, tx_ph, rx_ph;
    int rxd_level;

    // Rx Data: a queue of bytes (bit 8 set = a break of that many chars)
    uint16_t in_q[256];
    unsigned in_head, in_n;
    Seg segs[16];
    int nseg, seg;
    uint32_t seg_left;
    bool in_busy;

    // Tx Data: a receiver on TX CLK
    int rx_state;                   // 0 idle, 1 in a character, 2 wait for mark
    uint32_t rx_t, rx_div;
    Fmt rx_f;
    unsigned rx_bits;
    int rx_par;
    uint8_t out_q[256], out_fl[256];
    unsigned out_head, out_n;
};

static void edge(RetrochipsMc6850 *a, bool e, bool tx, bool rx) {
    Vmc6850 *m = a->m;
    m->e_en = e; m->txc_en = tx; m->rxc_en = rx;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->e_en = 0; m->txc_en = 0; m->rxc_en = 0;
    m->cs = 0;
    m->eval();
}

static void set_rxd(RetrochipsMc6850 *a, int level) {
    a->rxd_level = level;
    a->m->rxd = level;
}

static void in_start(RetrochipsMc6850 *a) {
    uint16_t item = a->in_q[a->in_head];
    Fmt f = fmt_of(a->cr);
    uint32_t n1 = div_of(a->cr) ? div_of(a->cr) : 1;
    int n = 0;
    if (item & 0x100) {
        uint32_t ch = (uint32_t)(1 + f.bits + (f.par != 0) + f.stops) * n1;
        a->segs[n++] = {0, ch * (item & 0xff)};
        a->segs[n++] = {1, n1};
    } else {
        a->segs[n++] = {0, n1};
        for (int i = 0; i < f.bits; i++) a->segs[n++] = {(uint8_t)((item >> i) & 1), n1};
        if (f.par) a->segs[n++] = {(uint8_t)parity_of(item, f), n1};
        a->segs[n++] = {1, (uint32_t)f.stops * n1};
    }
    a->nseg = n;
    a->seg = 0;
    a->seg_left = a->segs[0].clocks;
    a->in_busy = true;
    set_rxd(a, a->segs[0].level);
}

/* One RX CLK edge has been taken: advance what is on Rx Data. */
static void in_clock(RetrochipsMc6850 *a) {
    if (!a->in_busy) {
        if (a->in_n) in_start(a);
        return;
    }
    if (--a->seg_left) return;
    if (++a->seg < a->nseg) {
        a->seg_left = a->segs[a->seg].clocks;
        set_rxd(a, a->segs[a->seg].level);
        return;
    }
    a->in_busy = false;
    a->in_head = (a->in_head + 1) & 255;
    a->in_n--;
    if (a->in_n) in_start(a);
}

/* One TX CLK falling edge has been taken and Tx Data is `s`. Bit k of a
 * character occupies TX clocks [k*N, (k+1)*N) from the start edge; it is
 * sampled at k*N + N/2. */
static void out_clock(RetrochipsMc6850 *a, int s) {
    switch (a->rx_state) {
    case 0:
        if (!s) {
            a->rx_state = 1;
            a->rx_t = 0;
            a->rx_f = fmt_of(a->cr);
            a->rx_div = div_of(a->cr) ? div_of(a->cr) : 1;
            a->rx_bits = 0;
        }
        return;
    case 2:
        if (s) a->rx_state = 0;
        return;
    }
    a->rx_t++;
    uint32_t N = a->rx_div, h = N / 2;
    if (a->rx_t < h || (a->rx_t - h) % N) return;
    unsigned k = (a->rx_t - h) / N;
    const Fmt &f = a->rx_f;
    if (k == 0) {
        if (s) a->rx_state = 0;
    } else if ((int)k <= f.bits) {
        a->rx_bits |= (unsigned)s << (k - 1);
    } else if (f.par && (int)k == f.bits + 1) {
        a->rx_par = s;
    } else {
        unsigned fl = 0;
        if (!s) fl |= RETROCHIPS_MC6850_FE;
        if (f.par && a->rx_par != parity_of(a->rx_bits, f)) fl |= RETROCHIPS_MC6850_PE;
        if (!s && a->rx_bits == 0 && !(f.par && a->rx_par)) fl |= RETROCHIPS_MC6850_BREAK;
        if (a->out_n < 256) {
            unsigned i = (a->out_head + a->out_n) & 255;
            a->out_q[i] = (uint8_t)a->rx_bits;
            a->out_fl[i] = (uint8_t)fl;
            a->out_n++;
        }
        a->rx_state = s ? 0 : 2;
    }
}

/* One E cycle; `acc` says the bus signals are set for an access. */
static void e_tick(RetrochipsMc6850 *a, bool acc) {
    if (acc) edge(a, true, false, false);
    bool tx = false, rx = false;
    if (a->den) {
        a->tx_ph += a->tx_num;
        a->rx_ph += a->rx_num;
        if (a->tx_ph >= a->den) { a->tx_ph -= a->den; tx = true; }
        if (a->rx_ph >= a->den) { a->rx_ph -= a->den; rx = true; }
    }
    if (tx || rx) {
        edge(a, false, tx, rx);
        if (tx) out_clock(a, a->m->txd);
        if (rx && (a->in_busy || a->in_n)) in_clock(a);
    }
    a->ticks++;
}

extern "C" {

RetrochipsMc6850 *retrochips_mc6850_new(void) {
    RetrochipsMc6850 *a = new RetrochipsMc6850();
    a->m = new Vmc6850;
    set_rxd(a, 1);
    a->m->cts_n = 0;
    a->m->dcd_n = 0;
    retrochips_mc6850_reset(a);
    return a;
}

void retrochips_mc6850_free(RetrochipsMc6850 *a) {
    delete a->m;
    delete a;
}

void retrochips_mc6850_reset(RetrochipsMc6850 *a) {
    a->m->rst = 1;
    for (int i = 0; i < 3; i++) edge(a, false, false, false);
    a->m->rst = 0;
    edge(a, false, false, false);
    a->cr = 0x03;
}

void retrochips_mc6850_set_clocks(RetrochipsMc6850 *a, uint32_t tx, uint32_t rx,
                                  uint32_t den) {
    if (tx > den) tx = den;
    if (rx > den) rx = den;
    a->tx_num = tx; a->rx_num = rx; a->den = den;
    a->tx_ph = a->rx_ph = 0;
}

void retrochips_mc6850_tick(RetrochipsMc6850 *a, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) e_tick(a, false);
}

uint64_t retrochips_mc6850_ticks(const RetrochipsMc6850 *a) { return a->ticks; }

uint8_t retrochips_mc6850_read(RetrochipsMc6850 *a, int rs) {
    Vmc6850 *m = a->m;
    m->cs = 1; m->rw = 1; m->rs = rs & 1;
    m->eval();
    uint8_t v = m->dout;
    e_tick(a, true);
    return v;
}

void retrochips_mc6850_write(RetrochipsMc6850 *a, int rs, uint8_t val) {
    Vmc6850 *m = a->m;
    if (!(rs & 1)) a->cr = val;
    m->cs = 1; m->rw = 0; m->rs = rs & 1; m->din = val;
    e_tick(a, true);
}

uint8_t retrochips_mc6850_peek(RetrochipsMc6850 *a, int rs) {
    Vmc6850 *m = a->m;
    m->cs = 0; m->rw = 1; m->rs = rs & 1;
    m->eval();
    return m->dout;
}

void retrochips_mc6850_set_rxd(RetrochipsMc6850 *a, int level) {
    set_rxd(a, !!level);
    a->m->eval();
}

void retrochips_mc6850_set_modem(RetrochipsMc6850 *a, int cts_n, int dcd_n) {
    a->m->cts_n = !!cts_n;
    a->m->dcd_n = !!dcd_n;
    a->m->eval();
}

void retrochips_mc6850_get_pins(RetrochipsMc6850 *a, RetrochipsMc6850Pins *p) {
    Vmc6850 *m = a->m;
    m->eval();
    p->txd = m->txd;
    p->rts_n = m->rts_n;
    p->irq_pull = m->irq_pull;
}

int retrochips_mc6850_irq(RetrochipsMc6850 *a) {
    a->m->eval();
    return a->m->irq_pull;
}

int retrochips_mc6850_rx_put(RetrochipsMc6850 *a, uint8_t byte) {
    if (a->in_n >= 256) return 0;
    a->in_q[(a->in_head + a->in_n) & 255] = byte;
    a->in_n++;
    return 1;
}

int retrochips_mc6850_rx_break(RetrochipsMc6850 *a, unsigned chars) {
    if (a->in_n >= 256 || chars == 0) return 0;
    if (chars > 255) chars = 255;
    a->in_q[(a->in_head + a->in_n) & 255] = (uint16_t)(0x100 | chars);
    a->in_n++;
    return 1;
}

unsigned retrochips_mc6850_rx_pending(const RetrochipsMc6850 *a) { return a->in_n; }

int retrochips_mc6850_tx_get(RetrochipsMc6850 *a, uint8_t *byte, unsigned *flags) {
    if (!a->out_n) return 0;
    if (byte) *byte = a->out_q[a->out_head];
    if (flags) *flags = a->out_fl[a->out_head];
    a->out_head = (a->out_head + 1) & 255;
    a->out_n--;
    return 1;
}

uint64_t retrochips_mc6850_char_ticks(const RetrochipsMc6850 *a) {
    uint32_t n = div_of(a->cr);
    if (!n || !a->tx_num) return 0;
    Fmt f = fmt_of(a->cr);
    uint64_t clocks = (uint64_t)(1 + f.bits + (f.par != 0) + f.stops) * n;
    return (clocks * a->den + a->tx_num - 1) / a->tx_num;
}

}  /* extern "C" */
