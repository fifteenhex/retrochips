/*
 * mc68901_shim.cpp - retrochips_mc68901.h over the verilated MC68901 core.
 *
 * Plumbing only; the chip is rtl/mc68901/mc68901.sv. One core clock is
 * one XTAL cycle (xtal_en high), and a register access or a pin change is
 * a core clock of its own with no enable, so it takes no XTAL time.
 *
 * TC and RC are pins of the core, driven here after every clock from a
 * timer output or from the host's level. The serial helpers are a
 * terminal at the other end of the wires: a transmitter on SI that
 * changes on RC's falling edges (the core samples on the rising ones)
 * and a receiver on SO that samples on TC's rising edges (the core
 * shifts on the falling ones), both reading the format from a shadow of
 * the UCR writes that pass through here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc68901.h"
#include "Vmc68901.h"
#include "verilated.h"

namespace {

struct Seg { uint8_t level; uint32_t cells16; };   // length in 1/16 bit

struct Fmt { int nbits, pen, even, stop16, div; };

Fmt fmt_of(uint8_t ucr) {
    Fmt f;
    f.div = (ucr & 0x80) ? 16 : 1;
    f.nbits = 8 - ((ucr >> 5) & 3);
    int st = (ucr >> 3) & 3;
    f.stop16 = st == 1 ? 16 : st == 2 ? 24 : 32;
    if (f.div == 1 && st == 2) f.stop16 = 16;   // 1.5 is divide-by-16 only
    f.pen = (ucr >> 2) & 1;
    f.even = (ucr >> 1) & 1;
    return f;
}
int parity_of(unsigned d, const Fmt &f) {
    int ones = 0;
    for (int i = 0; i < f.nbits; i++) ones += (d >> i) & 1;
    return f.even ? (ones & 1) : !(ones & 1);
}

}  // namespace

struct RetrochipsMc68901 {
    Vmc68901 *m;
    uint64_t ticks;
    uint8_t ucr;                    // shadow of the guest's writes
    int tc_src, rc_src, tc_pin, rc_pin;
    int tc_lvl, rc_lvl;             // what the core's pins carry now
    int si_level;

    // SI: a queue of bytes (bit 8 set = a break of that many characters)
    uint16_t si_q[256];
    unsigned si_head, si_n;
    Seg segs[16];
    int nseg, seg;
    uint32_t seg_left;              // RC falling edges left in this segment
    bool si_busy;

    // SO: a receiver on the transmitter's clock
    int rx_state;                   // 0 idle, 1 in a character, 2 wait for mark
    uint32_t rx_t;
    Fmt rx_f;
    unsigned rx_bits;
    int rx_par;
    uint8_t out_q[256], out_fl[256];
    unsigned out_head, out_n;
};

static int src_level(RetrochipsMc68901 *u, int src, int pin) {
    Vmc68901 *m = u->m;
    switch (src) {
    case RETROCHIPS_MC68901_CLK_TAO: return m->tao;
    case RETROCHIPS_MC68901_CLK_TBO: return m->tbo;
    case RETROCHIPS_MC68901_CLK_TCO: return m->tco;
    case RETROCHIPS_MC68901_CLK_TDO: return m->tdo;
    default: return pin;
    }
}

static void sin_clock(RetrochipsMc68901 *u);
static void sout_clock(RetrochipsMc68901 *u, int so);

/* Drive TC and RC from their sources and run the helpers on their edges. */
static void clocks(RetrochipsMc68901 *u) {
    Vmc68901 *m = u->m;
    int tc = src_level(u, u->tc_src, u->tc_pin);
    int rc = src_level(u, u->rc_src, u->rc_pin);
    bool tc_rise = tc && !u->tc_lvl;
    bool rc_fall = !rc && u->rc_lvl;
    u->tc_lvl = tc;
    u->rc_lvl = rc;
    m->tc = tc;
    m->rc = rc;
    if (tc_rise) sout_clock(u, m->so_oe ? m->so : 1);
    if (rc_fall && (u->si_busy || u->si_n)) sin_clock(u);
}

static void edge(RetrochipsMc68901 *u, bool xtal) {
    Vmc68901 *m = u->m;
    m->xtal_en = xtal;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->xtal_en = 0;
    m->cs = 0; m->acc = 0; m->iack = 0; m->ds_rise = 0;
    m->eval();
    clocks(u);
    m->eval();
}

/* Three clocks with no enable: a pin change gets through the chip's two
 * synchronising flops and its edge detector. */
static void settle(RetrochipsMc68901 *u) {
    edge(u, false);
    edge(u, false);
    edge(u, false);
}

static void set_si_level(RetrochipsMc68901 *u, int level) {
    if (u->si_level == level) return;
    u->si_level = level;
    u->m->si = level;
}

static void sin_start(RetrochipsMc68901 *u) {
    uint16_t item = u->si_q[u->si_head];
    Fmt f = fmt_of(u->ucr);
    int n = 0;
    if (item & 0x100) {
        uint32_t ch = (uint32_t)(16 * (1 + f.nbits + f.pen) + f.stop16);
        u->segs[n++] = {0, ch * (item & 0xff)};
        u->segs[n++] = {1, 16};
    } else {
        u->segs[n++] = {0, 16};
        for (int i = 0; i < f.nbits; i++) u->segs[n++] = {(uint8_t)((item >> i) & 1), 16};
        if (f.pen) u->segs[n++] = {(uint8_t)parity_of(item, f), 16};
        u->segs[n++] = {1, (uint32_t)f.stop16};
    }
    // in divide-by-one a 16th of a bit is not a clock: one clock per bit
    if (f.div == 1)
        for (int i = 0; i < n; i++) u->segs[i].cells16 = (u->segs[i].cells16 + 15) / 16;
    u->nseg = n;
    u->seg = 0;
    u->seg_left = u->segs[0].cells16;
    u->si_busy = true;
    set_si_level(u, u->segs[0].level);
}

/* One receiver clock (falling edge) has passed: advance what is on SI. */
static void sin_clock(RetrochipsMc68901 *u) {
    if (!u->si_busy) {
        if (u->si_n) sin_start(u);
        return;
    }
    if (--u->seg_left) return;
    if (++u->seg < u->nseg) {
        u->seg_left = u->segs[u->seg].cells16;
        set_si_level(u, u->segs[u->seg].level);
        return;
    }
    u->si_busy = false;
    u->si_head = (u->si_head + 1) & 255;
    u->si_n--;
    if (u->si_n) sin_start(u);
}

/* One transmitter clock (rising edge) has passed and SO is `s`. */
static void sout_clock(RetrochipsMc68901 *u, int s) {
    switch (u->rx_state) {
    case 0:
        if (!s) {
            u->rx_state = 1;
            u->rx_t = 0;
            u->rx_f = fmt_of(u->ucr);
            u->rx_bits = 0;
        }
        return;
    case 2:
        if (s) u->rx_state = 0;
        return;
    }
    const Fmt &f = u->rx_f;
    u->rx_t++;
    unsigned half = f.div / 2;
    if (u->rx_t < half || (u->rx_t - half) % f.div) return;
    unsigned k = (u->rx_t - half) / f.div;     // 0 start, 1.. data, parity, stop
    if (k == 0) {
        if (s) u->rx_state = 0;
    } else if ((int)k <= f.nbits) {
        u->rx_bits |= (unsigned)s << (k - 1);
    } else if (f.pen && (int)k == f.nbits + 1) {
        u->rx_par = s;
    } else {
        unsigned fl = 0;
        if (!s) fl |= RETROCHIPS_MC68901_FE;
        if (f.pen && u->rx_par != parity_of(u->rx_bits, f)) fl |= RETROCHIPS_MC68901_PE;
        if (!s && u->rx_bits == 0 && !(f.pen && u->rx_par)) fl |= RETROCHIPS_MC68901_BREAK;
        if (u->out_n < 256) {
            unsigned i = (u->out_head + u->out_n) & 255;
            u->out_q[i] = (uint8_t)u->rx_bits;
            u->out_fl[i] = (uint8_t)fl;
            u->out_n++;
        }
        u->rx_state = s ? 0 : 2;
    }
}

extern "C" {

RetrochipsMc68901 *retrochips_mc68901_new(void) {
    RetrochipsMc68901 *u = new RetrochipsMc68901();
    u->m = new Vmc68901;
    u->m->si = 1;
    u->si_level = 1;
    u->m->por = 1;
    for (int i = 0; i < 3; i++) edge(u, false);
    u->m->por = 0;
    edge(u, false);
    return u;
}

void retrochips_mc68901_free(RetrochipsMc68901 *u) {
    delete u->m;
    delete u;
}

void retrochips_mc68901_reset(RetrochipsMc68901 *u) {
    u->m->res = 1;
    for (int i = 0; i < 3; i++) edge(u, false);
    u->m->res = 0;
    edge(u, false);
    u->ucr = 0;
}

void retrochips_mc68901_tick(RetrochipsMc68901 *u, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        edge(u, true);
        u->ticks++;
    }
}

uint64_t retrochips_mc68901_ticks(const RetrochipsMc68901 *u) { return u->ticks; }

uint8_t retrochips_mc68901_read(RetrochipsMc68901 *u, int addr) {
    Vmc68901 *m = u->m;
    m->ds_rise = 1;                     // the fetch before: see the header
    edge(u, false);
    m->cs = 1; m->rw = 1; m->addr = addr & 31; m->acc = 1;
    m->eval();
    uint8_t v = m->dout;
    edge(u, false);
    return v;
}

void retrochips_mc68901_write(RetrochipsMc68901 *u, int addr, uint8_t val) {
    Vmc68901 *m = u->m;
    if ((addr & 31) == RETROCHIPS_MC68901_UCR) u->ucr = val & 0xFE;
    m->cs = 1; m->rw = 0; m->addr = addr & 31; m->din = val; m->acc = 1;
    edge(u, false);
    m->ds_rise = 1;                     // /DS rises as the write ends
    edge(u, false);
}

uint8_t retrochips_mc68901_peek(RetrochipsMc68901 *u, int addr) {
    Vmc68901 *m = u->m;
    m->cs = 0; m->addr = addr & 31;
    m->eval();
    return m->dout;
}

int retrochips_mc68901_irq(RetrochipsMc68901 *u) {
    u->m->eval();
    return u->m->irq;
}

int retrochips_mc68901_iack(RetrochipsMc68901 *u) {
    Vmc68901 *m = u->m;
    m->eval();
    if (!m->irq) return -1;
    int v = m->vec;
    m->iack = 1;
    edge(u, false);
    return v;
}

void retrochips_mc68901_set_gpip(RetrochipsMc68901 *u, uint8_t levels) {
    u->m->gpip_in = levels;
    settle(u);
}

void retrochips_mc68901_set_tai(RetrochipsMc68901 *u, int level) {
    u->m->tai = !!level;
    settle(u);
}

void retrochips_mc68901_set_tbi(RetrochipsMc68901 *u, int level) {
    u->m->tbi = !!level;
    settle(u);
}

void retrochips_mc68901_get_pins(RetrochipsMc68901 *u, RetrochipsMc68901Pins *p) {
    Vmc68901 *m = u->m;
    m->eval();
    p->gpip_out = m->gpip_out;
    p->gpip_oe = m->gpip_oe;
    p->tao = m->tao; p->tbo = m->tbo; p->tco = m->tco; p->tdo = m->tdo;
    p->so = m->so; p->so_oe = m->so_oe;
    p->rr_n = m->rr_n; p->tr_n = m->tr_n;
    p->irq = m->irq;
}

void retrochips_mc68901_set_si(RetrochipsMc68901 *u, int level) {
    set_si_level(u, !!level);
    settle(u);
}

void retrochips_mc68901_set_serial_clocks(RetrochipsMc68901 *u, int tc_src, int rc_src) {
    u->tc_src = tc_src;
    u->rc_src = rc_src;
    clocks(u);
    u->m->eval();
}

void retrochips_mc68901_set_tc(RetrochipsMc68901 *u, int level) {
    u->tc_pin = !!level;
    clocks(u);
    settle(u);
}

void retrochips_mc68901_set_rc(RetrochipsMc68901 *u, int level) {
    u->rc_pin = !!level;
    clocks(u);
    settle(u);
}

int retrochips_mc68901_si_put(RetrochipsMc68901 *u, uint8_t byte) {
    if (u->si_n >= 256) return 0;
    u->si_q[(u->si_head + u->si_n) & 255] = byte;
    u->si_n++;
    return 1;
}

int retrochips_mc68901_si_break(RetrochipsMc68901 *u, unsigned chars) {
    if (u->si_n >= 256 || chars == 0) return 0;
    if (chars > 255) chars = 255;
    u->si_q[(u->si_head + u->si_n) & 255] = (uint16_t)(0x100 | chars);
    u->si_n++;
    return 1;
}

unsigned retrochips_mc68901_si_pending(const RetrochipsMc68901 *u) { return u->si_n; }

int retrochips_mc68901_so_get(RetrochipsMc68901 *u, uint8_t *byte, unsigned *flags) {
    if (!u->out_n) return 0;
    if (byte) *byte = u->out_q[u->out_head];
    if (flags) *flags = u->out_fl[u->out_head];
    u->out_head = (u->out_head + 1) & 255;
    u->out_n--;
    return 1;
}

}  /* extern "C" */
