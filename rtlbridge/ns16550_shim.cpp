/*
 * ns16550_shim.cpp - retrochips_ns16550.h over the verilated 16550 core.
 *
 * Plumbing only; the chip is rtl/ns16550/ns16550.sv. One core clock is
 * one XIN cycle (xin_en held high), and a register access or a pin change
 * is a core clock of its own with no enable, so it takes no XIN time.
 *
 * The serial helpers are a terminal at the other end of the wires: a
 * transmitter on SIN clocked by the receiver's own 16x clock, and a
 * receiver on SOUT clocked by the transmitter's (`baud_en`), both reading
 * the format from a shadow of the LCR writes that pass through here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ns16550.h"
#include "Vns16550.h"
#include "verilated.h"

#include <cstring>

namespace {

struct Seg { uint8_t level; uint32_t ticks; };

struct Fmt { int nbits, pen, eps, stick, stop16; };

Fmt fmt_of(uint8_t lcr) {
    Fmt f;
    f.nbits = 5 + (lcr & 3);
    f.pen = (lcr >> 3) & 1;
    f.eps = (lcr >> 4) & 1;
    f.stick = (lcr >> 5) & 1;
    f.stop16 = !(lcr & 4) ? 16 : (f.nbits == 5 ? 24 : 32);
    return f;
}
int parity_of(unsigned d, const Fmt &f) {
    int ones = 0;
    for (int i = 0; i < f.nbits; i++) ones += (d >> i) & 1;
    if (f.stick) return f.eps ? 0 : 1;
    return f.eps ? (ones & 1) : !(ones & 1);
}

}  // namespace

struct RetrochipsNs16550 {
    Vns16550 *m;
    uint64_t ticks;
    uint8_t lcr, dll, dlm;          // shadows of the guest's writes
    unsigned rclk_div, rclk_phase;
    int sin_level;

    // SIN: a queue of bytes (bit 8 set = a break of that many characters)
    uint16_t sin_q[256];
    unsigned sin_head, sin_n;
    Seg segs[16];
    int nseg, seg;                  // segments of the item on the line
    uint32_t seg_left;
    bool sin_busy;

    // SOUT: a receiver on the transmitter's clock
    int rx_state;                   // 0 idle, 1 in a character, 2 wait for mark
    uint32_t rx_t;                  // 16x clocks since the start edge
    Fmt rx_f;
    unsigned rx_bits;
    int rx_par;
    uint8_t out_q[256], out_fl[256];
    unsigned out_head, out_n;
};

static void edge(RetrochipsNs16550 *u, bool xin, bool rclk) {
    Vns16550 *m = u->m;
    m->xin_en = xin;
    m->rclk_en = rclk;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->xin_en = 0; m->rclk_en = 0;
    m->cs = 0; m->rd = 0; m->wr = 0;
    m->eval();
}

/* Three clocks with no enable: a pin change gets through the chip's two
 * synchronising flops, so the next XIN cycle sees it, and a modem line's
 * change reaches its MSR delta bit (one flop more). */
static void settle(RetrochipsNs16550 *u) {
    edge(u, false, false);
    edge(u, false, false);
    edge(u, false, false);
}

static void set_sin_level(RetrochipsNs16550 *u, int level) {
    if (u->sin_level == level) return;
    u->sin_level = level;
    u->m->sin = level;
    settle(u);
}

static void sin_start(RetrochipsNs16550 *u) {
    uint16_t item = u->sin_q[u->sin_head];
    Fmt f = fmt_of(u->lcr);
    int n = 0;
    if (item & 0x100) {
        // a break: spacing for that many characters, then one stop bit
        uint32_t ch = (uint32_t)(16 * (1 + f.nbits + f.pen) + f.stop16);
        u->segs[n++] = {0, ch * (item & 0xff)};
        u->segs[n++] = {1, 16};
    } else {
        u->segs[n++] = {0, 16};
        for (int i = 0; i < f.nbits; i++) u->segs[n++] = {(uint8_t)((item >> i) & 1), 16};
        if (f.pen) u->segs[n++] = {(uint8_t)parity_of(item, f), 16};
        u->segs[n++] = {1, (uint32_t)f.stop16};
    }
    u->nseg = n;
    u->seg = 0;
    u->seg_left = u->segs[0].ticks;
    u->sin_busy = true;
    set_sin_level(u, u->segs[0].level);
}

/* One receiver clock has passed: advance what is on SIN. */
static void sin_clock(RetrochipsNs16550 *u) {
    if (!u->sin_busy) {
        if (u->sin_n) sin_start(u);
        return;
    }
    if (--u->seg_left) return;
    if (++u->seg < u->nseg) {
        u->seg_left = u->segs[u->seg].ticks;
        set_sin_level(u, u->segs[u->seg].level);
        return;
    }
    u->sin_busy = false;
    u->sin_head = (u->sin_head + 1) & 255;
    u->sin_n--;
    if (u->sin_n) sin_start(u);
}

/* One transmitter clock has passed and SOUT is `s`. Samples mid-bit. */
static void sout_clock(RetrochipsNs16550 *u, int s) {
    switch (u->rx_state) {
    case 0:
        if (!s) {
            u->rx_state = 1;
            u->rx_t = 0;
            u->rx_f = fmt_of(u->lcr);
            u->rx_bits = 0;
        }
        return;
    case 2:
        if (s) u->rx_state = 0;
        return;
    }
    u->rx_t++;
    if (u->rx_t < 8 || (u->rx_t - 8) % 16) return;
    unsigned k = (u->rx_t - 8) / 16;          // 0 start, 1.. data, then parity, stop
    const Fmt &f = u->rx_f;
    if (k == 0) {
        if (s) u->rx_state = 0;               // not a start bit after all
    } else if ((int)k <= f.nbits) {
        u->rx_bits |= (unsigned)s << (k - 1);
    } else if (f.pen && (int)k == f.nbits + 1) {
        u->rx_par = s;
    } else {
        unsigned fl = 0;
        if (!s) fl |= RETROCHIPS_NS16550_FE;
        if (f.pen && u->rx_par != parity_of(u->rx_bits, f)) fl |= RETROCHIPS_NS16550_PE;
        bool brk = !s && u->rx_bits == 0 && !(f.pen && u->rx_par);
        if (brk) fl |= RETROCHIPS_NS16550_BREAK;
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

RetrochipsNs16550 *retrochips_ns16550_new(void) {
    RetrochipsNs16550 *u = new RetrochipsNs16550();
    u->m = new Vns16550;
    u->m->sin = 1;
    u->sin_level = 1;
    u->m->cts_n = u->m->dsr_n = u->m->dcd_n = u->m->ri_n = 1;
    u->m->rclk_baud = 1;
    retrochips_ns16550_reset(u);
    return u;
}

void retrochips_ns16550_free(RetrochipsNs16550 *u) {
    delete u->m;
    delete u;
}

void retrochips_ns16550_reset(RetrochipsNs16550 *u) {
    u->m->rst = 1;
    for (int i = 0; i < 3; i++) edge(u, false, false);
    u->m->rst = 0;
    edge(u, false, false);
    u->lcr = 0;
}

void retrochips_ns16550_tick(RetrochipsNs16550 *u, uint64_t n) {
    Vns16550 *m = u->m;
    for (uint64_t i = 0; i < n; i++) {
        bool rc = false;
        if (u->rclk_div && ++u->rclk_phase >= u->rclk_div) {
            u->rclk_phase = 0;
            rc = true;
        }
        m->xin_en = 1;
        m->rclk_en = rc;
        m->clk = 0; m->eval();
        bool be = m->baud_en;           // the 16x clock, as it stood at the edge
        m->clk = 1; m->eval();
        u->ticks++;
        if (be) sout_clock(u, m->sout);
        if (u->rclk_div ? rc : be) {
            if (u->sin_busy || u->sin_n) sin_clock(u);
        }
    }
    m->xin_en = 0;
    m->rclk_en = 0;
    m->eval();
}

uint64_t retrochips_ns16550_ticks(const RetrochipsNs16550 *u) { return u->ticks; }

uint8_t retrochips_ns16550_read(RetrochipsNs16550 *u, int addr) {
    Vns16550 *m = u->m;
    m->cs = 1; m->rd = 1; m->wr = 0; m->addr = addr & 7;
    m->eval();
    uint8_t v = m->dout;
    edge(u, false, false);
    return v;
}

void retrochips_ns16550_write(RetrochipsNs16550 *u, int addr, uint8_t val) {
    Vns16550 *m = u->m;
    addr &= 7;
    if (addr == 3) u->lcr = val;
    else if (addr == 0 && (u->lcr & 0x80)) u->dll = val;
    else if (addr == 1 && (u->lcr & 0x80)) u->dlm = val;
    m->cs = 1; m->rd = 0; m->wr = 1; m->addr = addr; m->din = val;
    edge(u, false, false);
}

uint8_t retrochips_ns16550_peek(RetrochipsNs16550 *u, int addr) {
    Vns16550 *m = u->m;
    m->cs = 0; m->rd = 0; m->addr = addr & 7;
    m->eval();
    return m->dout;
}

void retrochips_ns16550_set_sin(RetrochipsNs16550 *u, int level) {
    set_sin_level(u, !!level);
}

void retrochips_ns16550_set_modem(RetrochipsNs16550 *u, int cts_n, int dsr_n,
                                  int dcd_n, int ri_n) {
    Vns16550 *m = u->m;
    m->cts_n = !!cts_n; m->dsr_n = !!dsr_n; m->dcd_n = !!dcd_n; m->ri_n = !!ri_n;
    settle(u);
}

void retrochips_ns16550_get_pins(RetrochipsNs16550 *u, RetrochipsNs16550Pins *p) {
    Vns16550 *m = u->m;
    m->eval();
    p->sout = m->sout;
    p->dtr_n = m->dtr_n; p->rts_n = m->rts_n;
    p->out1_n = m->out1_n; p->out2_n = m->out2_n;
    p->intr = m->intr;
    p->txrdy_n = m->txrdy_n; p->rxrdy_n = m->rxrdy_n;
    p->baudout_n = m->baudout_n;
}

int retrochips_ns16550_intr(RetrochipsNs16550 *u) { return u->m->intr; }

void retrochips_ns16550_set_rclk(RetrochipsNs16550 *u, unsigned k) {
    u->rclk_div = k;
    u->rclk_phase = 0;
    u->m->rclk_baud = k == 0;
    u->m->eval();
}

int retrochips_ns16550_sin_put(RetrochipsNs16550 *u, uint8_t byte) {
    if (u->sin_n >= 256) return 0;
    u->sin_q[(u->sin_head + u->sin_n) & 255] = byte;
    u->sin_n++;
    return 1;
}

int retrochips_ns16550_sin_break(RetrochipsNs16550 *u, unsigned chars) {
    if (u->sin_n >= 256 || chars == 0) return 0;
    if (chars > 255) chars = 255;
    u->sin_q[(u->sin_head + u->sin_n) & 255] = (uint16_t)(0x100 | chars);
    u->sin_n++;
    return 1;
}

unsigned retrochips_ns16550_sin_pending(const RetrochipsNs16550 *u) { return u->sin_n; }

int retrochips_ns16550_sout_get(RetrochipsNs16550 *u, uint8_t *byte, unsigned *flags) {
    if (!u->out_n) return 0;
    if (byte) *byte = u->out_q[u->out_head];
    if (flags) *flags = u->out_fl[u->out_head];
    u->out_head = (u->out_head + 1) & 255;
    u->out_n--;
    return 1;
}

uint64_t retrochips_ns16550_char_ticks(const RetrochipsNs16550 *u) {
    Fmt f = fmt_of(u->lcr);
    uint64_t d = (uint64_t)u->dll | (uint64_t)u->dlm << 8;
    if (!d) d = 65536;
    return (uint64_t)(16 * (1 + f.nbits + f.pen) + f.stop16) * d;
}

}  /* extern "C" */
