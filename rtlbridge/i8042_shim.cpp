/*
 * i8042_shim.cpp - retrochips_i8042.h over the verilated 8042 core.
 *
 * Plumbing and the two PS/2 devices; the controller is rtl/i8042/. One
 * core clock is one tick here: the core's line synchronisers then cost
 * two ticks (2.5 us) against a 40 us device half period, which a device
 * cannot notice.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8042.h"
#include "Vi8042.h"
#include "verilated.h"

#include <deque>
#include <vector>

namespace {

int odd_parity_bit(uint8_t b) {
    int n = 0;
    for (int i = 0; i < 8; i++) n += (b >> i) & 1;
    return !(n & 1);
}

/* A PS/2 device at the line level: the device end of the protocol in
 * IBM's PS/2 Hardware Interface Technical Reference, pp. 15-17. */
struct Dev {
    bool present = true;
    int half = 32;
    bool clk_pull = false, dat_pull = false;
    bool lclk = true, ldat = true;
    int clk_high = 0;
    std::deque<uint8_t> txq;
    std::deque<uint8_t> rxq;
    enum { IDLE, SEND, RECV } st = IDLE;
    int t = 0, bit = 0;
    uint16_t frame = 0;
    uint8_t rbyte = 0;

    void step() {
        clk_high = lclk ? clk_high + 1 : 0;
        if (!present) { clk_pull = dat_pull = false; st = IDLE; return; }
        switch (st) {
        case IDLE:
            if (lclk && !ldat && clk_high >= 2) {          /* request to send */
                st = RECV; t = 0; bit = 0; rbyte = 0;
            } else if (lclk && ldat && clk_high >= half && !txq.empty()) {
                uint8_t b = txq.front();
                frame = (uint16_t)((b << 1) | (odd_parity_bit(b) << 9) | (1 << 10));
                st = SEND; t = 0; bit = 0;
            }
            break;
        case SEND:
            if (t == 0) dat_pull = !((frame >> bit) & 1);
            if (t == half / 2) {
                if (!lclk && bit < 10) {       /* inhibited: try again later */
                    dat_pull = false; st = IDLE; break;
                }
                clk_pull = true;
            }
            if (t == half / 2 + half) clk_pull = false;
            if (++t == 2 * half) {
                t = 0;
                if (++bit == 11) { txq.pop_front(); dat_pull = false; st = IDLE; }
            }
            break;
        case RECV:
            if (t == 0) clk_pull = true;
            if (t == half) {
                clk_pull = false;
                if (bit < 8) rbyte |= (ldat ? 1 : 0) << bit;
                if (bit == 10) {
                    dat_pull = false;
                    rxq.push_back(rbyte);
                    st = IDLE;
                    break;
                }
            }
            if (t == half + half / 2 && bit == 9) dat_pull = true;  /* acknowledge */
            if (++t == 2 * half) { t = 0; bit++; }
            break;
        }
    }
};

}  // namespace

struct RetrochipsI8042 {
    Vi8042 *m;
    uint64_t ticks;
    uint8_t straps;
    Dev dev[2];
};

static void lines(RetrochipsI8042 *k) {
    Vi8042 *m = k->m;
    Dev &kb = k->dev[0], &ax = k->dev[1];
    kb.lclk = !(m->kbd_clk_pull || kb.clk_pull);
    kb.ldat = !(m->kbd_dat_pull || kb.dat_pull);
    ax.lclk = !(m->aux_clk_pull || ax.clk_pull);
    ax.ldat = !(m->aux_dat_pull || ax.dat_pull);
    m->kbd_clk_in = kb.lclk; m->kbd_dat_in = kb.ldat;
    m->aux_clk_in = ax.lclk; m->aux_dat_in = ax.ldat;
    m->p1_in = k->straps >> 2;
}

static void clock1(RetrochipsI8042 *k, bool tick) {
    Vi8042 *m = k->m;
    m->tick = tick;
    lines(k);
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->tick = 0;
    m->cs = 0; m->rd = 0; m->wr = 0;
    lines(k);
    m->eval();
}

extern "C" {

RetrochipsI8042 *retrochips_i8042_new(void) {
    RetrochipsI8042 *k = new RetrochipsI8042();
    k->m = new Vi8042;
    k->straps = 0xfc;
    retrochips_i8042_reset(k);
    return k;
}

void retrochips_i8042_free(RetrochipsI8042 *k) {
    delete k->m;
    delete k;
}

void retrochips_i8042_reset(RetrochipsI8042 *k) {
    for (Dev &d : k->dev) {
        bool p = d.present;
        int h = d.half;
        d = Dev();
        d.present = p; d.half = h;
    }
    k->m->rst = 1;
    for (int i = 0; i < 4; i++) clock1(k, true);
    k->m->rst = 0;
    clock1(k, true);
}

void retrochips_i8042_tick(RetrochipsI8042 *k, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        lines(k);
        k->dev[0].step();
        k->dev[1].step();
        clock1(k, true);
        k->ticks++;
    }
}

uint64_t retrochips_i8042_ticks(const RetrochipsI8042 *k) { return k->ticks; }

uint8_t retrochips_i8042_read(RetrochipsI8042 *k, int a0) {
    Vi8042 *m = k->m;
    m->cs = 1; m->rd = 1; m->wr = 0; m->a0 = a0 & 1;
    m->eval();
    uint8_t v = m->dout;
    clock1(k, false);
    return v;
}

void retrochips_i8042_write(RetrochipsI8042 *k, int a0, uint8_t val) {
    Vi8042 *m = k->m;
    m->cs = 1; m->rd = 0; m->wr = 1; m->a0 = a0 & 1; m->din = val;
    clock1(k, false);
}

uint8_t retrochips_i8042_peek(RetrochipsI8042 *k, int a0) {
    Vi8042 *m = k->m;
    m->cs = 0; m->a0 = a0 & 1;
    m->eval();
    return m->dout;
}

void retrochips_i8042_get_pins(RetrochipsI8042 *k, RetrochipsI8042Pins *p) {
    p->irq1 = k->m->irq1;
    p->irq12 = k->m->irq12;
    p->a20 = k->m->a20;
    p->reset = !k->m->rc_n;
}

void retrochips_i8042_set_straps(RetrochipsI8042 *k, uint8_t straps) { k->straps = straps; }

void retrochips_i8042_dev_attach(RetrochipsI8042 *k, int port, int present) {
    k->dev[port & 1].present = present != 0;
}

void retrochips_i8042_dev_half(RetrochipsI8042 *k, int port, int half_ticks) {
    if (half_ticks >= 4) k->dev[port & 1].half = half_ticks;
}

int retrochips_i8042_dev_send(RetrochipsI8042 *k, int port, const uint8_t *b, int n) {
    for (int i = 0; i < n; i++) k->dev[port & 1].txq.push_back(b[i]);
    return n;
}

int retrochips_i8042_dev_pending(RetrochipsI8042 *k, int port) {
    return (int)k->dev[port & 1].txq.size();
}

int retrochips_i8042_dev_recv(RetrochipsI8042 *k, int port, uint8_t *b, int max) {
    Dev &d = k->dev[port & 1];
    int n = 0;
    while (n < max && !d.rxq.empty()) { b[n++] = d.rxq.front(); d.rxq.pop_front(); }
    return n;
}

}  /* extern "C" */
