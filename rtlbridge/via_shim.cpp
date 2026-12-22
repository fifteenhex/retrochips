/*
 * via_shim.cpp - retrochips_via.h over the verilated 6522 core.
 *
 * Plumbing only; the chip is rtl/via6522/via6522.sv. Two models are
 * built from the same source with different parameters (see Makefile),
 * and this file hides which one an object holds.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_via.h"
#include "Vvia6522.h"
#include "Vvia6522_ports.h"
#include "verilated.h"

#include <cstdlib>

struct RetrochipsVia {
    int variant;
    Vvia6522 *full;
    Vvia6522_ports *v2;
    uint64_t ticks;
    uint8_t pa_board, pb_board;
    int ca1, ca2, cb1, cb2;
};

/* The two models have identical ports; one template drives either. */
template <typename M> static void resolve(RetrochipsVia *v, M *m) {
    m->pa_in = (m->pa_out & m->pa_oe) | (v->pa_board & ~m->pa_oe);
    m->pb_in = (m->pb_out & m->pb_oe) | (v->pb_board & ~m->pb_oe);
    m->ca1 = v->ca1;
    m->ca2_in = m->ca2_oe ? m->ca2_out : v->ca2;
    m->cb1_in = m->cb1_oe ? m->cb1_out : v->cb1;
    m->cb2_in = m->cb2_oe ? m->cb2_out : v->cb2;
}
template <typename M> static void step(RetrochipsVia *v, M *m) {
    m->phi2_en = 1;
    resolve(v, m);
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->cs = 0;
    resolve(v, m);
    m->eval();
    v->ticks++;
}
/*
 * Two core clocks with no PHI2 tick: the chip's metastability flops
 * take up a pin change. On an FPGA the core clock is many times PHI2 and
 * those two clocks are a few nanoseconds; here one clock is otherwise one
 * PHI2 cycle, so without this a pin would reach the chip two PHI2 cycles
 * late -- which a Macintosh ROM bit-banging its RTC notices.
 */
template <typename M> static void settle(RetrochipsVia *v, M *m) {
    for (int i = 0; i < 2; i++) {
        m->phi2_en = 0;
        resolve(v, m);
        m->clk = 0; m->eval();
        m->clk = 1; m->eval();
    }
    resolve(v, m);
    m->eval();
}

template <typename M> static uint8_t access(RetrochipsVia *v, M *m, int rw, int reg, uint8_t d) {
    m->cs = 1; m->rw = rw; m->rs = reg & 15; m->din = d;
    resolve(v, m); m->eval();
    uint8_t r = m->dout;
    step(v, m);
    return r;
}
template <typename M> static uint8_t peek(RetrochipsVia *v, M *m, int reg) {
    m->cs = 0; m->rs = reg & 15; resolve(v, m); m->eval();
    return m->dout;
}
template <typename M> static void pins(RetrochipsVia *v, M *m, RetrochipsViaPins *p) {
    resolve(v, m); m->eval();
    p->pa_out = m->pa_out; p->pa_oe = m->pa_oe;
    p->pb_out = m->pb_out; p->pb_oe = m->pb_oe;
    p->ca2_out = m->ca2_out; p->ca2_oe = m->ca2_oe;
    p->cb1_out = m->cb1_out; p->cb1_oe = m->cb1_oe;
    p->cb2_out = m->cb2_out; p->cb2_oe = m->cb2_oe;
    p->irq = m->irq_pull;
}
template <typename M> static void reset(RetrochipsVia *v, M *m) {
    m->rst = 1;
    for (int i = 0; i < 4; i++) step(v, m);
    m->rst = 0;
    step(v, m);
}

#define BOTH(call) (v->full ? call(v, v->full) : call(v, v->v2))

extern "C" {

RetrochipsVia *retrochips_via_new(int variant) {
    RetrochipsVia *v = new RetrochipsVia();
    v->variant = variant;
    if (variant == RETROCHIPS_VIA_PORTS_ONLY) v->v2 = new Vvia6522_ports;
    else v->full = new Vvia6522;
    v->pa_board = v->pb_board = 0xff;
    v->ca1 = v->ca2 = v->cb1 = v->cb2 = 1;
    retrochips_via_reset(v);
    return v;
}
void retrochips_via_free(RetrochipsVia *v) {
    delete v->full;
    delete v->v2;
    delete v;
}
void retrochips_via_reset(RetrochipsVia *v) {
    if (v->full) reset(v, v->full); else reset(v, v->v2);
}
void retrochips_via_tick(RetrochipsVia *v, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        if (v->full) step(v, v->full); else step(v, v->v2);
    }
}
uint64_t retrochips_via_ticks(const RetrochipsVia *v) { return v->ticks; }

uint8_t retrochips_via_read(RetrochipsVia *v, int reg) {
    return v->full ? access(v, v->full, 1, reg, 0) : access(v, v->v2, 1, reg, 0);
}
void retrochips_via_write(RetrochipsVia *v, int reg, uint8_t val) {
    if (v->full) access(v, v->full, 0, reg, val); else access(v, v->v2, 0, reg, val);
}
uint8_t retrochips_via_peek(RetrochipsVia *v, int reg) {
    return v->full ? peek(v, v->full, reg) : peek(v, v->v2, reg);
}
void retrochips_via_set_pins(RetrochipsVia *v, uint8_t pa_in, uint8_t pb_in,
                           int ca1, int ca2, int cb1, int cb2) {
    bool changed = v->pa_board != pa_in || v->pb_board != pb_in ||
                   v->ca1 != !!ca1 || v->ca2 != !!ca2 ||
                   v->cb1 != !!cb1 || v->cb2 != !!cb2;
    v->pa_board = pa_in; v->pb_board = pb_in;
    v->ca1 = !!ca1; v->ca2 = !!ca2; v->cb1 = !!cb1; v->cb2 = !!cb2;
    if (changed) {
        if (v->full) settle(v, v->full); else settle(v, v->v2);
    }
}
void retrochips_via_get_pins(RetrochipsVia *v, RetrochipsViaPins *p) {
    if (v->full) pins(v, v->full, p); else pins(v, v->v2, p);
}

static void set_cb(RetrochipsVia *v, int cb1, int cb2) {
    retrochips_via_set_pins(v, v->pa_board, v->pb_board, v->ca1, v->ca2, cb1, cb2);
}
void retrochips_via_shift_in(RetrochipsVia *v, uint8_t byte) {
    for (int i = 7; i >= 0; i--) {
        set_cb(v, 0, (byte >> i) & 1); retrochips_via_tick(v, 1);
        set_cb(v, 1, (byte >> i) & 1); retrochips_via_tick(v, 1);
    }
}
uint8_t retrochips_via_shift_out(RetrochipsVia *v) {
    uint8_t b = 0;
    RetrochipsViaPins p;
    for (int i = 0; i < 8; i++) {
        set_cb(v, 0, v->cb2); retrochips_via_tick(v, 1);
        retrochips_via_get_pins(v, &p);
        b = (uint8_t)(b << 1 | (p.cb2_out & 1));
        set_cb(v, 1, v->cb2); retrochips_via_tick(v, 1);
    }
    return b;
}

uint32_t retrochips_via_ticks_to_timer(RetrochipsVia *v, uint32_t cap) {
    if (v->variant == RETROCHIPS_VIA_PORTS_ONLY) return cap;
    uint32_t t1 = retrochips_via_peek(v, 4) | retrochips_via_peek(v, 5) << 8;
    uint32_t t2 = retrochips_via_peek(v, 8) | retrochips_via_peek(v, 9) << 8;
    uint32_t n = cap;
    if (t1 + 1 < n) n = t1 + 1;
    if (t2 + 1 < n) n = t2 + 1;
    return n ? n : 1;
}

}  /* extern "C" */
