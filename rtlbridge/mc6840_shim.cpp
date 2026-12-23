/*
 * mc6840_shim.cpp - retrochips_mc6840.h over the verilated MC6840 core.
 *
 * Plumbing only; the chip is rtl/mc6840/mc6840.sv. One E cycle is one
 * core clock with e_en: the core samples /C1../C3 and /G1../G3 on it, so
 * a pin set here is the level the next tick sees. A clock driven by
 * set_clock_ratio() is a phase accumulator per timer that toggles the
 * pin each time half a period has passed, before the tick samples it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc6840.h"
#include "Vmc6840.h"
#include "verilated.h"

struct RetrochipsMc6840 {
    Vmc6840 *m;
    uint64_t ticks;
    uint8_t c_n, g_n;
    uint32_t num[3], den[3], ph[3];
};

static void edge(RetrochipsMc6840 *t, bool e) {
    Vmc6840 *m = t->m;
    m->c_n = t->c_n;
    m->g_n = t->g_n;
    m->e_en = e;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->e_en = 0;
    m->cs = 0;
    m->eval();
}

/* One E cycle; the bus signals are already set if it is an access. */
static void e_tick(RetrochipsMc6840 *t) {
    for (int i = 0; i < 3; i++) {
        if (!t->num[i]) continue;
        t->ph[i] += 2 * t->num[i];
        if (t->ph[i] >= t->den[i]) {
            t->ph[i] -= t->den[i];
            t->c_n ^= (uint8_t)(1 << i);
        }
    }
    edge(t, true);
    t->ticks++;
}

static bool valid(int timer) { return timer >= 1 && timer <= 3; }

extern "C" {

RetrochipsMc6840 *retrochips_mc6840_new(void) {
    RetrochipsMc6840 *t = new RetrochipsMc6840();
    t->m = new Vmc6840;
    t->c_n = 7;
    t->g_n = 0;
    retrochips_mc6840_reset(t);
    return t;
}

void retrochips_mc6840_free(RetrochipsMc6840 *t) {
    delete t->m;
    delete t;
}

void retrochips_mc6840_reset(RetrochipsMc6840 *t) {
    t->m->rst = 1;
    edge(t, false);
    edge(t, false);
    t->m->rst = 0;
    edge(t, false);
}

void retrochips_mc6840_tick(RetrochipsMc6840 *t, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) e_tick(t);
}

uint64_t retrochips_mc6840_ticks(const RetrochipsMc6840 *t) { return t->ticks; }

uint8_t retrochips_mc6840_read(RetrochipsMc6840 *t, int rs) {
    Vmc6840 *m = t->m;
    m->cs = 1; m->rw = 1; m->rs = rs & 7;
    m->eval();
    uint8_t v = m->dout;
    e_tick(t);
    return v;
}

void retrochips_mc6840_write(RetrochipsMc6840 *t, int rs, uint8_t val) {
    Vmc6840 *m = t->m;
    m->cs = 1; m->rw = 0; m->rs = rs & 7; m->din = val;
    e_tick(t);
}

uint8_t retrochips_mc6840_peek(RetrochipsMc6840 *t, int rs) {
    Vmc6840 *m = t->m;
    m->cs = 0; m->rs = rs & 7;
    m->eval();
    return m->dout;
}

void retrochips_mc6840_set_clock(RetrochipsMc6840 *t, int timer, int level) {
    if (!valid(timer)) return;
    uint8_t b = (uint8_t)(1 << (timer - 1));
    t->c_n = level ? (t->c_n | b) : (t->c_n & ~b);
}

void retrochips_mc6840_set_gate(RetrochipsMc6840 *t, int timer, int level) {
    if (!valid(timer)) return;
    uint8_t b = (uint8_t)(1 << (timer - 1));
    t->g_n = level ? (t->g_n | b) : (t->g_n & ~b);
}

void retrochips_mc6840_set_clock_ratio(RetrochipsMc6840 *t, int timer, uint32_t num,
                                       uint32_t den) {
    if (!valid(timer)) return;
    int i = timer - 1;
    if (den == 0 || num * 2 > den) num = 0;
    t->num[i] = num;
    t->den[i] = den;
    t->ph[i] = 0;
}

unsigned retrochips_mc6840_outputs(RetrochipsMc6840 *t) {
    t->m->eval();
    return t->m->o;
}

int retrochips_mc6840_irq(RetrochipsMc6840 *t) {
    t->m->eval();
    return t->m->irq_pull;
}

}  /* extern "C" */
