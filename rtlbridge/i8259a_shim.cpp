/*
 * i8259a_shim.cpp - retrochips_i8259a.h over the verilated 8259A core.
 *
 * Plumbing only; the chip is rtl/i8259a/i8259a.sv. A pair is two
 * instances of the one model and this file is the board between them:
 * before every clock edge the slave's INT is copied onto the master's IR
 * line, and the master's CAS outputs (when it drives them) onto the
 * slave's CAS inputs. A strobe is one core clock with cs+rd, cs+wr or
 * inta, followed by an idle one; an IR change is followed by enough idle
 * clocks to pass the core's two synchronising flops and request latch
 * (twice that in a pair, for the slave's INT to reach the master).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8259a.h"
#include "Vi8259a.h"
#include "verilated.h"

struct RetrochipsI8259a {
    Vi8259a *c[2];
    int n;              // 1 or 2 chips
    int slave_ir;
    uint8_t ir[2];      // host's IR levels per chip
};

static void board(RetrochipsI8259a *p) {
    Vi8259a *m = p->c[0];
    uint8_t mir = p->ir[0];
    if (p->n == 2) {
        Vi8259a *s = p->c[1];
        s->eval();
        mir &= (uint8_t)~(1u << p->slave_ir);
        if (s->intr) mir |= (uint8_t)(1u << p->slave_ir);
        s->ir = p->ir[1];
        s->cas_in = m->cas_oe ? m->cas_out : 0;
        s->sp_in = 0;
    }
    m->ir = mir;
    m->cas_in = 0;
    m->sp_in = 1;
    for (int i = 0; i < p->n; i++) p->c[i]->eval();
}

static void edge(RetrochipsI8259a *p) {
    board(p);
    for (int i = 0; i < p->n; i++) { p->c[i]->clk = 0; p->c[i]->eval(); }
    for (int i = 0; i < p->n; i++) { p->c[i]->clk = 1; p->c[i]->eval(); }
}

static void idle(RetrochipsI8259a *p, int k) {
    for (int i = 0; i < p->n; i++) {
        Vi8259a *c = p->c[i];
        c->cs = 0; c->rd = 0; c->wr = 0; c->inta = 0;
    }
    while (k--) edge(p);
}

static void settle(RetrochipsI8259a *p) { idle(p, p->n == 2 ? 8 : 4); }

static RetrochipsI8259a *make(int n, int slave_ir) {
    RetrochipsI8259a *p = new RetrochipsI8259a();
    p->n = n;
    p->slave_ir = slave_ir & 7;
    for (int i = 0; i < n; i++) p->c[i] = new Vi8259a;
    retrochips_i8259a_reset(p);
    return p;
}

extern "C" {

RetrochipsI8259a *retrochips_i8259a_new(void) { return make(1, 0); }
RetrochipsI8259a *retrochips_i8259a_new_pair(int slave_ir) { return make(2, slave_ir); }

void retrochips_i8259a_free(RetrochipsI8259a *p) {
    if (!p) return;
    for (int i = 0; i < p->n; i++) { p->c[i]->final(); delete p->c[i]; }
    delete p;
}

void retrochips_i8259a_reset(RetrochipsI8259a *p) {
    for (int i = 0; i < p->n; i++) p->c[i]->rst = 1;
    idle(p, 4);
    for (int i = 0; i < p->n; i++) p->c[i]->rst = 0;
    settle(p);
}

uint8_t retrochips_i8259a_read(RetrochipsI8259a *p, int chip, int a0) {
    if (chip < 0 || chip >= p->n) return 0xff;
    Vi8259a *c = p->c[chip];
    c->cs = 1; c->rd = 1; c->a0 = a0 ? 1 : 0;
    board(p);
    uint8_t v = c->dout;
    edge(p);
    idle(p, 1);
    return v;
}

void retrochips_i8259a_write(RetrochipsI8259a *p, int chip, int a0, uint8_t val) {
    if (chip < 0 || chip >= p->n) return;
    Vi8259a *c = p->c[chip];
    c->cs = 1; c->wr = 1; c->a0 = a0 ? 1 : 0; c->din = val;
    edge(p);
    idle(p, 1);
}

void retrochips_i8259a_set_ir(RetrochipsI8259a *p, int line, int level) {
    int chip = line >> 3, bit = line & 7;
    if (line < 0 || chip >= p->n) return;
    if (p->n == 2 && chip == 0 && bit == p->slave_ir) return;   // the slave's INT
    uint8_t m = (uint8_t)(1u << bit);
    uint8_t v = level ? (uint8_t)(p->ir[chip] | m) : (uint8_t)(p->ir[chip] & ~m);
    if (v == p->ir[chip]) return;
    p->ir[chip] = v;
    settle(p);
}

int retrochips_i8259a_int_pin(RetrochipsI8259a *p) {
    board(p);
    return p->c[0]->intr;
}

int retrochips_i8259a_inta(RetrochipsI8259a *p) {
    for (int i = 0; i < p->n; i++) p->c[i]->inta = 1;
    board(p);
    int v = -1;
    for (int i = 0; i < p->n; i++)
        if (p->c[i]->dout_oe) { v = p->c[i]->dout; break; }
    edge(p);
    idle(p, 1);
    return v;
}

int retrochips_i8259a_ack(RetrochipsI8259a *p) {
    int b1 = retrochips_i8259a_inta(p);
    if (b1 == 0xcd) {                   // MCS-80/85: CALL, low, high
        int lo = retrochips_i8259a_inta(p);
        int hi = retrochips_i8259a_inta(p);
        if (lo < 0 || hi < 0) return -1;
        return hi << 8 | lo;
    }
    return retrochips_i8259a_inta(p);   // 8086: the vector
}

}  // extern "C"
