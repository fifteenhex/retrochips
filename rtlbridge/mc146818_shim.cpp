/*
 * mc146818_shim.cpp - retrochips_mc146818.h over the verilated MC146818
 * core. Plumbing only; the chip is rtl/mc146818/mc146818.sv.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc146818.h"
#include "Vmc146818.h"
#include "verilated.h"

struct RetrochipsMc146818 {
    Vmc146818 *m;
    uint64_t ticks;
    uint8_t addr;
};

static void clock(RetrochipsMc146818 *r, bool osc) {
    Vmc146818 *m = r->m;
    m->osc_en = osc;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->osc_en = 0;
    m->acc = 0;
    m->cs = 0;
}

static uint8_t access(RetrochipsMc146818 *r, int rw, int reg, uint8_t d) {
    Vmc146818 *m = r->m;
    m->cs = 1; m->acc = 1; m->rw = rw; m->addr = reg & 63; m->din = d;
    m->eval();
    uint8_t v = m->dout;
    clock(r, false);
    m->eval();
    return v;
}

extern "C" {

RetrochipsMc146818 *retrochips_mc146818_new(void) {
    RetrochipsMc146818 *r = new RetrochipsMc146818();
    r->m = new Vmc146818;
    r->m->reset_n = 1; r->m->ps = 1; r->m->ckfs = 0; r->m->osc1 = 0;
    r->m->rst = 1;
    for (int i = 0; i < 4; i++) clock(r, false);
    r->m->rst = 0;
    clock(r, false);
    r->m->eval();
    return r;
}
void retrochips_mc146818_free(RetrochipsMc146818 *r) {
    delete r->m;
    delete r;
}

void retrochips_mc146818_tick(RetrochipsMc146818 *r, uint64_t n) {
    Vmc146818 *m = r->m;
    m->osc_en = 1; m->cs = 0; m->acc = 0;
    for (uint64_t i = 0; i < n; i++) {
        m->clk = 0; m->eval();
        m->clk = 1; m->eval();
    }
    m->osc_en = 0;
    m->eval();
    r->ticks += n;
}
uint64_t retrochips_mc146818_ticks(const RetrochipsMc146818 *r) { return r->ticks; }

uint64_t retrochips_mc146818_run_updates(RetrochipsMc146818 *r, unsigned n,
                                         uint64_t cap) {
    uint64_t t = 0;
    int last = retrochips_mc146818_peek(r, RETROCHIPS_MC146818_REG_A) >> 7;
    while (n && t < cap) {
        retrochips_mc146818_tick(r, 1);
        t++;
        int uip = retrochips_mc146818_peek(r, RETROCHIPS_MC146818_REG_A) >> 7;
        if (last && !uip) n--;
        last = uip;
    }
    return t;
}

uint8_t retrochips_mc146818_read(RetrochipsMc146818 *r, int reg) {
    return access(r, 1, reg, 0);
}
void retrochips_mc146818_write(RetrochipsMc146818 *r, int reg, uint8_t val) {
    access(r, 0, reg, val);
}
uint8_t retrochips_mc146818_peek(RetrochipsMc146818 *r, int reg) {
    r->m->cs = 0; r->m->addr = reg & 63; r->m->eval();
    return r->m->dout;
}

/* AS latches AD5..AD0: the chip has no AD6/AD7 address bits */
void retrochips_mc146818_write_addr(RetrochipsMc146818 *r, uint8_t ad) {
    r->addr = ad & 63;
}
uint8_t retrochips_mc146818_read_data(RetrochipsMc146818 *r) {
    return access(r, 1, r->addr, 0);
}
void retrochips_mc146818_write_data(RetrochipsMc146818 *r, uint8_t val) {
    access(r, 0, r->addr, val);
}

void retrochips_mc146818_set_pins(RetrochipsMc146818 *r, int reset_n, int ps,
                                  int ckfs) {
    r->m->reset_n = !!reset_n; r->m->ps = !!ps; r->m->ckfs = !!ckfs;
    clock(r, false);     /* the level is sampled on a core clock */
    r->m->eval();
}
int retrochips_mc146818_irq(RetrochipsMc146818 *r) { r->m->eval(); return r->m->irq_pull; }
int retrochips_mc146818_sqw(RetrochipsMc146818 *r) { r->m->eval(); return r->m->sqw; }

}  /* extern "C" */
