/*
 * i8237a_shim.cpp - retrochips_i8237a.h over the verilated 8237A core.
 *
 * Plumbing only: each CLK is one model clock with clk_en high; the memory
 * port and the device strobes are served on that clock from the host's
 * callbacks, as tb/tb_i8237a.cpp's board serves them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8237a.h"
#include "Vi8237a.h"
#include "verilated.h"

struct RetrochipsI8237a {
    Vi8237a *m;
    uint64_t clks;
    RetrochipsI8237aHost h;
    bool has_host;
    void *op;
    bool auto_hlda;
};

static int ch_of(Vi8237a *m) {
    for (int i = 0; i < 4; i++)
        if (m->dack_on & (1u << i)) return i;
    return 1;    /* memory-to-memory: channel 1's TC */
}

static void edge(Vi8237a *m) {
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
}

static void step(RetrochipsI8237a *e, bool en) {
    Vi8237a *m = e->m;
    m->clk_en = en;
    m->mem_done = 0; m->mem_err = 0;
    m->eval();
    if (m->mem_req) {
        int ch = m->mem_ch, err = 0;
        uint16_t a = m->mem_addr;
        if (m->mem_wr) {
            uint8_t v = m->mem_wdata;
            if (m->mem_fly) {
                v = (e->has_host && e->h.dev_read) ? e->h.dev_read(e->op, ch) : 0xff;
                m->dev_din = v;
            }
            if (e->has_host && e->h.mem_write) err = e->h.mem_write(e->op, ch, a, v);
        } else {
            uint8_t v = 0xff;
            if (e->has_host && e->h.mem_read) err = e->h.mem_read(e->op, ch, a, &v);
            m->mem_rdata = v;
        }
        if (err) m->mem_err = 1; else m->mem_done = 1;
        m->eval();
    }
    bool ws = m->dev_wr_stb;
    bool tc = en && m->eop_pull;
    int ch = ch_of(m);
    edge(m);
    if (ws && e->has_host && e->h.dev_write) e->h.dev_write(e->op, ch, m->dev_dout);
    if (tc && e->has_host && e->h.tc) e->h.tc(e->op, ch);
    m->cs = 0; m->rd = 0; m->wr = 0; m->mem_done = 0; m->mem_err = 0;
    m->eval();
    if (en) {
        e->clks++;
        if (e->auto_hlda) m->hlda = m->hrq;
    }
}

extern "C" {

RetrochipsI8237a *retrochips_i8237a_new(void) {
    RetrochipsI8237a *e = new RetrochipsI8237a();
    e->m = new Vi8237a;
    e->auto_hlda = true;
    e->m->ready = 1;
    retrochips_i8237a_reset(e);
    return e;
}
void retrochips_i8237a_free(RetrochipsI8237a *e) { delete e->m; delete e; }
void retrochips_i8237a_reset(RetrochipsI8237a *e) {
    e->m->rst = 1;
    step(e, false); step(e, false);
    e->m->rst = 0;
    e->m->hlda = 0;
    step(e, false);
}
void retrochips_i8237a_set_host(RetrochipsI8237a *e, const RetrochipsI8237aHost *h, void *opaque) {
    e->has_host = h != nullptr;
    if (h) e->h = *h;
    e->op = opaque;
}

uint8_t retrochips_i8237a_read(RetrochipsI8237a *e, int reg) {
    Vi8237a *m = e->m;
    m->cs = 1; m->rd = 1; m->a = reg & 15; m->eval();
    uint8_t v = m->dout_oe ? m->dout : 0xff;
    step(e, false);
    return v;
}
void retrochips_i8237a_write(RetrochipsI8237a *e, int reg, uint8_t v) {
    Vi8237a *m = e->m;
    m->cs = 1; m->wr = 1; m->a = reg & 15; m->din = v;
    step(e, false);
}

void retrochips_i8237a_set_dreq(RetrochipsI8237a *e, int ch, int level) {
    unsigned d = e->m->dreq;
    if (level) d |= 1u << (ch & 3); else d &= ~(1u << (ch & 3));
    e->m->dreq = d;
}
void retrochips_i8237a_set_ready(RetrochipsI8237a *e, int level) { e->m->ready = level != 0; }
void retrochips_i8237a_set_eop(RetrochipsI8237a *e, int asserted) { e->m->eop_in = asserted != 0; }
void retrochips_i8237a_set_auto_hlda(RetrochipsI8237a *e, int on) { e->auto_hlda = on != 0; }
void retrochips_i8237a_set_hlda(RetrochipsI8237a *e, int level) { e->m->hlda = level != 0; }

void retrochips_i8237a_clock(RetrochipsI8237a *e, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) step(e, true);
}
uint64_t retrochips_i8237a_clks(const RetrochipsI8237a *e) { return e->clks; }

int retrochips_i8237a_hrq(RetrochipsI8237a *e) { return e->m->hrq; }
int retrochips_i8237a_dack(RetrochipsI8237a *e) { return e->m->dack_on; }
int retrochips_i8237a_dack_pins(RetrochipsI8237a *e) { return e->m->dack; }
int retrochips_i8237a_aen(RetrochipsI8237a *e) { return e->m->aen; }
int retrochips_i8237a_eop(RetrochipsI8237a *e) { return e->m->eop_pull; }

}  /* extern "C" */
