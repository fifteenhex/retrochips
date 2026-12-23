/*
 * omti8621_shim.cpp - retrochips_omti8621.h over the verilated OMTI 8621
 * (rtl/omti8621/omti8621.sv).
 *
 * Plumbing only: the controller-side port is served on every model clock,
 * as tb/tb_omti8621.cpp does it, with the host's callbacks behind it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_omti8621.h"
#include "Vomti8621.h"
#include "verilated.h"

struct RetrochipsOmti8621 {
    Vomti8621 *m;
    uint64_t clks;
    RetrochipsOmti8621Host h;
    bool has_host;
    void *op;
    bool acked, held;
    int dir;
    uint32_t len;
    uint8_t status, hb;
};

static void step(RetrochipsOmti8621 *e) {
    Vomti8621 *m = e->m;
    m->tick = 1;
    m->eval();
    bool f_cmd = false;
    m->cmd_ack = m->cmd_valid && !e->acked;
    if (m->cmd_ack) {
        uint8_t cdb[16];
        for (int i = 0; i < 16; i++)
            cdb[i] = (m->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
        e->dir = 0; e->len = 0; e->status = 0x02;
        if (e->has_host && e->h.command)
            e->h.command(e->op, m->cmd_id, m->cmd_lun, cdb, m->cmd_len,
                         &e->dir, &e->len, &e->status);
        e->held = false;
        f_cmd = true;
    }
    m->rsp_valid = m->rsp_ready;
    m->rsp_dir = e->dir;
    m->rsp_len = e->len;
    m->rsp_status = e->status;
    bool f_rsp = m->rsp_valid && m->rsp_ready;
    if (!e->held && e->dir == 1 && m->di_ready && e->has_host && e->h.data_in &&
        e->h.data_in(e->op, &e->hb))
        e->held = true;
    m->di_valid = e->held;
    m->di_byte = e->hb;
    m->do_ready = 1;
    m->eval();
    bool f_di = m->di_valid && m->di_ready;
    bool f_do = m->do_valid;
    uint8_t dob = m->do_byte;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    if (f_cmd) e->acked = true;
    if (f_rsp) e->acked = false;
    if (f_di) e->held = false;
    if (f_do && e->has_host && e->h.data_out) e->h.data_out(e->op, dob);
    if (m->bus_reset) {
        e->acked = false; e->held = false; e->dir = 0;
        if (e->has_host && e->h.reset) e->h.reset(e->op);
    }
    m->cs = 0; m->rd = 0; m->wr = 0; m->wide = 0; m->dack = 0;
    m->eval();
    e->clks++;
}

static uint16_t access(RetrochipsOmti8621 *e, int cs, int dack, int rd, int port,
                       int wide, uint16_t v) {
    Vomti8621 *m = e->m;
    m->cs = cs; m->dack = dack; m->rd = rd; m->wr = !rd;
    m->addr = port & 3; m->wide = wide; m->din = v;
    m->eval();
    uint16_t r = m->dout;
    if (!(m->dout_oe & 1)) r |= 0x00ff;
    if (!(m->dout_oe & 2)) r |= 0xff00;
    step(e);
    return r;
}

extern "C" {

RetrochipsOmti8621 *retrochips_omti8621_new(uint8_t jumpers) {
    RetrochipsOmti8621 *e = new RetrochipsOmti8621();
    e->m = new Vomti8621;
    e->m->jumpers = jumpers;
    retrochips_omti8621_reset(e);
    return e;
}
void retrochips_omti8621_free(RetrochipsOmti8621 *e) { delete e->m; delete e; }
void retrochips_omti8621_reset(RetrochipsOmti8621 *e) {
    e->acked = e->held = false; e->dir = 0;
    e->m->rst = 1;
    for (int i = 0; i < 4; i++) step(e);
    e->m->rst = 0;
    for (int i = 0; i < 4; i++) step(e);
}
void retrochips_omti8621_set_jumpers(RetrochipsOmti8621 *e, uint8_t j) { e->m->jumpers = j; }
void retrochips_omti8621_set_host(RetrochipsOmti8621 *e, const RetrochipsOmti8621Host *h,
                                  void *opaque) {
    e->has_host = h != nullptr;
    if (h) e->h = *h;
    e->op = opaque;
}
void retrochips_omti8621_tick(RetrochipsOmti8621 *e, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) step(e);
}
uint64_t retrochips_omti8621_clks(const RetrochipsOmti8621 *e) { return e->clks; }

uint8_t retrochips_omti8621_read(RetrochipsOmti8621 *e, int port) {
    return access(e, 1, 0, 1, port, 0, 0) & 0xff;
}
void retrochips_omti8621_write(RetrochipsOmti8621 *e, int port, uint8_t v) {
    access(e, 1, 0, 0, port, 0, v);
}
uint16_t retrochips_omti8621_read16(RetrochipsOmti8621 *e) { return access(e, 1, 0, 1, 0, 1, 0); }
void retrochips_omti8621_write16(RetrochipsOmti8621 *e, uint16_t v) { access(e, 1, 0, 0, 0, 1, v); }
uint16_t retrochips_omti8621_dma_read(RetrochipsOmti8621 *e) { return access(e, 0, 1, 1, 0, 1, 0); }
void retrochips_omti8621_dma_write(RetrochipsOmti8621 *e, uint16_t v) { access(e, 0, 1, 0, 0, 1, v); }

int retrochips_omti8621_irq(RetrochipsOmti8621 *e) { return e->m->irq; }
int retrochips_omti8621_drq(RetrochipsOmti8621 *e) { return e->m->drq; }
int retrochips_omti8621_busy(RetrochipsOmti8621 *e) { return e->m->busy; }

}  /* extern "C" */
