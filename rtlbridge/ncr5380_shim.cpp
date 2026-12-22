/*
 * ncr5380_shim.cpp - retrochips_ncr5380.h over the verilated 5380 and SCSI
 * target (ncr5380_scsi_bus.sv, built as the 5380 and as the 53C80).
 *
 * Plumbing only: the target's host port is served on every model clock,
 * as tb/tb_ncr5380_scsi_bus.cpp does it, with the host's callbacks
 * behind it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ncr5380.h"
#include "Vncr5380_n.h"
#include "Vncr5380_c.h"
#include "verilated.h"

struct RetrochipsNcr5380 {
    Vncr5380_n *n;
    Vncr5380_c *c;
    uint64_t clks;
    uint8_t id_mask;
    RetrochipsNcr5380Host h;
    bool has_host;
    void *op;
    bool acked, held;
    int dir;
    uint32_t len;
    uint8_t status, hb;
    uint32_t pull;
};

template <typename M> static void step(RetrochipsNcr5380 *e, M *m) {
    m->tick = 1;
    m->tgt_tick = 1;
    m->ext_pull = e->pull;
    m->id_mask = e->id_mask;
    m->eval();
    bool f_cmd = false;
    m->cmd_ack = m->cmd_valid && !e->acked;
    if (m->cmd_ack) {
        uint8_t cdb[16];
        for (int i = 0; i < 16; i++)
            cdb[i] = (m->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
        e->dir = 0; e->len = 0; e->status = 2;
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
    if (!e->held && e->dir == 1 && e->has_host && e->h.data_in &&
        e->h.data_in(e->op, &e->hb))
        e->held = true;
    m->di_valid = e->held;
    m->di_byte = e->hb;
    bool f_di = m->di_valid && m->di_ready;
    m->do_ready = 1;
    bool f_do = m->do_valid;
    uint8_t dob = m->do_byte;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    if (f_cmd) e->acked = true;
    if (f_rsp) e->acked = false;
    if (f_di) e->held = false;
    if (f_do && e->has_host && e->h.data_out) e->h.data_out(e->op, dob);
    m->cs = 0;
    m->dma_rd = 0;
    m->dma_wr = 0;
    m->eval();
    e->clks++;
}

template <typename M> static void tick(RetrochipsNcr5380 *e, M *m, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) step(e, m);
}

template <typename M> static uint8_t access(RetrochipsNcr5380 *e, M *m, int rd, int reg, uint8_t v) {
    m->cs = 1; m->rd = rd; m->a = reg & 7; m->din = v;
    m->eval();
    uint8_t r = m->dout;
    step(e, m);
    return r;
}

template <typename M> static void reset(RetrochipsNcr5380 *e, M *m) {
    m->rst = 1;
    for (int i = 0; i < 4; i++) step(e, m);
    m->rst = 0;
    for (int i = 0; i < 4; i++) step(e, m);
}

template <typename M> static int dma(RetrochipsNcr5380 *e, M *m, int to_mem, uint8_t *buf,
                                     int n, int eop, uint32_t max_clks) {
    int moved = 0;
    uint32_t waited = 0;
    while (moved < n) {
        if (!m->drq) {
            if (waited++ >= max_clks) break;
            step(e, m);
            continue;
        }
        m->dack = 1;
        m->eop = eop && moved == n - 1;
        m->dma_din = to_mem ? 0 : buf[moved];
        step(e, m); step(e, m);
        if (to_mem) { buf[moved] = m->dma_dout; m->dma_rd = 1; }
        else m->dma_wr = 1;
        step(e, m);
        m->dack = 0; m->eop = 0;
        step(e, m);
        moved++;
    }
    return moved;
}

#define CALL(f, ...) (e->n ? f(e, e->n, ##__VA_ARGS__) : f(e, e->c, ##__VA_ARGS__))

extern "C" {

RetrochipsNcr5380 *retrochips_ncr5380_new(int variant) {
    RetrochipsNcr5380 *e = new RetrochipsNcr5380();
    if (variant == RETROCHIPS_NCR53C80) e->c = new Vncr5380_c;
    else e->n = new Vncr5380_n;
    retrochips_ncr5380_reset(e);
    return e;
}
void retrochips_ncr5380_free(RetrochipsNcr5380 *e) { delete e->n; delete e->c; delete e; }
void retrochips_ncr5380_reset(RetrochipsNcr5380 *e) {
    e->acked = e->held = false; e->dir = 0;
    CALL(reset);
}
void retrochips_ncr5380_set_target(RetrochipsNcr5380 *e, uint8_t id_mask,
                                   const RetrochipsNcr5380Host *h, void *opaque) {
    e->id_mask = id_mask;
    e->has_host = h != nullptr;
    if (h) e->h = *h;
    e->op = opaque;
}
void retrochips_ncr5380_tick(RetrochipsNcr5380 *e, uint64_t n) { CALL(tick, n); }
uint64_t retrochips_ncr5380_clks(const RetrochipsNcr5380 *e) { return e->clks; }

uint8_t retrochips_ncr5380_read(RetrochipsNcr5380 *e, int reg) { return CALL(access, 1, reg, 0); }
void retrochips_ncr5380_write(RetrochipsNcr5380 *e, int reg, uint8_t v) { CALL(access, 0, reg, v); }

int retrochips_ncr5380_irq(RetrochipsNcr5380 *e) { return e->n ? e->n->irq : e->c->irq; }
int retrochips_ncr5380_drq(RetrochipsNcr5380 *e) { return e->n ? e->n->drq : e->c->drq; }
int retrochips_ncr5380_ready(RetrochipsNcr5380 *e) { return e->n ? e->n->ready : e->c->ready; }

int retrochips_ncr5380_dma(RetrochipsNcr5380 *e, int to_mem, uint8_t *buf, int n,
                           int eop, uint32_t max_clks) {
    return CALL(dma, to_mem, buf, n, eop, max_clks);
}

void retrochips_ncr5380_set_pull(RetrochipsNcr5380 *e, uint32_t pull) { e->pull = pull & 0x3ffff; }
uint32_t retrochips_ncr5380_lines(RetrochipsNcr5380 *e) {
    uint32_t l = e->n ? e->n->line_n : e->c->line_n;
    return ~l & 0x3ffff;
}

}  /* extern "C" */
