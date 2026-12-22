/*
 * wd33c93_shim.cpp - retrochips_wd33c93.h over the verilated WD33C93 and
 * SCSI target (wd33c93_scsi_bus.sv, built as an A and as a B).
 *
 * Plumbing only: the service of the target's host port on every model
 * clock (command, response, DATA IN and DATA OUT handshakes) with the
 * host's callbacks behind it, and the DMA side of the chip's port.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_wd33c93.h"
#include "Vwd33c93a.h"
#include "Vwd33c93b.h"
#include "verilated.h"

struct RetrochipsWd33c93 {
    Vwd33c93a *a;
    Vwd33c93b *b;
    uint64_t clks;
    uint8_t id_mask;
    RetrochipsWd33c93Host h;
    bool has_host;
    void *op;
    bool acked, held;
    int dir;
    uint32_t len;
    uint8_t status, hb;
    uint32_t pull;
};

template <typename M> static void step(RetrochipsWd33c93 *w, M *m, bool clk_en) {
    m->clk_en = clk_en;
    m->tgt_tick = 1;
    m->ext_pull = w->pull;
    m->id_mask = w->id_mask;
    m->eval();
    bool f_cmd = false;
    m->cmd_ack = m->cmd_valid && !w->acked;
    if (m->cmd_ack) {
        uint8_t cdb[16];
        for (int i = 0; i < 16; i++)
            cdb[i] = (m->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
        w->dir = 0; w->len = 0; w->status = 2;
        if (w->has_host && w->h.command)
            w->h.command(w->op, m->cmd_id, m->cmd_lun, cdb, m->cmd_len,
                         &w->dir, &w->len, &w->status);
        w->held = false;
        f_cmd = true;
    }
    m->rsp_valid = m->rsp_ready;
    m->rsp_dir = w->dir;
    m->rsp_len = w->len;
    m->rsp_status = w->status;
    bool f_rsp = m->rsp_valid && m->rsp_ready;
    if (!w->held && w->dir == 1 && w->has_host && w->h.data_in &&
        w->h.data_in(w->op, &w->hb))
        w->held = true;
    m->di_valid = w->held;
    m->di_byte = w->hb;
    bool f_di = m->di_valid && m->di_ready;
    m->do_ready = 1;
    bool f_do = m->do_valid;
    uint8_t dob = m->do_byte;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    if (f_cmd) w->acked = true;
    if (f_rsp) w->acked = false;
    if (f_di) w->held = false;
    if (f_do && w->has_host && w->h.data_out) w->h.data_out(w->op, dob);
    m->cs = 0;
    m->dack = 0;
    m->clk_en = 0;
    m->eval();
}

template <typename M> static void tick(RetrochipsWd33c93 *w, M *m, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        step(w, m, true);
        step(w, m, false);
        w->clks++;
    }
}

/* one CLK: the chip's step, then the access on the clock after it */
template <typename M> static uint8_t access(RetrochipsWd33c93 *w, M *m, int rw, int a0,
                                            uint8_t v) {
    step(w, m, true);
    m->cs = 1; m->rw = rw; m->a0 = a0 & 1; m->din = v; m->dp_in = 1;
    m->clk_en = 0;
    m->eval();
    uint8_t r = m->dout;
    step(w, m, false);
    w->clks++;
    return r;
}

template <typename M> static void reset(RetrochipsWd33c93 *w, M *m) {
    m->rst = 1; m->mr = 0; m->ale = 0;
    for (int i = 0; i < 8; i++) step(w, m, (i & 1) == 0);
    m->rst = 0;
    for (int i = 0; i < 4; i++) step(w, m, (i & 1) == 0);
}

template <typename M> static void mr(RetrochipsWd33c93 *w, M *m) {
    m->mr = 1;
    step(w, m, true);
    step(w, m, false);
    m->mr = 0;
    w->clks++;
}

template <typename M> static int dma(RetrochipsWd33c93 *w, M *m, int to_mem, uint8_t *buf,
                                     int n, uint32_t max_clks) {
    int moved = 0;
    uint32_t spent = 0;
    while (moved < n && !m->irq) {
        if (m->drq) {
            m->dack = 1;
            m->dack_rw = to_mem ? 1 : 0;
            m->dack_din = to_mem ? 0 : buf[moved];
            m->dp_in = 1;
            m->clk_en = 0;
            m->eval();
            if (to_mem) buf[moved] = m->dack_dout;
            step(w, m, false);
            moved++;
        } else {
            if (spent++ >= max_clks) break;
            tick(w, m, 1);
        }
    }
    return moved;
}

#define CALL(f, ...) (w->a ? f(w, w->a, ##__VA_ARGS__) : f(w, w->b, ##__VA_ARGS__))

extern "C" {

RetrochipsWd33c93 *retrochips_wd33c93_new(int variant) {
    RetrochipsWd33c93 *w = new RetrochipsWd33c93();
    if (variant == RETROCHIPS_WD33C93B) w->b = new Vwd33c93b;
    else w->a = new Vwd33c93a;
    retrochips_wd33c93_reset(w);
    return w;
}
void retrochips_wd33c93_free(RetrochipsWd33c93 *w) { delete w->a; delete w->b; delete w; }
void retrochips_wd33c93_reset(RetrochipsWd33c93 *w) {
    w->acked = w->held = false; w->dir = 0;
    CALL(reset);
}
void retrochips_wd33c93_mr(RetrochipsWd33c93 *w) { CALL(mr); }
void retrochips_wd33c93_set_target(RetrochipsWd33c93 *w, uint8_t id_mask,
                                   const RetrochipsWd33c93Host *h, void *opaque) {
    w->id_mask = id_mask;
    w->has_host = h != nullptr;
    if (h) w->h = *h;
    w->op = opaque;
}
void retrochips_wd33c93_tick(RetrochipsWd33c93 *w, uint64_t n) { CALL(tick, n); }
uint64_t retrochips_wd33c93_clks(const RetrochipsWd33c93 *w) { return w->clks; }

uint8_t retrochips_wd33c93_read(RetrochipsWd33c93 *w, int a0) { return CALL(access, 1, a0, 0); }
void retrochips_wd33c93_write(RetrochipsWd33c93 *w, int a0, uint8_t v) { CALL(access, 0, a0, v); }

int retrochips_wd33c93_irq(RetrochipsWd33c93 *w) { return w->a ? w->a->irq : w->b->irq; }
int retrochips_wd33c93_drq(RetrochipsWd33c93 *w) { return w->a ? w->a->drq : w->b->drq; }

int retrochips_wd33c93_dma(RetrochipsWd33c93 *w, int to_mem, uint8_t *buf, int n,
                           uint32_t max_clks) {
    return CALL(dma, to_mem, buf, n, max_clks);
}

void retrochips_wd33c93_set_pull(RetrochipsWd33c93 *w, uint32_t pull) { w->pull = pull & 0x3ffff; }
uint32_t retrochips_wd33c93_lines(RetrochipsWd33c93 *w) {
    uint32_t l = w->a ? w->a->line_n : w->b->line_n;
    return ~l & 0x3ffff;
}

}  /* extern "C" */
