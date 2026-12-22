/*
 * esp_shim.cpp - retrochips_esp.h over the verilated 53C96 and SCSI target
 * (esp53c96_scsi_bus.sv, built with PDMA = 0 and 1, and as the 53C90 and
 * 53C90A/B with PDMA = 0).
 *
 * Plumbing only. What it adds is the service of the target's host port
 * on every model clock (command, response, DATA IN and DATA OUT
 * handshakes), the way tb/tb_esp_scsi_bus.cpp does it, but with the
 * host's callbacks behind it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_esp.h"
#include "Vesp_win.h"
#include "Vesp_dack.h"
#include "Vesp_c90.h"
#include "Vesp_c90a.h"
#include "verilated.h"

#include <cstring>

struct RetrochipsEsp {
    int variant;
    Vesp_win *w;
    Vesp_dack *d;
    Vesp_c90 *c;
    Vesp_c90a *ca;
    uint64_t clks;
    uint8_t id_mask;
    RetrochipsEspHost h;
    bool has_host;
    void *op;
    bool acked, held;
    int dir;
    uint32_t len;
    uint8_t status, hb;
    uint32_t pull;
};

template <typename M> static void step(RetrochipsEsp *e, M *m, bool clk_en) {
    m->clk_en = clk_en;
    m->tgt_tick = 1;
    m->ext_pull = e->pull;
    m->id_mask = e->id_mask;
    m->eval();
    // the host's side of the target, before the edge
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
    m->dack = 0;
    m->clk_en = 0;
    m->eval();
}

template <typename M> static void tick(RetrochipsEsp *e, M *m, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        step(e, m, true);
        step(e, m, false);
        e->clks++;
    }
}

/* one CLK: the chip's step, then the access on the clock after it */
template <typename M> static uint8_t access(RetrochipsEsp *e, M *m, int rw, int reg, uint8_t v) {
    step(e, m, true);
    m->cs = 1; m->rw = rw; m->rs = reg & 15; m->din = v;
    m->clk_en = 0;
    m->eval();
    uint8_t r = m->dout;
    step(e, m, false);
    e->clks++;
    return r;
}

template <typename M> static void reset(RetrochipsEsp *e, M *m) {
    m->rst = 1;
    for (int i = 0; i < 8; i++) step(e, m, (i & 1) == 0);
    m->rst = 0;
    for (int i = 0; i < 4; i++) step(e, m, (i & 1) == 0);
}

template <typename M> static int irq_of(RetrochipsEsp *, M *m) { return m->irq; }
template <typename M> static int drq_of(RetrochipsEsp *, M *m) { return m->drq; }
template <typename M> static int reseto_of(RetrochipsEsp *, M *m) { return m->reseto; }
template <typename M> static uint32_t lines_of(RetrochipsEsp *, M *m) { return m->line_n; }

/* the bare DMA port: one /DACK cycle per model clock, as many bytes as
 * the chip takes (dack_k: one or two on a 53C96, one on a 53C90) */
template <typename M> static int dma(RetrochipsEsp *e, M *m, int to_mem, uint8_t *buf, int n) {
    int moved = 0;
    while (moved < n) {
        m->clk_en = 0;
        m->dack_rw = to_mem ? 1 : 0;
        m->dack_n = (n - moved >= 2) ? 2 : 1;
        m->dack_din = to_mem ? 0 : (uint16_t)(buf[moved] << 8 |
                                              (moved + 1 < n ? buf[moved + 1] : 0));
        m->eval();
        if (!m->dack_ok) break;
        int k = m->dack_k;
        uint16_t d = m->dack_dout;
        m->dack = 1;
        step(e, m, false);
        if (to_mem) {
            buf[moved] = d >> 8;
            if (k == 2) buf[moved + 1] = d & 0xff;
        }
        moved += k;
    }
    return moved;
}

#define CALL(f, ...) (e->w ? f(e, e->w, ##__VA_ARGS__) : e->d ? f(e, e->d, ##__VA_ARGS__) : \
                      e->c ? f(e, e->c, ##__VA_ARGS__) : f(e, e->ca, ##__VA_ARGS__))

extern "C" {

RetrochipsEsp *retrochips_esp_new(int variant) {
    RetrochipsEsp *e = new RetrochipsEsp();
    e->variant = variant;
    if (variant == RETROCHIPS_ESP_PDMA) e->w = new Vesp_win;
    else if (variant == RETROCHIPS_ESP_53C90) e->c = new Vesp_c90;
    else if (variant == RETROCHIPS_ESP_53C90A) e->ca = new Vesp_c90a;
    else e->d = new Vesp_dack;
    retrochips_esp_reset(e);
    return e;
}
void retrochips_esp_free(RetrochipsEsp *e) {
    delete e->w; delete e->d; delete e->c; delete e->ca; delete e;
}
void retrochips_esp_reset(RetrochipsEsp *e) {
    e->acked = e->held = false; e->dir = 0;
    CALL(reset);
}
void retrochips_esp_set_target(RetrochipsEsp *e, uint8_t id_mask,
                               const RetrochipsEspHost *h, void *opaque) {
    e->id_mask = id_mask;
    e->has_host = h != nullptr;
    if (h) e->h = *h;
    e->op = opaque;
}
void retrochips_esp_tick(RetrochipsEsp *e, uint64_t n) { CALL(tick, n); }
uint64_t retrochips_esp_clks(const RetrochipsEsp *e) { return e->clks; }

uint8_t retrochips_esp_read(RetrochipsEsp *e, int reg) { return CALL(access, 1, reg, 0); }
void retrochips_esp_write(RetrochipsEsp *e, int reg, uint8_t v) { CALL(access, 0, reg, v); }

int retrochips_esp_irq(RetrochipsEsp *e) { return CALL(irq_of); }
int retrochips_esp_drq(RetrochipsEsp *e) { return CALL(drq_of); }
int retrochips_esp_reseto(RetrochipsEsp *e) { return CALL(reseto_of); }

int retrochips_esp_dma(RetrochipsEsp *e, int to_mem, uint8_t *buf, int n) {
    if (e->w) return 0;
    return CALL(dma, to_mem, buf, n);
}

int retrochips_esp_pdma(RetrochipsEsp *e, int read, int siz, uint32_t wdata,
                        uint32_t *rdata, uint32_t max_clks) {
    if (!e->w) return 2;
    Vesp_win *m = e->w;
    m->preq = 1; m->prw = read ? 1 : 0; m->psiz = siz & 3; m->pdin = wdata;
    int rc = 2;
    for (uint32_t i = 0; i < max_clks && rc == 2; i++) {
        for (int ph = 0; ph < 2 && rc == 2; ph++) {
            step(e, m, ph == 0);
            if (m->pack) { if (rdata) *rdata = m->pdout; rc = 0; }
            else if (m->perr) rc = 1;
        }
        e->clks++;
    }
    m->preq = 0;
    step(e, m, false);
    return rc;
}

void retrochips_esp_set_pull(RetrochipsEsp *e, uint32_t pull) { e->pull = pull & 0x3ffff; }
uint32_t retrochips_esp_lines(RetrochipsEsp *e) {
    uint32_t l = CALL(lines_of);
    return ~l & 0x3ffff;
}

}  /* extern "C" */
