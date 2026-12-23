/*
 * cd2401_shim.cpp - retrochips_cd2401.h over the verilated CD2401 core.
 *
 * Plumbing only; the chip is rtl/cd2401/. One CLK period is one core
 * clock with clk_en high. A register access is the core's req/ack
 * handshake on clocks with clk_en low, so it takes no CLK time. The
 * host's received bytes wait in a queue here and are offered on the
 * core's rx_char port; the characters it sends are collected from
 * tx_char.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_cd2401.h"
#include "Vcd2401.h"
#include "verilated.h"

struct RetrochipsCd2401 {
    Vcd2401 *m;
    uint64_t ticks;
    uint8_t in_q[4][256];
    unsigned in_head[4], in_n[4];
    uint8_t out_q[4][256];
    unsigned out_head[4], out_n[4];
    unsigned rxd, cts, dcd, dsr;
};

static void drive(RetrochipsCd2401 *a) {
    Vcd2401 *m = a->m;
    unsigned v = 0, ch = 0;
    for (int c = 0; c < 4; c++) {
        if (a->in_n[c]) {
            v |= 1u << c;
            ch |= (unsigned)a->in_q[c][a->in_head[c]] << (8 * c);
        }
    }
    m->rx_char_valid = v;
    m->rx_char = ch;
    m->rxd = a->rxd; m->cts_n = a->cts; m->dcd_n = a->dcd; m->dsr_n = a->dsr;
    m->txcin = 0; m->rxcin = 0;
}

static void edge(RetrochipsCd2401 *a, bool en) {
    Vcd2401 *m = a->m;
    m->clk_en = en;
    drive(a);
    m->clk = 0; m->eval();
    unsigned took = m->rx_char_valid & m->rx_char_ready;
    m->clk = 1; m->eval();
    for (int c = 0; c < 4; c++) {
        if (took >> c & 1) { a->in_head[c] = (a->in_head[c] + 1) & 255; a->in_n[c]--; }
        if ((m->tx_char_valid >> c & 1) && a->out_n[c] < 256) {
            a->out_q[c][(a->out_head[c] + a->out_n[c]) & 255] = (uint8_t)(m->tx_char >> (8 * c));
            a->out_n[c]++;
        }
    }
    m->clk_en = 0;
}

static unsigned access(RetrochipsCd2401 *a, int we, int wide, int addr, unsigned d) {
    Vcd2401 *m = a->m;
    m->req = 1; m->we = we; m->wide = wide; m->addr = addr & 0xff; m->wdata = d;
    int n = 0;
    do { edge(a, false); } while (!m->ack && ++n < 8);
    unsigned v = m->rdata;
    m->req = 0;
    edge(a, false);
    return v;
}

extern "C" {

RetrochipsCd2401 *retrochips_cd2401_new(void) {
    RetrochipsCd2401 *a = new RetrochipsCd2401();
    a->m = new Vcd2401;
    a->rxd = a->cts = a->dcd = a->dsr = 0xf;
    retrochips_cd2401_reset(a);
    return a;
}

void retrochips_cd2401_free(RetrochipsCd2401 *a) {
    a->m->final();
    delete a->m;
    delete a;
}

void retrochips_cd2401_reset(RetrochipsCd2401 *a) {
    a->m->rst = 1;
    for (int i = 0; i < 4; i++) edge(a, true);
    a->m->rst = 0;
    edge(a, false);
}

void retrochips_cd2401_tick(RetrochipsCd2401 *a, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) edge(a, true);
    a->ticks += n;
}

uint64_t retrochips_cd2401_ticks(const RetrochipsCd2401 *a) { return a->ticks; }

uint8_t retrochips_cd2401_read(RetrochipsCd2401 *a, int addr) {
    return (uint8_t)access(a, 0, 0, addr, 0);
}
void retrochips_cd2401_write(RetrochipsCd2401 *a, int addr, uint8_t v) {
    access(a, 1, 0, addr, v);
}
uint16_t retrochips_cd2401_read16(RetrochipsCd2401 *a, int addr) {
    return (uint16_t)access(a, 0, 1, addr & ~1, 0);
}
void retrochips_cd2401_write16(RetrochipsCd2401 *a, int addr, uint16_t v) {
    access(a, 1, 1, addr & ~1, v);
}

unsigned retrochips_cd2401_irq(RetrochipsCd2401 *a) {
    Vcd2401 *m = a->m;
    return (m->irq_mdm ? 1u : 0u) | (m->irq_tx ? 2u : 0u) | (m->irq_rx ? 4u : 0u);
}

int retrochips_cd2401_iack(RetrochipsCd2401 *a, int level) {
    Vcd2401 *m = a->m;
    m->iack_req = 1; m->iack_addr = level & 0xff;
    int n = 0;
    do { edge(a, false); } while (!m->iack_ack && ++n < 8);
    int v = m->iack_hit ? (int)m->iack_vec : -1;
    m->iack_req = 0;
    edge(a, false);
    return v;
}

static void set_bit(unsigned &v, int ch, int level) {
    v = (v & ~(1u << ch)) | ((level ? 1u : 0u) << ch);
}

void retrochips_cd2401_set_modem(RetrochipsCd2401 *a, int ch, int cts_n, int dcd_n, int dsr_n) {
    set_bit(a->cts, ch & 3, cts_n);
    set_bit(a->dcd, ch & 3, dcd_n);
    set_bit(a->dsr, ch & 3, dsr_n);
}

void retrochips_cd2401_get_modem(RetrochipsCd2401 *a, int ch, int *rts_n, int *dtr_n) {
    if (rts_n) *rts_n = a->m->rts_n >> (ch & 3) & 1;
    if (dtr_n) *dtr_n = a->m->dtr_n >> (ch & 3) & 1;
}

int retrochips_cd2401_rx_put(RetrochipsCd2401 *a, int ch, uint8_t b) {
    ch &= 3;
    if (a->in_n[ch] >= 256) return 0;
    a->in_q[ch][(a->in_head[ch] + a->in_n[ch]) & 255] = b;
    a->in_n[ch]++;
    return 1;
}

unsigned retrochips_cd2401_rx_pending(const RetrochipsCd2401 *a, int ch) { return a->in_n[ch & 3]; }

int retrochips_cd2401_tx_get(RetrochipsCd2401 *a, int ch, uint8_t *b) {
    ch &= 3;
    if (!a->out_n[ch]) return 0;
    *b = a->out_q[ch][a->out_head[ch]];
    a->out_head[ch] = (a->out_head[ch] + 1) & 255;
    a->out_n[ch]--;
    return 1;
}

void retrochips_cd2401_set_rxd(RetrochipsCd2401 *a, int ch, int level) { set_bit(a->rxd, ch & 3, level); }
int retrochips_cd2401_txd(RetrochipsCd2401 *a, int ch) { return a->m->txd >> (ch & 3) & 1; }

}  // extern "C"
