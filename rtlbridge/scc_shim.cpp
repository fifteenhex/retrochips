/*
 * scc_shim.cpp - retrochips_scc.h over the verilated Z85C30.
 *
 * Plumbing only; the chip is rtl/z85c30/. The one thing this file adds
 * is a 64-character queue per channel for the core's tx_char_valid
 * pulses, which are one model clock long.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_scc.h"
#include "Vz85c30.h"
#include "verilated.h"

#include <cstdlib>

namespace {
struct Q {
    uint8_t b[64];
    unsigned head = 0, n = 0;
    void push(uint8_t c) {
        if (n == 64) { head = (head + 1) & 63; n--; }
        b[(head + n) & 63] = c; n++;
    }
    bool pop(uint8_t *c) {
        if (!n) return false;
        *c = b[head]; head = (head + 1) & 63; n--;
        return true;
    }
};
}

struct RetrochipsScc {
    Vz85c30 *m;
    uint64_t pclks;
    unsigned num[2], den[2], acc[2];
    Q txq[2];
};

static void clk1(RetrochipsScc *s, bool pclk, unsigned rtxc) {
    Vz85c30 *m = s->m;
    m->pclk_en = pclk;
    m->rtxc_en = rtxc;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    for (int c = 0; c < 2; c++)
        if ((m->tx_char_valid >> c) & 1) s->txq[c].push((uint8_t)(m->tx_char >> (8 * c)));
    m->pclk_en = 0; m->rtxc_en = 0;
    m->cs = 0;
    m->rx_char_valid = 0;
    m->eval();
}

/* one PCLK cycle: the RTxC enables are spread over as many model clocks
 * as the faster of the two needs */
static void pclk1(RetrochipsScc *s) {
    unsigned need[2];
    unsigned most = 1;
    for (int c = 0; c < 2; c++) {
        s->acc[c] += s->num[c];
        need[c] = s->acc[c] / s->den[c];
        s->acc[c] %= s->den[c];
        if (need[c] > most) most = need[c];
    }
    for (unsigned i = 0; i < most; i++) {
        unsigned r = 0;
        for (int c = 0; c < 2; c++) if (i < need[c]) r |= 1u << c;
        clk1(s, i == 0, r);
    }
    s->pclks++;
}

extern "C" {

RetrochipsScc *retrochips_scc_new(void) {
    RetrochipsScc *s = new RetrochipsScc();
    s->m = new Vz85c30;
    for (int c = 0; c < 2; c++) { s->num[c] = 1; s->den[c] = 1; s->acc[c] = 0; }
    s->m->intack_n = 1; s->m->iei = 1;
    s->m->rxd = 3; s->m->cts_n = 3; s->m->dcd_n = 3;
    s->m->sync_n_in = 3; s->m->trxc_in = 3;
    retrochips_scc_reset(s);
    return s;
}
void retrochips_scc_free(RetrochipsScc *s) { delete s->m; delete s; }
void retrochips_scc_reset(RetrochipsScc *s) {
    s->m->rst = 1;
    for (int i = 0; i < 4; i++) clk1(s, true, 3);
    s->m->rst = 0;
    clk1(s, false, 0);
}
void retrochips_scc_set_rtxc(RetrochipsScc *s, int ch, unsigned num, unsigned den) {
    ch &= 1;
    s->num[ch] = num; s->den[ch] = den ? den : 1; s->acc[ch] = 0;
}
void retrochips_scc_tick(RetrochipsScc *s, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) pclk1(s);
}
uint64_t retrochips_scc_pclks(const RetrochipsScc *s) { return s->pclks; }

/* dout is combinational from the state before the access; its side
 * effects land on the clock */
static uint8_t scc_access(RetrochipsScc *s, int rw, int ab, int dc, uint8_t d) {
    Vz85c30 *m = s->m;
    m->cs = 1; m->rw = rw; m->ab = ab & 1; m->dc = dc & 1; m->din = d;
    m->intack_n = 1;
    m->eval();
    uint8_t r = m->dout;
    clk1(s, false, 0);
    return r;
}
uint8_t retrochips_scc_read(RetrochipsScc *s, int ab, int dc) {
    return scc_access(s, 1, ab, dc, 0);
}
void retrochips_scc_write(RetrochipsScc *s, int ab, int dc, uint8_t val) {
    scc_access(s, 0, ab, dc, val);
}
int retrochips_scc_intack(RetrochipsScc *s, uint8_t *vec) {
    Vz85c30 *m = s->m;
    m->cs = 1; m->rw = 1; m->intack_n = 0;
    m->eval();
    uint8_t r = m->dout, oe = m->dout_oe;
    clk1(s, false, 0);
    m->intack_n = 1;
    m->eval();
    if (oe && vec) *vec = r;
    return oe;
}

void retrochips_scc_set_pins(RetrochipsScc *s, uint8_t rxd, uint8_t cts_n, uint8_t dcd_n,
                             uint8_t sync_n, uint8_t trxc, int iei) {
    Vz85c30 *m = s->m;
    m->rxd = rxd & 3; m->cts_n = cts_n & 3; m->dcd_n = dcd_n & 3;
    m->sync_n_in = sync_n & 3; m->trxc_in = trxc & 3; m->iei = iei ? 1 : 0;
    m->eval();
}
void retrochips_scc_get_pins(RetrochipsScc *s, RetrochipsSccPins *p) {
    Vz85c30 *m = s->m;
    m->eval();
    p->txd = m->txd; p->rts_n = m->rts_n; p->dtr_req_n = m->dtr_req_n;
    p->trxc_out = m->trxc_out; p->trxc_oe = m->trxc_oe;
    p->sync_n_out = m->sync_n_out; p->sync_n_oe = m->sync_n_oe;
    p->wreq_n_out = m->wreq_n_out; p->wreq_oe = m->wreq_oe;
    p->int_pull = m->int_pull; p->ieo = m->ieo;
}

int retrochips_scc_rx_offer(RetrochipsScc *s, int ch, uint8_t c) {
    Vz85c30 *m = s->m;
    ch &= 1;
    m->eval();
    if (!((m->rx_char_ready >> ch) & 1)) return 0;
    m->rx_char = (uint16_t)((m->rx_char & ~(0xffu << (8 * ch))) | ((unsigned)c << (8 * ch)));
    m->rx_char_valid = 1u << ch;
    clk1(s, false, 0);
    return 1;
}
int retrochips_scc_tx_take(RetrochipsScc *s, int ch, uint8_t *c) {
    return s->txq[ch & 1].pop(c);
}

}  /* extern "C" */
