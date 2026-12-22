/*
 * i82596_shim.cpp - retrochips_i82596.h over the verilated 82596 core.
 *
 * Plumbing: one model clock is one CLK; TxC and RxC are made here; the
 * memory port is answered on the clock it asks (the host's call inside);
 * the wire is an Ethernet transceiver with a frame decoder on TxD and a
 * frame generator on RxD.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i82596.h"
#include "Vi82596.h"
#include "verilated.h"

#include <deque>
#include <vector>

struct RetrochipsI82596 {
    Vi82596 *m;
    bool le;
    uint64_t clks;
    int bit_clks;
    int ph;                       // phase in the bit time
    RetrochipsI82596Host h;
    bool has_host;
    void *op;
    // transmit capture
    bool in_tx;
    uint8_t sched;                // TxD samples due, bit i = i clocks ahead
    std::vector<int> txbits;
    // receive
    std::deque<std::vector<int>> rxq;
    size_t rxpos;
    bool rx_on;
    int rx_gap;
    bool coll;
};

static uint32_t crc32_le(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffff;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320 : c >> 1;
    }
    return c;
}

static void deliver(RetrochipsI82596 *c) {
    std::vector<int> &b = c->txbits;
    size_t i = 0, z = 0;
    while (z < b.size() && b[z] == 1) z++;
    for (i = z; i < b.size(); i++)
        if (i >= 2 && b[i] && b[i - 1] && !b[i - 2]) { i++; break; }
    if (i >= b.size()) return;
    size_t nb = (b.size() - i) / 8;
    if ((b.size() - i) % 8 != 0) return;              // not whole bytes: a jammed attempt
    std::vector<uint8_t> f(nb);
    for (size_t k = 0; k < nb; k++) {
        uint8_t x = 0;
        for (int j = 0; j < 8; j++) x |= b[i + 8 * k + j] << j;
        f[k] = x;
    }
    int ok = 0;
    size_t len = nb;
    if (nb >= 4 && crc32_le(f.data(), nb) == 0xDEBB20E3) { ok = 1; len = nb - 4; }
    if (c->has_host && c->h.tx_frame) c->h.tx_frame(c->op, f.data(), (int)len, ok);
}

static void mem(RetrochipsI82596 *c) {
    Vi82596 *m = c->m;
    m->mem_ack = 0;
    m->mem_err = 0;
    if (!m->mem_req) return;
    uint32_t a = m->mem_addr;
    int first = -1, n = 0;
    for (int k = 0; k < 4; k++) {
        int lane = c->le ? k : 3 - k;
        if (m->mem_be >> lane & 1) { if (first < 0) first = k; n++; }
    }
    uint8_t buf[4] = {0xff, 0xff, 0xff, 0xff};
    int err = 1;
    if (first >= 0 && c->has_host) {
        if (m->mem_we) {
            for (int k = 0; k < n; k++) {
                int lane = c->le ? first + k : 3 - first - k;
                buf[k] = m->mem_wdata >> (8 * lane);
            }
            err = c->h.write ? c->h.write(c->op, a + first, buf, n) : 1;
        } else {
            err = c->h.read ? c->h.read(c->op, a + first, buf, n) : 1;
            uint32_t d = 0;
            for (int k = 0; k < n; k++) {
                int lane = c->le ? first + k : 3 - first - k;
                d |= (uint32_t)buf[k] << (8 * lane);
            }
            m->mem_rdata = d;
        }
    }
    if (err) m->mem_err = 1;
    else m->mem_ack = 1;
}

static void clock1(RetrochipsI82596 *c) {
    Vi82596 *m = c->m;
    int half = c->bit_clks / 2;
    bool rise = c->ph == 0, fall = c->ph == half;
    m->clk_en = 1;
    m->txc = c->ph < half;
    m->rxc = c->ph < half;
    // TxD changes three clocks after a TxC fall reaches the pin: sample
    // it four clocks after each fall
    if (fall) c->sched |= 1 << 4;
    if ((c->sched & 1) && !m->rts_n) c->txbits.push_back(m->txd);
    c->sched >>= 1;
    bool rts = !m->rts_n;
    if (rts && !c->in_tx) { c->in_tx = true; c->txbits.clear(); }
    if (!rts && c->in_tx) { c->in_tx = false; deliver(c); }
    if (rise) {
        if (!c->rx_on && !c->rxq.empty()) {
            if (c->rx_gap > 0) c->rx_gap--;
            else { c->rx_on = true; c->rxpos = 0; }
        } else if (!c->rx_on && c->rx_gap > 0) {
            c->rx_gap--;
        }
        if (c->rx_on) {
            if (c->rxpos < c->rxq.front().size()) m->rxd = c->rxq.front()[c->rxpos++];
            else { c->rx_on = false; m->rxd = 1; c->rxq.pop_front(); c->rx_gap = 96; }
        }
    }
    m->crs_n = !(rts || c->rx_on);
    m->cdt_n = !c->coll;
    m->cts_n = 0;
    mem(c);
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->port_wr = 0;
    c->ph = (c->ph + 1) % c->bit_clks;
    c->clks++;
}

extern "C" {

RetrochipsI82596 *retrochips_i82596_new(int big_endian) {
    RetrochipsI82596 *c = new RetrochipsI82596();
    c->m = new Vi82596;
    c->le = !big_endian;
    c->bit_clks = 4;
    retrochips_i82596_reset(c);
    return c;
}
void retrochips_i82596_free(RetrochipsI82596 *c) { c->m->final(); delete c->m; delete c; }
void retrochips_i82596_reset(RetrochipsI82596 *c) {
    Vi82596 *m = c->m;
    m->le = c->le;
    m->ca = 0; m->port_wr = 0; m->rxd = 1;
    m->rst = 1;
    for (int i = 0; i < 8; i++) clock1(c);
    m->rst = 0;
    for (int i = 0; i < 4; i++) clock1(c);
}
void retrochips_i82596_set_host(RetrochipsI82596 *c, const RetrochipsI82596Host *h, void *op) {
    c->has_host = h != nullptr;
    if (h) c->h = *h;
    c->op = op;
}
void retrochips_i82596_set_bit_clks(RetrochipsI82596 *c, int n) { c->bit_clks = n < 2 ? 2 : n; c->ph = 0; }
void retrochips_i82596_tick(RetrochipsI82596 *c, uint64_t n) { for (uint64_t i = 0; i < n; i++) clock1(c); }
uint64_t retrochips_i82596_clks(const RetrochipsI82596 *c) { return c->clks; }

void retrochips_i82596_port(RetrochipsI82596 *c, uint32_t v) {
    /* the even word of the bus first, then the odd (data sheet p. 27);
       a 32-bit processor writes the same dword twice */
    uint32_t d = c->le ? v : (v << 16 | v >> 16);
    for (int i = 0; i < 2; i++) {
        c->m->port_wr = 1; c->m->port_d = d;
        clock1(c);
        for (int k = 0; k < 2; k++) clock1(c);
    }
}
void retrochips_i82596_ca(RetrochipsI82596 *c) {
    c->m->ca = 1;
    for (int k = 0; k < 2; k++) clock1(c);
    c->m->ca = 0;
    for (int k = 0; k < 2; k++) clock1(c);
}
int retrochips_i82596_irq(RetrochipsI82596 *c) { return c->m->irq; }
int retrochips_i82596_int_pin(RetrochipsI82596 *c) { return c->m->int_pin; }

int retrochips_i82596_receive(RetrochipsI82596 *c, const uint8_t *f, int len) {
    std::vector<uint8_t> w;
    w.reserve(len + 12);
    for (int i = 0; i < 7; i++) w.push_back(0x55);
    w.push_back(0xD5);
    w.insert(w.end(), f, f + len);
    uint32_t fcs = ~crc32_le(f, len);
    for (int i = 0; i < 4; i++) w.push_back(fcs >> (8 * i));
    std::vector<int> b;
    for (uint8_t x : w) for (int i = 0; i < 8; i++) b.push_back(x >> i & 1);
    c->rxq.push_back(b);
    return (int)c->rxq.size();
}
int retrochips_i82596_rx_pending(RetrochipsI82596 *c) { return (int)c->rxq.size(); }
int retrochips_i82596_tx_active(RetrochipsI82596 *c) { return !c->m->rts_n; }
void retrochips_i82596_set_collision(RetrochipsI82596 *c, int on) { c->coll = on != 0; }
int retrochips_i82596_cus(RetrochipsI82596 *c) { return c->m->cus; }
int retrochips_i82596_rus(RetrochipsI82596 *c) { return c->m->rus; }

}  /* extern "C" */
