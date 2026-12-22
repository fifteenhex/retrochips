/*
 * am7990_shim.cpp - retrochips_am7990.h over the verilated Am7990 core.
 *
 * Plumbing only; the chip is rtl/am7990/am7990.sv. One core clock is one
 * TCLK tick, except register accesses, which take a clock without one.
 * The memory port is answered on the clock it asks, from the host's
 * callbacks; the wire (the SIA's part) is below.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_am7990.h"
#include "Vam7990.h"
#include "verilated.h"

#include <deque>
#include <vector>

struct RetrochipsAm7990 {
    Vam7990 *m;
    RetrochipsAm7990Host h;
    uint64_t ticks;
    int irq_level;
    // wire
    bool echo, heartbeat;
    std::deque<std::vector<uint8_t>> rxq;   // whole frames, bits made when sent
    std::vector<uint8_t> bits;              // the frame on RX now, one bit per entry
    size_t bitpos;
    bool rx_on;
    int rx_tail;
    uint64_t quiet;                         // ticks since the line was last busy
    std::vector<uint8_t> txbits;
    bool tena_prev;
    int hb_wait, hb_on;
};

static const uint64_t GAP = 96;            // 9.6 us between frames on the line

static void fcs(std::vector<uint8_t> &f) {
    uint32_t c = 0xffffffffu;
    for (uint8_t b : f)
        for (int i = 0; i < 8; i++)
            c = ((c ^ (b >> i)) & 1) ? (c >> 1) ^ 0xedb88320u : c >> 1;
    c = ~c;
    for (int i = 0; i < 4; i++) f.push_back((uint8_t)(c >> (8 * i)));
}

// Answer the memory port for this clock, from the callbacks.
static void mem(RetrochipsAm7990 *c) {
    Vam7990 *m = c->m;
    m->mem_done = 0; m->mem_err = 0;
    if (!m->mem_req) return;
    uint32_t a = m->mem_addr & 0xffffff;
    int err = 0;
    if (m->mem_be == 3) {
        if (m->mem_wr) err = c->h.write16(c->h.opaque, a, m->mem_wdata);
        else { uint16_t v = 0; err = c->h.read16(c->h.opaque, a, &v); m->mem_rdata = v; }
    } else {
        bool hi = m->mem_be & 2;
        if (m->mem_wr)
            err = c->h.write8(c->h.opaque, a, hi ? m->mem_wdata >> 8 : m->mem_wdata & 0xff);
        else {
            uint8_t v = 0;
            err = c->h.read8(c->h.opaque, a, &v);
            m->mem_rdata = hi ? (uint16_t)(v << 8) : v;
        }
    }
    if (err) m->mem_err = 1; else m->mem_done = 1;
}

// The line for the coming tick.
static void wire_in(RetrochipsAm7990 *c) {
    Vam7990 *m = c->m;
    m->rclk_en = 0;
    m->clsn = c->hb_on > 0;
    if (m->tena) {
        // the SIA hears our own transmission
        m->rena = c->echo;
        if (c->echo) { m->rx = m->tx; m->rclk_en = 1; }
        return;
    }
    if (!c->rx_on && !c->rxq.empty() && c->quiet >= GAP) {
        std::vector<uint8_t> &f = c->rxq.front();
        c->bits.clear();
        for (int i = 0; i < 62; i++) c->bits.push_back((i & 1) ? 0 : 1);
        c->bits.push_back(1); c->bits.push_back(1);
        for (uint8_t b : f) for (int k = 0; k < 8; k++) c->bits.push_back((b >> k) & 1);
        c->rxq.pop_front();
        c->bitpos = 0; c->rx_on = true; c->rx_tail = 1;
    }
    if (c->rx_on) {
        m->rena = 1;
        if (c->bitpos < c->bits.size()) { m->rx = c->bits[c->bitpos++]; m->rclk_en = 1; }
        else if (c->rx_tail-- <= 0) { c->rx_on = false; m->rena = 0; }
    } else m->rena = 0;
}

static void wire_out(RetrochipsAm7990 *c) {
    Vam7990 *m = c->m;
    if (m->tena) c->txbits.push_back(m->tx);
    else if (c->tena_prev) {
        std::vector<uint8_t> out;
        for (size_t i = 64; i + 8 <= c->txbits.size(); i += 8) {
            uint8_t b = 0;
            for (int k = 0; k < 8; k++) b |= c->txbits[i + k] << k;
            out.push_back(b);
        }
        if (c->h.tx_frame) c->h.tx_frame(c->h.opaque, out.data(), out.size());
        c->txbits.clear();
        if (c->heartbeat) c->hb_wait = 6;
    }
    c->tena_prev = m->tena;
    if (c->hb_wait > 0) { if (--c->hb_wait == 0) c->hb_on = 10; }
    else if (c->hb_on > 0) c->hb_on--;
    if (m->tena || c->rx_on) c->quiet = 0; else c->quiet++;
}

static void irq_check(RetrochipsAm7990 *c) {
    int l = c->m->intr_pull;
    if (l != c->irq_level) {
        c->irq_level = l;
        if (c->h.irq) c->h.irq(c->h.opaque, l);
    }
}

static void clock(RetrochipsAm7990 *c, bool tick) {
    Vam7990 *m = c->m;
    m->tick = tick;
    if (tick) wire_in(c);
    else m->rclk_en = 0;
    m->clk = 0; m->eval();
    mem(c);
    m->clk = 1; m->eval();
    m->reg_stb = 0; m->reg_cs = 0; m->mem_done = 0; m->mem_err = 0;
    m->eval();
    if (tick) { c->ticks++; wire_out(c); }
    irq_check(c);
}

extern "C" {

RetrochipsAm7990 *retrochips_am7990_new(const RetrochipsAm7990Host *host, uint16_t seed) {
    RetrochipsAm7990 *c = new RetrochipsAm7990();
    c->m = new Vam7990;
    c->h = *host;
    c->echo = c->heartbeat = true;
    c->m->seed = seed;
    c->quiet = GAP;
    c->hb_wait = 0;
    retrochips_am7990_reset(c);
    return c;
}
void retrochips_am7990_free(RetrochipsAm7990 *c) {
    delete c->m;
    delete c;
}
void retrochips_am7990_reset(RetrochipsAm7990 *c) {
    c->m->rst = 1;
    for (int i = 0; i < 3; i++) clock(c, true);
    c->m->rst = 0;
    clock(c, true);
}
void retrochips_am7990_tick(RetrochipsAm7990 *c, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) clock(c, true);
}
uint64_t retrochips_am7990_ticks(const RetrochipsAm7990 *c) { return c->ticks; }

uint16_t retrochips_am7990_read(RetrochipsAm7990 *c, int adr) {
    Vam7990 *m = c->m;
    m->reg_cs = 1; m->reg_adr = adr & 1; m->reg_read = 1; m->eval();
    uint16_t v = m->reg_dout;
    m->reg_stb = 1;
    clock(c, false);
    return v;
}
void retrochips_am7990_write(RetrochipsAm7990 *c, int adr, uint16_t val) {
    Vam7990 *m = c->m;
    m->reg_cs = 1; m->reg_stb = 1; m->reg_adr = adr & 1; m->reg_read = 0; m->reg_din = val;
    clock(c, false);
}
int retrochips_am7990_irq(const RetrochipsAm7990 *c) { return c->irq_level; }

int retrochips_am7990_receive(RetrochipsAm7990 *c, const uint8_t *buf, size_t len,
                              int append_fcs) {
    if (c->rxq.size() >= 64) return -1;
    std::vector<uint8_t> f(buf, buf + len);
    if (append_fcs) fcs(f);
    c->rxq.push_back(f);
    return 0;
}
int retrochips_am7990_rx_pending(const RetrochipsAm7990 *c) {
    return (int)c->rxq.size() + (c->rx_on ? 1 : 0);
}
void retrochips_am7990_set_wire(RetrochipsAm7990 *c, int echo, int heartbeat) {
    c->echo = echo; c->heartbeat = heartbeat;
}

}  /* extern "C" */
