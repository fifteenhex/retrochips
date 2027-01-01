/*
 * i82072_shim.cpp - retrochips_i82072.h over the verilated 82072 core and
 * four drives of i82072_drive.h, the same drive model tb/tb_i82072.cpp
 * tests the chip with.
 *
 * Plumbing only: one model clock is one oscillator period (osc_en tied
 * high), the drives turn on it, and their tracks come from and go back to
 * the host's sector callbacks.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i82072.h"
#include "Vi82072.h"
#include "verilated.h"
#include "i82072_drive.h"

#include <vector>

using namespace i82072drv;

struct Slot {
    RetrochipsI82072 *c;
    int n;
    bool present;
    RetrochipsI82072Geometry g;
    RetrochipsI82072Host h;
    void *op;
    Drive d;
};

struct RetrochipsI82072 {
    Vi82072 *m;
    uint64_t clks;
    int tc;
    Slot s[4];
};

static int half_of(int rate) {
    switch (rate & 3) { case 0: return 24; case 1: return 40; case 2: return 48; default: return 12; }
}

/* the head has arrived on a track: build it from the host's sectors */
static void need(void *op, Drive &d, int cyl, int head) {
    Slot *s = (Slot *)op;
    std::vector<Sector> v;
    if (cyl < s->g.cylinders && head < s->g.heads && s->h.read_sector) {
        int len = 128 << (s->g.size_code & 7);
        for (int i = 0; i < s->g.sectors; i++) {
            Sector x;
            x.c = (uint8_t)cyl; x.h = (uint8_t)head;
            x.r = (uint8_t)(s->g.first_sector + i);
            x.n = (uint8_t)s->g.size_code;
            x.data.resize(len);
            if (s->h.read_sector(s->op, s->n, cyl, head, x.r, x.data.data(), len) == 0)
                v.push_back(x);
        }
    }
    if (s->g.fm) {
        /* System 3740 gaps (Figure 13), gap 3 shrunk to fit the track */
        Layout L = fm_layout();
        long bytes = (long)(d.rev / (2 * (uint32_t)d.half)) / 16;
        long per = 6 + 1 + 4 + 2 + 11 + 6 + 1 + (128L << (s->g.size_code & 7)) + 2;
        long room = bytes - (40 + 6 + 1 + 26) - (long)v.size() * per;
        if (!v.empty()) {
            long g3 = room / (long)v.size() - 1;
            L.gap3 = (int)(g3 < 27 ? (g3 < 1 ? 1 : g3) : 27);
        }
        d.build_fm(cyl, head, v, L);
        return;
    }
    /* System 34 gaps, gap 3 shrunk to fit the track (Figure 12) */
    Layout L;
    long bytes = (long)(d.rev / (uint32_t)d.half) / 16;
    long per = 12 + 4 + 4 + 2 + 22 + 12 + 4 + (128L << (s->g.size_code & 7)) + 2;
    long room = bytes - (80 + 12 + 4 + 50) - (long)v.size() * per;
    if (!v.empty()) {
        long g3 = room / (long)v.size() - 1;
        L.gap3 = (int)(g3 < 84 ? (g3 < 1 ? 1 : g3) : 84);
    }
    d.tracks[cyl * 2 + head] = cells_to_times(build_cells(v, L, (size_t)(d.rev / (uint32_t)d.half)), d.half);
}

/* the controller wrote: every sector that reads back goes to the host */
static void wrote(void *op, Drive &d, int cyl, int head) {
    Slot *s = (Slot *)op;
    if (!s->h.write_sector) return;
    std::vector<Found> found = s->g.fm ? decode_fm(d.tracks[cyl * 2 + head], d.half, d.rev)
                                       : decode(d.tracks[cyl * 2 + head], d.half, d.rev);
    for (const Found &f : found)
        if (f.id_ok && f.has_data && f.data_ok)
            s->h.write_sector(s->op, s->n, f.c, f.h, f.r, f.data.data(), (int)f.data.size());
}

static void step(RetrochipsI82072 *c) {
    Vi82072 *m = c->m;
    int sel = m->ds;
    for (int i = 0; i < 4; i++)
        if (c->s[i].present)
            c->s[i].d.tick(i == sel, m->hdsel, m->stp, m->dir, m->we, m->wrdata);
    Slot &s = c->s[sel];
    m->idx = s.present && s.d.idx;
    m->trk0 = s.present && s.d.trk0;
    m->wp = s.present && s.d.wp;
    m->rdy = s.present && s.d.ready;
    m->rddata = s.present && s.d.rddata;
    m->tc = c->tc;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->cs = 0; m->rd = 0; m->wr = 0;
    m->dma_rd = 0; m->dma_wr = 0;
    m->eval();
    c->clks++;
}

extern "C" {

RetrochipsI82072 *retrochips_i82072_new(void) {
    RetrochipsI82072 *c = new RetrochipsI82072();
    c->m = new Vi82072;
    c->m->osc_en = 1;
    for (int i = 0; i < 4; i++) { c->s[i].c = c; c->s[i].n = i; }
    retrochips_i82072_reset(c);
    return c;
}
void retrochips_i82072_free(RetrochipsI82072 *c) { c->m->final(); delete c->m; delete c; }
void retrochips_i82072_reset(RetrochipsI82072 *c) {
    c->m->rst = 1;
    for (int i = 0; i < 8; i++) step(c);
    c->m->rst = 0;
    for (int i = 0; i < 8; i++) step(c);
}
void retrochips_i82072_tick(RetrochipsI82072 *c, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) step(c);
}
uint64_t retrochips_i82072_clks(const RetrochipsI82072 *c) { return c->clks; }

uint8_t retrochips_i82072_read(RetrochipsI82072 *c, int a0) {
    Vi82072 *m = c->m;
    m->cs = 1; m->rd = 1; m->a0 = a0 & 1;
    m->eval();
    uint8_t v = m->dout;
    step(c);
    return v;
}
void retrochips_i82072_write(RetrochipsI82072 *c, int a0, uint8_t v) {
    Vi82072 *m = c->m;
    m->cs = 1; m->wr = 1; m->a0 = a0 & 1; m->din = v;
    step(c);
}
int retrochips_i82072_irq(RetrochipsI82072 *c) { return c->m->intr; }
int retrochips_i82072_drq(RetrochipsI82072 *c) { return c->m->drq; }
void retrochips_i82072_set_tc(RetrochipsI82072 *c, int level) { c->tc = level != 0; }

int retrochips_i82072_dma(RetrochipsI82072 *c, int to_mem, uint8_t *buf, int n, int tc,
                          uint32_t max_clks) {
    Vi82072 *m = c->m;
    int moved = 0;
    uint32_t waited = 0;
    int keep = c->tc;
    while (moved < n) {
        if (!m->drq) {
            if (waited++ >= max_clks) break;
            step(c);
            continue;
        }
        bool last = tc && moved == n - 1;
        m->dack = 1;
        if (last) c->tc = 1;
        m->dma_din = to_mem ? 0 : buf[moved];
        step(c);
        if (to_mem) { buf[moved] = m->dma_dout; m->dma_rd = 1; }
        else m->dma_wr = 1;
        step(c);
        m->dack = 0;
        step(c);
        moved++;
        if (last) {
            /* TC held two internal clocks at the slowest rate (t28) */
            for (int i = 0; i < 24; i++) step(c);
            c->tc = keep;
        }
    }
    return moved;
}

void retrochips_i82072_insert(RetrochipsI82072 *c, int drive, const RetrochipsI82072Geometry *g,
                              const RetrochipsI82072Host *h, void *opaque) {
    Slot &s = c->s[drive & 3];
    s.present = true;
    s.g = *g;
    if (s.g.rpm <= 0) s.g.rpm = 300;
    s.h = *h;
    s.op = opaque;
    int cyl = s.d.cyl;
    s.d = Drive();
    s.d.cyl = cyl;
    s.d.half = half_of(g->rate);
    s.d.rev = (uint32_t)(24000000ULL * 60 / (uint64_t)s.g.rpm);
    s.d.idx_len = 2400;
    s.d.ncyl = g->cylinders + 3;
    s.d.need = need;
    s.d.wrote = wrote;
    s.d.op = &s;
}
void retrochips_i82072_eject(RetrochipsI82072 *c, int drive) {
    Slot &s = c->s[drive & 3];
    s.present = false;
    s.d.tracks.clear();
}
void retrochips_i82072_write_protect(RetrochipsI82072 *c, int drive, int wp) {
    c->s[drive & 3].d.wp = wp != 0;
}
int retrochips_i82072_cylinder(const RetrochipsI82072 *c, int drive) { return c->s[drive & 3].d.cyl; }

uint32_t retrochips_i82072_pins(const RetrochipsI82072 *c) {
    const Vi82072 *m = c->m;
    return (uint32_t)(m->ds & 3) | (uint32_t)m->hdsel << 2 | (uint32_t)m->motor << 3 |
           (uint32_t)m->hdl << 4 | (uint32_t)m->stp << 5 | (uint32_t)m->dir << 6 |
           (uint32_t)m->we << 7 | (uint32_t)m->mfm << 8 | (uint32_t)m->vco_ld << 9;
}

}  /* extern "C" */
