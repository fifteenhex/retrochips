/*
 * ym2149_shim.cpp - retrochips_ym2149.h over the verilated YM2149 core,
 * built as the YM2149 (Vym2149) and as the AY-3-8910 (Vym2149_ay).
 * Plumbing only; the chip is rtl/ym2149/ym2149.sv.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ym2149.h"
#include "Vym2149.h"
#include "Vym2149_ay.h"
#include "verilated.h"

/*
 * The D/A converter. Data sheet Fig. 1 (p. 8) draws the 32 levels on a
 * normalised scale whose legible labels (1, .841, .707, .5, .42, .354,
 * .297, .25, .21, .177, .149, .125) are 2^((e - 31) / 4): 1.5 dB a level.
 * Digitising the drawn staircase (tools/ym2149_dac.py) agrees within
 * 0.006 down to level 14; below it the drawing falls faster and meets the
 * axis by level 4. This table continues 1.5 dB a level down to 1 and puts
 * level 0 at 0 V: the levels below 14 are UNVERIFIED.
 */
extern "C" const float retrochips_ym2149_dac[32] = {
    /* 2^((e - 31) / 4), e = 1..31; e = 0 is 0 V */
    0.0f, 0.005524f, 0.006570f, 0.007812f,   /*  0.. 3 */
    0.009291f, 0.011049f, 0.013139f, 0.015625f,   /*  4.. 7 */
    0.018581f, 0.022097f, 0.026278f, 0.031250f,   /*  8..11 */
    0.037163f, 0.044194f, 0.052556f, 0.062500f,   /* 12..15 */
    0.074325f, 0.088388f, 0.105112f, 0.125000f,   /* 16..19 */
    0.148651f, 0.176777f, 0.210224f, 0.250000f,   /* 20..23 */
    0.297302f, 0.353553f, 0.420448f, 0.500000f,   /* 24..27 */
    0.594604f, 0.707107f, 0.840896f, 1.000000f,   /* 28..31 */
};

struct RetrochipsYm2149 {
    int ay;
    Vym2149 *y;
    Vym2149_ay *a;
    uint64_t ticks;
    double frac;
};

// both models have the same ports; this applies f to whichever is in use
#define M(r, f) do { if ((r)->ay) { auto *m = (r)->a; f; } else { auto *m = (r)->y; f; } } while (0)

static void clock(RetrochipsYm2149 *r, bool en) {
    M(r, m->clk_en = en; m->clk = 0; m->eval(); m->clk = 1; m->eval();
          m->clk_en = 0; m->lat = 0; m->wr = 0; m->eval());
}

extern "C" {

RetrochipsYm2149 *retrochips_ym2149_new(int part) {
    RetrochipsYm2149 *r = new RetrochipsYm2149();
    r->ay = part == RETROCHIPS_AY8910;
    if (r->ay) r->a = new Vym2149_ay; else r->y = new Vym2149;
    M(r, m->sel_n = 1; m->ioa_in = 0xff; m->iob_in = 0xff; m->a8 = 1; m->a9_n = 0);
    retrochips_ym2149_reset(r);
    return r;
}
void retrochips_ym2149_free(RetrochipsYm2149 *r) {
    delete r->y;
    delete r->a;
    delete r;
}
void retrochips_ym2149_reset(RetrochipsYm2149 *r) {
    M(r, m->rst = 1);
    clock(r, false); clock(r, false);
    M(r, m->rst = 0);
    clock(r, false);
}
void retrochips_ym2149_set_sel(RetrochipsYm2149 *r, int sel_n) {
    M(r, m->sel_n = !!sel_n; m->eval());
}

void retrochips_ym2149_tick(RetrochipsYm2149 *r, uint64_t n) {
    M(r, m->clk_en = 1;
          for (uint64_t i = 0; i < n; i++) { m->clk = 0; m->eval(); m->clk = 1; m->eval(); }
          m->clk_en = 0; m->eval());
    r->ticks += n;
}
uint64_t retrochips_ym2149_ticks(const RetrochipsYm2149 *r) { return r->ticks; }

void retrochips_ym2149_tick_levels(RetrochipsYm2149 *r, uint64_t n, uint8_t *lv) {
    M(r, m->clk_en = 1;
          for (uint64_t i = 0; i < n; i++) {
              m->clk = 0; m->eval(); m->clk = 1; m->eval();
              lv[3 * i] = m->lvl_a; lv[3 * i + 1] = m->lvl_b; lv[3 * i + 2] = m->lvl_c;
          }
          m->clk_en = 0; m->eval());
    r->ticks += n;
}
void retrochips_ym2149_levels(RetrochipsYm2149 *r, uint8_t lv[3]) {
    M(r, m->eval(); lv[0] = m->lvl_a; lv[1] = m->lvl_b; lv[2] = m->lvl_c);
}

// an AY level is 4 bits in bits 4..1: read it on the curve of the YM's
// fixed levels (2L + 1), 0 at 0 V (UNVERIFIED for the AY: GI Fig. 3 has
// no values)
static float volts(int ay, int l) {
    if (ay) l = l ? (l | 1) : 0;
    return retrochips_ym2149_dac[l & 31];
}

uint64_t retrochips_ym2149_render(RetrochipsYm2149 *r, double clock_hz, unsigned rate,
                                  float *out, unsigned frames) {
    const double per = clock_hz / rate;
    uint64_t run = 0;
    for (unsigned f = 0; f < frames; f++) {
        r->frac += per;
        uint64_t n = (uint64_t)r->frac;
        r->frac -= (double)n;
        float acc[3] = {0, 0, 0};
        M(r, m->clk_en = 1;
              for (uint64_t i = 0; i < n; i++) {
                  m->clk = 0; m->eval(); m->clk = 1; m->eval();
                  acc[0] += volts(r->ay, m->lvl_a);
                  acc[1] += volts(r->ay, m->lvl_b);
                  acc[2] += volts(r->ay, m->lvl_c);
              }
              m->clk_en = 0; m->eval();
              if (!n) { acc[0] = volts(r->ay, m->lvl_a); acc[1] = volts(r->ay, m->lvl_b);
                        acc[2] = volts(r->ay, m->lvl_c); });
        float d = n ? (float)n : 1.0f;
        for (int c = 0; c < 3; c++) out[3 * f + c] = acc[c] / d;
        run += n;
    }
    r->ticks += run;
    return run;
}

void retrochips_ym2149_address(RetrochipsYm2149 *r, uint8_t da) {
    M(r, m->lat = 1; m->din = da);
    clock(r, false);
}
void retrochips_ym2149_write_data(RetrochipsYm2149 *r, uint8_t val) {
    M(r, m->wr = 1; m->din = val);
    clock(r, false);
}
uint8_t retrochips_ym2149_read_data(RetrochipsYm2149 *r) {
    uint8_t v = 0xff;
    M(r, m->rd = 1; m->eval(); if (m->dout_oe) v = m->dout; m->rd = 0; m->eval());
    return v;
}
int retrochips_ym2149_selected(RetrochipsYm2149 *r) {
    int s = 0;
    M(r, m->rd = 1; m->eval(); s = m->dout_oe; m->rd = 0; m->eval());
    return s;
}
void retrochips_ym2149_write(RetrochipsYm2149 *r, int reg, uint8_t val) {
    retrochips_ym2149_address(r, reg & 15);
    retrochips_ym2149_write_data(r, val);
}
uint8_t retrochips_ym2149_read(RetrochipsYm2149 *r, int reg) {
    retrochips_ym2149_address(r, reg & 15);
    return retrochips_ym2149_read_data(r);
}

void retrochips_ym2149_set_ports(RetrochipsYm2149 *r, uint8_t a_in, uint8_t b_in) {
    M(r, m->ioa_in = a_in; m->iob_in = b_in; m->eval());
}
void retrochips_ym2149_ports(RetrochipsYm2149 *r, uint8_t *a_out, uint8_t *a_oe,
                             uint8_t *b_out, uint8_t *b_oe) {
    M(r, m->eval(); *a_out = m->ioa_out; *a_oe = m->ioa_oe; *b_out = m->iob_out; *b_oe = m->iob_oe);
}

}  /* extern "C" */
