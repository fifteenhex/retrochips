// tb_ym2149_ay.cpp - the core built as the AY-3-8910 (AY = 1), checked
// against the General Instrument data sheet where it differs from the
// YM2149.
//
//     make check-ym2149_ay
//
// Source: AY-3-8910/8912/8913 data sheet, 1982 GI Microelectronics Data
// Catalog, pp. 5-18..5-25 ("GI p. 5-n"). Expectations are written out
// where used, none copied from a run. The differences from the YM2149:
//   * the envelope pattern is 16 steps, "counts down the envelope
//     frequency by 16, producing a 16-state per cycle envelope pattern"
//     (GI p. 5-21), and fE = fCLOCK / 256 EP, so a step is 16 EP clocks;
//   * the levels are four bits ("4 bits of logarithmic digital to analog
//     conversion", GI p. 5-18), exported as bits 4..1 of the 5-bit port;
//   * there is no /SEL: pin 26 is TEST 2 and the tone generator counts
//     "the input clock by 16" (GI p. 5-21).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vym2149.h"
#include "verilated.h"
#include <cstdio>
#include <vector>

static Vym2149 *top;
static int fails, checks;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}
static void clk(bool en) {
    top->clk_en = en;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->clk_en = 0; top->lat = 0; top->wr = 0;
    top->eval();
}
static void tick(long n) { for (long i = 0; i < n; i++) clk(true); }
static void wr(int r, int v) {
    top->lat = 1; top->din = r; top->a8 = 1; top->a9_n = 0; clk(false);
    top->wr = 1; top->din = v; clk(false);
}
static int rd(int r) {
    top->lat = 1; top->din = r; clk(false);
    top->rd = 1; top->eval(); int v = top->dout; top->rd = 0; top->eval();
    return v;
}
static void reset() { top->rst = 1; clk(false); clk(false); top->rst = 0; clk(false); }
static long until_change(long max) {
    int v = top->lvl_a;
    for (long i = 1; i <= max; i++) { clk(true); if (top->lvl_a != v) return i; }
    return -1;
}

// GI Fig. 1 and 2 (p. 5-22), the 16-level pattern for each R15 shape
static int fig1(int shape, int s) {
    int cont = shape >> 3 & 1, att = shape >> 2 & 1, alt = shape >> 1 & 1, hold = shape & 1;
    int cyc = s / 16, pos = s % 16;
    if (cyc == 0) return att ? pos : 15 - pos;
    if (!cont) return 0;
    if (hold) { int last = att ? 15 : 0; return alt ? 15 - last : last; }
    int up = alt ? (att ^ (cyc & 1)) : att;
    return up ? pos : 15 - pos;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vym2149;
    top->sel_n = 1; top->ioa_in = 0xff; top->iob_in = 0xff;
    reset();

    printf("levels (GI p. 5-18: 16 levels; port bits 4..1)\n");
    wr(7, 0x3f);
    for (int l = 0; l < 16; l++) {
        wr(8, l);
        char b[60]; snprintf(b, sizeof b, "fixed L = %d is %d on the 5-bit port", l, 2 * l);
        ckv(b, top->lvl_a, 2 * l);
    }

    printf("no /SEL divider (GI p. 5-21: tone = CLOCK / 16 TP)\n");
    wr(8, 15); wr(7, 0x3e); wr(0, 5);
    top->sel_n = 0;
    until_change(200);
    ckv("/SEL low changes nothing: half period 40", until_change(200), 40);
    ckv("and again", until_change(200), 40);
    top->sel_n = 1;

    printf("envelope (GI p. 5-21, Fig. 1, 2: 16 steps of 16 EP clocks)\n");
    for (int sh = 0; sh < 16; sh++) {
        reset();
        wr(11, 1); wr(12, 0); wr(7, 0x3f); wr(8, 0x10); wr(13, sh);
        int bad = 0;
        for (int s = 0; s < 52; s++) {
            if (top->lvl_a != 2 * fig1(sh, s)) bad++;
            tick(16);
        }
        char b[80];
        snprintf(b, sizeof b, "shape %X: 52 steps of 16 clocks as Fig. 1", sh);
        ck(b, bad == 0);
    }
    {
        // a pattern of the sawtooth 1000 is 256 EP clocks: EP = 3 -> 768
        reset();
        wr(11, 3); wr(7, 0x3f); wr(8, 0x10); wr(13, 0x08);
        long a = 0;
        while (top->lvl_a == 30 && a < 100) { clk(true); a++; }
        long n = 0;
        while (top->lvl_a != 30 && n < 2000) { clk(true); n++; }
        long m = 0;
        do { clk(true); m++; } while (top->lvl_a == 30 && m < 100);
        while (top->lvl_a != 30 && m < 2000) { clk(true); m++; }
        ckv("shape 1000, EP = 3: 1/fE = 768 clocks", m, 768);
        ckv("registers as the YM: R13 reads back its four bits", rd(13), 0x08);
    }

    top->final();
    delete top;
    printf("tb_ym2149_ay: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
