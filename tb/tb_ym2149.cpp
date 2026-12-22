// tb_ym2149.cpp - the YM2149 core, checked against the data sheets.
//
//     make check-ym2149
//
// Every expectation is derived from the Yamaha YM2149 data sheet (catalog
// LSI-2121492, 1992.9; "YM p. n") or the General Instrument AY-3-8910 data
// sheet (1982 GI Microelectronics Data Catalog; "GI p. 5-n") and written
// out where it is used. None was obtained by running the core and copying
// what it did. Where neither document settles something and a check tests
// the model's choice, the comment says UNVERIFIED (doc/ym2149.md lists them).
//
// Time: one CLOCK pin period is one core clock with `clk_en` set. A bus
// access is a core clock with `clk_en` clear, so accesses cost no time.
// /SEL is high (master clock = CLOCK) unless a check says otherwise.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vym2149.h"
#include "verilated.h"
#include <cstdint>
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

// address mode with A9 A8 DA7..DA4 = 01 0000 (YM p. 4-5) unless given
static void latch(int ad, int a8 = 1, int a9_n = 0) {
    top->lat = 1; top->din = ad; top->a8 = a8; top->a9_n = a9_n;
    clk(false);
}
static void wdata(int v) { top->wr = 1; top->din = v; clk(false); }
static void wr(int r, int v) { latch(r); wdata(v); }
static int rdata(bool *oe = nullptr) {
    top->rd = 1; top->eval();
    int v = top->dout;
    if (oe) *oe = top->dout_oe;
    top->rd = 0; top->eval();
    return v;
}
static int rd(int r) { latch(r); return rdata(); }

static void reset() {
    top->rst = 1; clk(false); clk(false);
    top->rst = 0; clk(false);
}

// register numbers (YM Table 3, p. 5)
enum { AFINE = 0, ACOARSE = 1, BFINE = 2, BCOARSE = 3, CFINE = 4, CCOARSE = 5,
       NOISE = 6, MIXER = 7, AMPA = 8, AMPB = 9, AMPC = 10, EFINE = 11,
       ECOARSE = 12, ESHAPE = 13, PORTA = 14, PORTB = 15 };
// R7 (YM p. 6): "0" enables; B2..0 tone C B A, B5..3 noise C B A,
// B6 port A, B7 port B, 1 = output
enum { TONE_OFF_ALL = 0x07, NOISE_OFF_ALL = 0x38 };

static int lvl(int ch) {
    top->eval();
    return ch == 0 ? top->lvl_a : ch == 1 ? top->lvl_b : top->lvl_c;
}

// Clock ticks from now until the channel's level next changes (at most max).
static long until_change(int ch, long max) {
    int v = lvl(ch);
    for (long i = 1; i <= max; i++) {
        clk(true);
        if (lvl(ch) != v) return i;
    }
    return -1;
}
// The half period of a channel's square wave in CLOCK ticks: align to an
// edge, then time the next two.
static void ck_half(const char *w, int ch, long want) {
    long lim = want * 3 + 64;
    until_change(ch, lim);
    long h1 = until_change(ch, lim);
    long h2 = until_change(ch, lim);
    char b[200];
    snprintf(b, sizeof b, "%s: half periods %ld, %ld (want %ld)", w, h1, h2, want);
    ck(b, h1 == want && h2 == want);
}

// The envelope's 32 (or 16) levels, sampled once per step, step = `per`
// CLOCK ticks, starting just after a write of `shape` to RD.
static std::vector<int> env_run(int shape, int ep, long per, int steps) {
    wr(EFINE, ep & 0xff); wr(ECOARSE, ep >> 8);
    wr(MIXER, TONE_OFF_ALL | NOISE_OFF_ALL);   // constant: the level itself
    wr(AMPA, 0x10);                            // M = 1
    wr(ESHAPE, shape);
    std::vector<int> v;
    for (int s = 0; s < steps; s++) {
        v.push_back(lvl(0));
        tick(per);
    }
    return v;
}

// Table 4 (YM p. 8) as the rows are drawn, for a pattern of n levels
// (n = 32 on the YM, 16 on the AY, GI Fig. 1 and 2). `steps` samples.
static std::vector<int> table4(int shape, int n, int steps) {
    std::vector<int> v;
    int cont = shape >> 3 & 1, att = shape >> 2 & 1, alt = shape >> 1 & 1, hold = shape & 1;
    int top_ = n - 1;
    for (int s = 0; s < steps; s++) {
        int cyc = s / n, pos = s % n;
        int up;     // direction of this cycle
        int e;
        if (!cont) {
            // 00xx: one decay then 0; 01xx: one attack then 0
            if (cyc == 0) e = att ? pos : top_ - pos;
            else e = 0;
        } else if (hold) {
            if (cyc == 0) e = att ? pos : top_ - pos;
            else {
                // 1001: 0; 1011: max; 1101: max; 1111: 0
                int last = att ? top_ : 0;
                e = alt ? top_ - last : last;
            }
        } else {
            up = alt ? (att ^ (cyc & 1)) : att;
            e = up ? pos : top_ - pos;
        }
        v.push_back(e);
    }
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vym2149;
    top->sel_n = 1; top->a8 = 1; top->a9_n = 0;
    top->ioa_in = 0xff; top->iob_in = 0xff;   // the pull-ups (YM p. 4, 9)
    reset();

    printf("registers (YM Table 3, p. 5; GI p. 5-19: all 16 readable)\n");
    // widths: TP 12 bits (8 + 4), NP 5, R7 8, amplitude M + 4, EP 16,
    // shape 4, ports 8. Unused bits read 0: UNVERIFIED.
    static const int mask[16] = {0xff, 0x0f, 0xff, 0x0f, 0xff, 0x0f, 0x1f, 0xff,
                                 0x1f, 0x1f, 0x1f, 0xff, 0xff, 0x0f, 0xff, 0xff};
    wr(MIXER, 0xc0);   // ports as outputs so R14/R15 read the register
    for (int r = 0; r < 16; r++) {
        if (r == MIXER) continue;
        for (int v : {0xff, 0x5a, 0xa5}) {
            wr(r, v);
            char b[80]; snprintf(b, sizeof b, "R%X write %02x reads %02x", r, v, v & mask[r]);
            ckv(b, rd(r), v & mask[r]);
        }
    }
    wr(MIXER, 0xc5);
    ckv("R7 holds all eight bits", rd(MIXER), 0xc5);

    // "A register address which has been fetched is retained until the
    // next address is fetched, and is not affected by the read, write,
    // or inactive mode" (YM p. 5)
    latch(AFINE); wdata(0x11); wdata(0x22);
    ckv("two writes after one address go to the same register", rdata(), 0x22);
    ckv("and a second read needs no new address", rdata(), 0x22);
    clk(false); clk(false);
    ckv("an inactive bus keeps the address", rdata(), 0x22);

    printf("chip select (YM p. 4-5: A9 A8 DA7..DA4 = 01 0000; GI p. 5-19)\n");
    bool oe;
    latch(BFINE); wdata(0x33);
    rdata(&oe); ck("selected: read mode drives the bus", oe);
    latch(0x10 | AFINE);
    rdata(&oe); ck("DA7..DA4 = 0001: bus stays high impedance", !oe);
    latch(AFINE, 0, 0);
    rdata(&oe); ck("A8 low: not selected", !oe);
    latch(AFINE, 1, 1);
    rdata(&oe); ck("/A9 high: not selected", !oe);
    latch(0x80 | AFINE);
    rdata(&oe); ck("DA7 set: not selected", !oe);
    wdata(0x77);   // UNVERIFIED: a deselected chip ignores the write
    latch(BFINE);
    ckv("a matching address selects again (R2 kept its value)", rdata(&oe), 0x33);
    ck("and drives the bus", oe);
    ckv("R0 ignored the write made while deselected", rd(AFINE), 0x22);
    top->rd = 0; top->eval();
    ck("no read mode: bus not driven", !top->dout_oe);

    printf("reset (YM p. 3: all registers to 0; GI p. 5-19)\n");
    for (int r = 0; r < 16; r++) wr(r, 0xff);
    reset();
    top->ioa_in = 0x5a; top->iob_in = 0xa5;
    int nz = 0;
    for (int r = 0; r < 14; r++) nz |= rd(r);
    ckv("R0..RD read 0 after reset", nz, 0);
    // R7 = 0 means both ports are inputs, so RE/RF read the pins
    ckv("RE reads port A's pins after reset (input)", rd(PORTA), 0x5a);
    ckv("RF reads port B's pins after reset (input)", rd(PORTB), 0xa5);
    ckv("port A not driven after reset", top->ioa_oe, 0);
    ckv("port B not driven after reset", top->iob_oe, 0);

    printf("I/O ports (YM p. 6: R7 B6 = A, B7 = B, 0 = input; p. 8 RE, RF)\n");
    wr(PORTA, 0x3c); wr(PORTB, 0xc3);
    ckv("RE written while input: pins still read", rd(PORTA), 0x5a);
    ckv("port A still not driven", top->ioa_oe, 0);
    wr(MIXER, 0x40);
    ckv("B6 = 1: port A driven on all eight pins", top->ioa_oe, 0xff);
    ckv("with RE's value (written while it was an input: UNVERIFIED)", top->ioa_out, 0x3c);
    ckv("port B still an input", top->iob_oe, 0);
    ckv("RE reads back the register as an output (UNVERIFIED)", rd(PORTA), 0x3c);
    wr(MIXER, 0x80);
    ckv("B7 = 1: port B driven", top->iob_oe, 0xff);
    ckv("with RF's value", top->iob_out, 0xc3);
    ckv("B6 = 0 again: port A released", top->ioa_oe, 0);
    top->iob_in = 0x00;
    ckv("RF as an output ignores the pins (UNVERIFIED)", rd(PORTB), 0xc3);
    wr(PORTB, 0x81);
    ckv("a write to RF reaches the pins at once", top->iob_out, 0x81);

    printf("tone (YM p. 5: fT = fMaster / 16 TP, a square wave)\n");
    reset();
    wr(AMPA, 15); wr(AMPB, 15); wr(AMPC, 15);
    wr(MIXER, NOISE_OFF_ALL | 0x06);   // tone A only
    wr(AFINE, 1);
    ck_half("TP = 1: half period 8 clocks", 0, 8);
    wr(AFINE, 5);
    ck_half("TP = 5: 40", 0, 40);
    wr(AFINE, 0x23); wr(ACOARSE, 0x01);
    ck_half("TP = 0x123: 8 x 291", 0, 8 * 0x123);
    wr(AFINE, 0x00); wr(ACOARSE, 0x01);
    ck_half("TP = 0x100: the coarse register is bits 11..8", 0, 8 * 0x100);
    wr(AFINE, 0xff); wr(ACOARSE, 0x0f);
    ck_half("TP = 0xFFF: 8 x 4095", 0, 8 * 0xfff);
    wr(AFINE, 0); wr(ACOARSE, 0);
    ck_half("TP = 0 acts as 1 (UNVERIFIED)", 0, 8);
    // levels of the square: 31 (L = 15 is the top of Fig. 1) and 0
    {
        wr(AFINE, 4);
        until_change(0, 100);
        int a = lvl(0); until_change(0, 100); int b = lvl(0);
        ck("tone A swings between 0 and 31 at L = 15", (a == 31 && b == 0) || (a == 0 && b == 31));
    }
    wr(MIXER, NOISE_OFF_ALL | 0x05);   // tone B only
    wr(BFINE, 3); wr(BCOARSE, 0);
    ck_half("channel B, R2/R3 = 3: 24", 1, 24);
    wr(BCOARSE, 2);
    ck_half("channel B, R3 = 2: 8 x 0x203", 1, 8 * 0x203);
    ck("channel A, tone and noise disabled, is a constant 31 (UNVERIFIED)", lvl(0) == 31);
    wr(MIXER, NOISE_OFF_ALL | 0x03);   // tone C only
    wr(CFINE, 7); wr(CCOARSE, 0);
    ck_half("channel C, R4/R5 = 7: 56", 2, 56);
    wr(CCOARSE, 1);
    ck_half("channel C, R5 = 1: 8 x 0x107", 2, 8 * 0x107);
    // "The CPU can read the contents of the internal registers with no
    // effect on sound" (YM p. 4)
    {
        until_change(2, 10000);
        long n = 0;
        int v = lvl(2);
        while (lvl(2) == v && n < 10000) { rd(CFINE); clk(true); n++; }
        ckv("reads between every tick do not disturb channel C", n, 8 * 0x107);
    }

    printf("/SEL (YM p. 3: low divides CLOCK by 2)\n");
    wr(MIXER, NOISE_OFF_ALL | 0x06);
    wr(AFINE, 5); wr(ACOARSE, 0);
    top->sel_n = 0;
    ck_half("/SEL low, TP = 5: 80 CLOCK periods", 0, 80);
    wr(AFINE, 0x40);
    ck_half("/SEL low, TP = 0x40: 16 x 64", 0, 16 * 0x40);
    top->sel_n = 1;
    ck_half("/SEL high again: 8 x 64", 0, 8 * 0x40);

    printf("fixed levels (YM p. 7; Fig. 1 p. 8: L on the 5-bit curve as 2L + 1)\n");
    wr(MIXER, TONE_OFF_ALL | NOISE_OFF_ALL);
    for (int l = 0; l < 16; l++) {
        wr(AMPA, l); wr(AMPB, 15 - l); wr(AMPC, l ^ 5);
        char b[100];
        snprintf(b, sizeof b, "L = %d, %d, %d: levels %d, %d, %d%s", l, 15 - l, l ^ 5,
                 2 * l + 1, 2 * (15 - l) + 1, 2 * (l ^ 5) + 1,
                 l == 0 ? " (L = 0 as 1: UNVERIFIED)" : "");
        ck(b, lvl(0) == 2 * l + 1 && lvl(1) == 2 * (15 - l) + 1 && lvl(2) == 2 * (l ^ 5) + 1);
    }
    wr(AMPA, 0xe7);
    ckv("bits 7..5 of the level register are not used", lvl(0), 15);

    printf("mixer (YM p. 6, Figs. 2-4)\n");
    // with both disabled the channel is a constant level (UNVERIFIED: "nothing
    // is output" read as no tone, the level itself still on the DAC)
    reset();
    wr(AMPA, 9); wr(AMPB, 9); wr(AMPC, 9);
    wr(AFINE, 2); wr(BFINE, 3); wr(CFINE, 5); wr(NOISE, 1);
    {
        // tone A alone, noise A alone, both, neither; sample 4000 ticks
        struct { int mix; const char *w; } cases[] = {
            {0x3f, "R7 = 3F: A constant"},
            {0x3e, "R7 = 3E: A is tone A"},
            {0x37, "R7 = 37: A is noise"},
            {0x36, "R7 = 36: A is tone AND noise"},
        };
        // The independent models: tone A toggles every 16 ticks (TP = 2),
        // noise steps every 16 ticks (NP = 1, the LFSR below).
        for (auto &c : cases) {
            reset();
            wr(AMPA, 9); wr(AFINE, 2); wr(NOISE, 1);
            wr(MIXER, c.mix);
            uint32_t rng = 1;
            int tone = 0, bad = 0, ones = 0, zeros = 0;
            for (int t = 1; t <= 4000; t++) {
                clk(true);
                if (t % 16 == 0) {
                    tone ^= 1;
                    rng = (rng >> 1) | ((((rng ^ (rng >> 3)) & 1)) << 16);
                }
                int tg = (tone | (c.mix & 1)), ng = ((rng & 1) | (c.mix >> 3 & 1));
                int want = (tg & ng) ? 19 : 0;
                if (lvl(0) != want) bad++;
                if (lvl(0)) ones++; else zeros++;
            }
            char b[120];
            snprintf(b, sizeof b, "%s (%d of 4000 ticks wrong, %d on)", c.w, bad, ones);
            ck(b, bad == 0 && (c.mix == 0x3f ? zeros == 0 : zeros > 0 && ones > 0));
        }
        // each channel's bits are its own
        reset();
        wr(AMPA, 15); wr(AMPB, 15); wr(AMPC, 15);
        wr(MIXER, 0x3f & ~0x02);   // tone B only
        wr(AFINE, 1); wr(BFINE, 1); wr(CFINE, 1);
        // TP = 1: tone B starts low and toggles every 8 clocks
        tick(8);
        int b1 = lvl(1);
        tick(8);
        ck("R7 B1 is channel B's tone: A and C constant, B toggling",
           lvl(0) == 31 && lvl(2) == 31 && b1 == 31 && lvl(1) == 0);
        wr(MIXER, 0x3f & ~0x20);   // noise C only
        int cz = 0;
        for (int t = 0; t < 2000; t++) { clk(true); cz += lvl(2) == 0; }
        ck("R7 B5 is channel C's noise", cz > 0 && lvl(0) == 31 && lvl(1) == 31);
        wr(MIXER, 0x3f & ~0x10);   // noise B only
        int bz = 0; cz = 0;
        for (int t = 0; t < 2000; t++) { clk(true); bz += lvl(1) == 0; cz += lvl(2) == 0; }
        ck("R7 B4 is channel B's noise, C constant", bz > 0 && cz == 0);
        wr(MIXER, 0x3f & ~0x04);   // tone C only
        cz = 0;
        for (int t = 0; t < 192; t++) { clk(true); cz += lvl(2) == 0; }
        ck("R7 B2 is channel C's tone (low 96 of 192 clocks)", cz == 96);
        wr(MIXER, 0x3f & ~0x08);   // noise A only
        int az = 0;
        for (int t = 0; t < 2000; t++) { clk(true); az += lvl(0) == 0; }
        ck("R7 B3 is channel A's noise", az > 0 && lvl(1) == 31);
    }

    printf("noise (YM p. 6: fN = fMaster / 16 NP)\n");
    // The sequence: no document gives the shift register. UNVERIFIED: a
    // 17-bit LFSR, feedback bit 0 XOR bit 3, output bit 0, seeded with 1.
    for (int np : {1, 2, 7, 31, 0}) {
        reset();
        wr(AMPA, 15); wr(MIXER, 0x37); wr(NOISE, np | 0xe0);   // bits 7..5 unused
        int eff = np ? np : 1;
        uint32_t rng = 1;
        int bad = 0, steps = 0;
        for (long t = 1; t <= 16L * eff * 300; t++) {
            clk(true);
            if (t % (16L * eff) == 0) {
                rng = (rng >> 1) | ((((rng ^ (rng >> 3)) & 1)) << 16);
                steps++;
            }
            if (lvl(0) != ((rng & 1) ? 31 : 0)) bad++;
        }
        char b[120];
        snprintf(b, sizeof b, "NP = %d: the output steps every %d clocks for 300 steps%s",
                 np, 16 * eff, np ? " (LFSR UNVERIFIED)" : " (NP = 0 as 1: UNVERIFIED)");
        ck(b, bad == 0 && steps == 300);
    }
    {
        // the 17-bit register's period is 2^17 - 1 steps: UNVERIFIED with it
        reset();
        wr(AMPA, 15); wr(MIXER, 0x37); wr(NOISE, 1);
        // bits seen over a full period: 2^16 ones and 2^16 - 1 zeros
        long ones = 0;
        for (long s = 0; s < 131071; s++) { tick(16); ones += lvl(0) != 0; }
        ckv("over 2^17 - 1 steps the output is 1 2^16 times (UNVERIFIED)", ones, 65536);
    }

    printf("envelope (YM pp. 7-8, Table 4: 32 steps, fE = fMaster / 256 EP)\n");
    for (int sh = 0; sh < 16; sh++) {
        reset();
        std::vector<int> got = env_run(sh | 0xf0, 1, 8, 100);
        std::vector<int> want = table4(sh, 32, 100);
        int bad = 0, first = -1;
        for (size_t i = 0; i < got.size(); i++)
            if (got[i] != want[i]) { if (first < 0) first = i; bad++; }
        char b[160];
        snprintf(b, sizeof b, "shape %X%X%X%X, EP = 1: 100 steps of 8 clocks as Table 4 "
                 "(first wrong at %d: got %d want %d)", sh >> 3 & 1, sh >> 2 & 1, sh >> 1 & 1,
                 sh & 1, first, first < 0 ? 0 : got[first], first < 0 ? 0 : want[first]);
        ck(b, bad == 0);
    }
    {
        // EP = 3 and EP = 0x101: one step is 8 EP clocks, a pattern 256 EP
        reset();
        std::vector<int> got = env_run(0x0c, 3, 24, 70);
        std::vector<int> want = table4(0x0c, 32, 70);
        ck("EP = 3 (RB), sawtooth up: one step per 24 clocks", got == want);
        reset();
        got = env_run(0x08, 0x101, 8 * 0x101, 34);
        want = table4(0x08, 32, 34);
        ck("EP = 0x101 (RC is the high byte): one step per 2056 clocks", got == want);
        reset();
        got = env_run(0x0e, 0, 8, 70);
        want = table4(0x0e, 32, 70);
        ck("EP = 0 acts as 1 (UNVERIFIED)", got == want);
        // the repetition period: a sawtooth's top returns every 256 EP clocks
        reset();
        env_run(0x08, 2, 1, 1);
        // from the first clock at 31 to the next first clock at 31
        long a = 0;
        while (lvl(0) == 31 && a < 2000) { clk(true); a++; }
        while (lvl(0) != 31 && a < 4000) { clk(true); a++; }
        long n = 0;
        do { clk(true); n++; } while (lvl(0) == 31 && n < 2000);
        while (lvl(0) != 31 && n < 2000) { clk(true); n++; }
        ckv("shape 1000, EP = 2: repetition period 512 clocks (1/fE)", n, 512);
        // a write to RD restarts the pattern (UNVERIFIED: drawn, not said)
        reset();
        env_run(0x0d, 1, 8, 10);   // attack, at step 10
        wr(ESHAPE, 0x0d);
        ckv("rewriting RD mid-attack starts again at 0", lvl(0), 0);
        tick(8);
        ckv("and climbs from there", lvl(0), 1);
        wr(ESHAPE, 0x09);
        ckv("a decay starts from 31", lvl(0), 31);
        // the level registers' M bit selects the envelope per channel
        wr(AMPB, 0x10); wr(AMPC, 0x07);
        ck("M = 1 on B follows the envelope, M = 0 on C stays at L",
           lvl(1) == lvl(0) && lvl(2) == 15);
        tick(8 * 40);
        ck("shape 1001 has decayed to 0 and holds; C still fixed",
           lvl(0) == 0 && lvl(1) == 0 && lvl(2) == 15);
        // the envelope is gated by the mixer like a fixed level
        wr(ESHAPE, 0x0b);
        tick(8 * 33);
        wr(MIXER, NOISE_OFF_ALL | 0x06); wr(AFINE, 1);
        tick(1);
        until_change(0, 20);
        int x = lvl(0); until_change(0, 20); int y = lvl(0);
        ck("shape 1011 holds at 31, and the tone gates it", (x == 31 && y == 0) || (x == 0 && y == 31));
    }

    top->final();
    delete top;
    printf("tb_ym2149: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
