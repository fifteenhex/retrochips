// tb_msm6242b.cpp - the MSM6242B core: register map and bit widths, BCD
// time across every rollover (every leap year 00-99), 12/24 hour, the
// HOLD/BUSY protocol, STD.P in both modes at every rate, STOP, REST, TEST,
// the 30-second adjust and the host port.
//
//     make check-msm6242b
//
// Every expectation is derived from the data sheet, cited where used:
//   [DS] OKI Semiconductor MSM6242B (18 pp.): p. 3 register table, p. 8
//        the register notes and figure 10 (HOLD/BUSY), p. 9 CD, p. 10-11
//        CE and CF, figure 12, table 2, p. 14 application notes.
// Marked UNV: the data sheet does not say, the core's choice is checked so
// that a change of it is seen (doc/msm6242b.md lists them).
// One oscillator period is one `osc_en` clock; a second is 32768 of them.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmsm6242b.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vmsm6242b *top;
static int fails, checks;

static void ckv(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

static void clk1() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->wr = 0; top->pre_load = 0;
}
static void idle(int n = 1) { top->osc_en = 0; for (int i = 0; i < n; i++) clk1(); }
static void osc(long n) {
    top->osc_en = 1;
    for (long i = 0; i < n; i++) clk1();
    top->osc_en = 0;
}
static const long SECOND = 32768;     // 32.768 kHz crystal
static void secs(long n) { osc(n * SECOND); }

enum { S1 = 0, S10, MI1, MI10, H1, H10, D1, D10, MO1, MO10, Y1, Y10, WK, CD, CE, CF };
static void wr(unsigned a, unsigned d) {
    top->a = a; top->din = d; top->cs1 = 1; top->cs0_n = 0; top->rd = 0; top->wr = 1;
    top->osc_en = 0; clk1();
    top->cs0_n = 1; top->eval();          // CS1 stays high: it is the power monitor, not a decode
}
static unsigned rd(unsigned a) {
    top->a = a; top->cs1 = 1; top->cs0_n = 0; top->rd = 1; top->osc_en = 0; clk1();
    unsigned v = top->dout;
    top->rd = 0; top->cs0_n = 1; top->eval();
    return v;
}

// CD bits: 30s ADJ 8, IRQ FLAG 4, BUSY 2, HOLD 1. A write that is not meant
// to clear the IRQ FLAG has D2 = 1 ([DS] p. 9, p. 14).
static const unsigned ADJ = 8, IRQ = 4, BUSY = 2, HOLD = 1;
// CE: t1 8, t0 4, ITRPT/STND 2, MASK 1.   CF: TEST 8, 24/12 4, STOP 2, REST 1.
static const unsigned TEST = 8, H24 = 4, STOP = 2, REST = 1;

struct T { unsigned s, mi, h, w, d, mo, y; };
// [DS] p. 11 (c): to write the 24/12 bit REST must be 1. Time is set with
// REST held, so the divider restarts from 0 when REST is released.
static void put_t(const T &t, bool h24 = true) {
    wr(CF, REST | (h24 ? H24 : 0));
    wr(S1, t.s % 10); wr(S10, t.s / 10);
    wr(MI1, t.mi % 10); wr(MI10, t.mi / 10);
    wr(H1, t.h % 10); wr(H10, t.h / 10);
    wr(D1, t.d % 10); wr(D10, t.d / 10);
    wr(MO1, t.mo % 10); wr(MO10, t.mo / 10);
    wr(Y1, t.y % 10); wr(Y10, t.y / 10);
    wr(WK, t.w);
    wr(CF, h24 ? H24 : 0);
}
static T get_t() {
    T t;
    t.s = rd(S1) + 10 * rd(S10); t.mi = rd(MI1) + 10 * rd(MI10);
    t.h = rd(H1) + 10 * rd(H10); t.w = rd(WK);
    t.d = rd(D1) + 10 * rd(D10); t.mo = rd(MO1) + 10 * rd(MO10);
    t.y = rd(Y1) + 10 * rd(Y10);
    return t;
}
static unsigned long long packs(const T &t) {
    return ((unsigned long long)t.y << 48) | ((unsigned long long)t.mo << 40) |
           ((unsigned long long)t.d << 32) | ((unsigned long long)t.w << 28) |
           ((unsigned long long)t.h << 20) | ((unsigned long long)t.mi << 10) | t.s;
}
static void ckt(const char *w, const T &got, const T &want) {
    checks++;
    if (packs(got) == packs(want)) { printf("  ok   %s\n", w); return; }
    printf("  FAIL %s: got %02u-%02u-%02u w%u %02u:%02u:%02u want %02u-%02u-%02u w%u %02u:%02u:%02u\n", w,
           got.y, got.mo, got.d, got.w, got.h, got.mi, got.s,
           want.y, want.mo, want.d, want.w, want.h, want.mi, want.s);
    fails++;
}
static void roll(const char *w, T a, T b, int n = 1) {
    put_t(a);
    secs(n);
    ckt(w, get_t(), b);
}
static unsigned pull() { return top->stdp_pull; }

// ticks (up to cap) until STD.P changes level; -1 if it does not
static long until_change(long cap) {
    unsigned v = pull();
    top->osc_en = 1;
    for (long i = 1; i <= cap; i++) {
        clk1();
        if (pull() != v) { top->osc_en = 0; return i; }
    }
    top->osc_en = 0;
    return -1;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmsm6242b;
    top->cs1 = 1; top->cs0_n = 1; top->rd = 0; top->wr = 0; top->osc_en = 0;
    top->pre_load = 0;
    top->rst = 1; idle(4); top->rst = 0; idle(2);

    printf("tb_msm6242b: power-on state (UNV: the data sheet gives none)\n");
    ckt("rst: 00:00:00 Sunday, 1 January of year 00", get_t(), (T){0, 0, 0, 0, 1, 1, 0});
    secs(1);
    ckv("rst: the divider runs and the clock counts (1 s)", rd(S1), 1);
    osc(10);

    printf("tb_msm6242b: bus and registers\n");
    ckv("UNV power-on: CD reads 0 (the IRQ FLAG apart: STD.P runs at 1/64 s)", rd(CD) & ~IRQ, 0);
    ckv("UNV power-on: CE reads 0", rd(CE), 0);
    ckv("UNV power-on: CF reads 24-hour, the rest 0", rd(CF), H24);
    top->a = CE; top->din = 0xF; top->wr = 1; top->cs1 = 0; top->cs0_n = 0; clk1();
    top->cs1 = 1; top->cs0_n = 1; top->wr = 1; clk1(); top->wr = 0;
    ckv("a write with CS1 low or /CS0 high does not land", rd(CE), 0);
    top->a = CE; top->cs1 = 1; top->cs0_n = 0; top->rd = 1; top->eval();
    ckv("a read is driven with CS1, /CS0 and RD", top->dout_oe, 1);
    top->rd = 0; top->eval();
    ckv("not driven without RD", top->dout_oe, 0);
    top->rd = 1; top->cs1 = 0; top->eval();
    ckv("not driven with CS1 low", top->dout_oe, 0);
    top->cs1 = 1; top->cs0_n = 1; top->eval();
    ckv("not driven with /CS0 high", top->dout_oe, 0);
    top->rd = 0; top->cs1 = 1;

    {   // [DS] p. 3: the bits each register has; "Bit * does not exist ... held at 0 during a read"
        wr(CF, REST | H24);
        struct { unsigned a, want; const char *n; } w[] = {
            {S1, 0xF, "S1 has 4 bits"}, {S10, 0x7, "S10 has 3 bits"},
            {MI1, 0xF, "mi1 has 4 bits"}, {MI10, 0x7, "mi10 has 3 bits"},
            {H1, 0xF, "h1 has 4 bits"}, {H10, 0x3, "h10 in the 24-hour mode: 2 bits, PM/AM reads 0"},
            {D1, 0xF, "d1 has 4 bits"}, {D10, 0x3, "d10 has 2 bits"},
            {MO1, 0xF, "mo1 has 4 bits"}, {MO10, 0x1, "MO10 has 1 bit"},
            {Y1, 0xF, "y1 has 4 bits"}, {Y10, 0xF, "y10 has 4 bits"},
            {WK, 0x7, "week has 3 bits"},
        };
        for (auto &e : w) { wr(e.a, 0xF); ckv(e.n, rd(e.a), e.want); wr(e.a, 0x0); }
        wr(CF, 0);
        wr(CE, 0xA); ckv("CE reads back what was written (A)", rd(CE), 0xA);
        wr(CE, 0x5); ckv("CE reads back what was written (5)", rd(CE), 0x5);
        wr(CE, 0xF); ckv("CE reads back all four bits", rd(CE), 0xF);
        wr(CE, 0x0);
        wr(CF, 0xA); ckv("CF reads back TEST and STOP (the 24/12 and REST bits are 0)", rd(CF) & 0xB, 0xA);
        wr(CF, 0x0);
        wr(CD, 0x4 | 0x1); ckv("CD: HOLD is stored (with IRQ FLAG kept 1)", rd(CD) & 0x1, 1);
        wr(CD, 0x4); ckv("CD: HOLD cleared", rd(CD) & 0x1, 0);
        wr(CD, 0x4 | 0x2); ckv("CD: BUSY is read only", rd(CD) & 0x2, 0);
    }

    // ---- counting ([DS] p. 3, 8) ----------------------------------------------
    printf("tb_msm6242b: counting\n");
    {
        T a, b;
        a = (T){58, 12, 12, 3, 15, 6, 25}; b = a; b.s = 59;
        roll("one second", a, b);
        a = (T){59, 12, 12, 3, 15, 6, 25}; b = (T){0, 13, 12, 3, 15, 6, 25};
        roll("59 s -> next minute", a, b);
        a = (T){59, 59, 12, 3, 15, 6, 25}; b = (T){0, 0, 13, 3, 15, 6, 25};
        roll("59:59 -> next hour", a, b);
        a = (T){59, 58, 12, 3, 15, 6, 25}; b = (T){0, 59, 12, 3, 15, 6, 25};
        roll("58:59 -> 59:00, no hour carry", a, b);
        a = (T){59, 59, 22, 3, 15, 6, 25}; b = (T){0, 0, 23, 3, 15, 6, 25};
        roll("22:59:59 -> 23:00:00, same day", a, b);
        a = (T){59, 59, 23, 3, 15, 6, 25}; b = (T){0, 0, 0, 4, 16, 6, 25};
        roll("23:59:59 -> next day, week +1", a, b);
        a = (T){59, 59, 23, 6, 15, 6, 25}; b = (T){0, 0, 0, 0, 16, 6, 25};
        roll("week 6 wraps to 0", a, b);
        a = (T){59, 59, 9, 1, 9, 6, 25}; b = (T){0, 0, 10, 1, 9, 6, 25};
        roll("hour 9 -> 10", a, b);
        a = (T){59, 59, 23, 1, 9, 6, 25}; b = (T){0, 0, 0, 2, 10, 6, 25};
        roll("day 9 -> 10", a, b);
        a = (T){59, 59, 23, 1, 19, 6, 25}; b = (T){0, 0, 0, 2, 20, 6, 25};
        roll("day 19 -> 20", a, b);
        a = (T){59, 59, 23, 1, 29, 6, 25}; b = (T){0, 0, 0, 2, 30, 6, 25};
        roll("June 29 -> 30", a, b);
        {
            unsigned m31[] = {1, 3, 5, 7, 8, 10, 12};
            for (unsigned m : m31) {
                char n[60];
                snprintf(n, sizeof n, "month %u: day 30 -> day 31", m);
                a = (T){59, 59, 23, 2, 30, m, 25}; b = (T){0, 0, 0, 3, 31, m, 25};
                roll(n, a, b);
            }
        }
        struct { unsigned mo, last; } ml[] = {{1, 31}, {3, 31}, {4, 30}, {5, 31}, {6, 30}, {7, 31},
                                              {8, 31}, {9, 30}, {10, 31}, {11, 30}};
        for (auto &m : ml) {
            char n[80];
            snprintf(n, sizeof n, "month %u: day %u -> the 1st of month %u", m.mo, m.last, m.mo + 1);
            a = (T){59, 59, 23, 5, m.last, m.mo, 25}; b = (T){0, 0, 0, 6, 1, m.mo + 1, 25};
            roll(n, a, b);
        }
        a = (T){59, 59, 23, 5, 31, 12, 25}; b = (T){0, 0, 0, 6, 1, 1, 26};
        roll("Dec 31 -> Jan 1, year +1", a, b);
        a = (T){59, 59, 23, 5, 31, 12, 99}; b = (T){0, 0, 0, 6, 1, 1, 0};
        roll("Dec 31 99 -> Jan 1 00", a, b);
        a = (T){59, 59, 23, 5, 31, 12, 9}; b = (T){0, 0, 0, 6, 1, 1, 10};
        roll("year 09 -> 10", a, b);
        a = (T){59, 59, 23, 5, 31, 12, 98}; b = (T){0, 0, 0, 6, 1, 1, 99};
        roll("year 98 -> 99", a, b);
        // "The MSM6242B ... is capable of identifying a leap year automatically" ([DS] p. 8 (e)):
        // the Christian Era rule for two digits is every year divisible by 4. All of 00-99.
        unsigned bad = 0, bad2 = 0;
        for (unsigned y = 0; y < 100; y++) {
            put_t((T){59, 59, 23, 1, 28, 2, y});
            secs(1);
            T t = get_t();
            bool leap = (y % 4) == 0;
            if (leap) { if (t.d != 29 || t.mo != 2) bad |= 1; }
            else      { if (t.d != 1 || t.mo != 3) bad |= 2; }
            if (leap) {
                secs(0);
                put_t((T){59, 59, 23, 1, 29, 2, y});
                secs(1);
                t = get_t();
                if (t.d != 1 || t.mo != 3) bad2 |= 1;
            }
        }
        ckv("Feb 28 -> 29 in every year divisible by 4 (00-99)", bad & 1, 0);
        ckv("Feb 28 -> Mar 1 in every other year (00-99)", bad & 2, 0);
        ckv("Feb 29 -> Mar 1 in every leap year (00-99)", bad2, 0);
        // [DS] p. 8 (e): Feb 29 or Nov 31 of 1985 written become Mar 1 and Dec 1 at the day's carry
        put_t((T){0, 0, 12, 1, 29, 2, 85}); secs(1);
        ckt("an impossible Feb 29 1985 is kept until the day carry", get_t(), (T){1, 0, 12, 1, 29, 2, 85});
        a = (T){59, 59, 23, 1, 29, 2, 85}; b = (T){0, 0, 0, 2, 1, 3, 85};
        roll("Feb 29 1985 -> Mar 1 at the carry", a, b);
        a = (T){59, 59, 23, 1, 31, 11, 85}; b = (T){0, 0, 0, 2, 1, 12, 85};
        roll("Nov 31 1985 -> Dec 1 at the carry", a, b);
        a = (T){57, 59, 23, 6, 31, 12, 25}; b = (T){1, 0, 0, 0, 1, 1, 26};
        roll("four seconds across a year end", a, b, 4);
        put_t((T){10, 0, 0, 1, 1, 1, 25});
        osc(SECOND - 1);
        ckv("a second has not passed after 32767 periods", get_t().s, 10);
        osc(1);
        ckv("a second has passed after 32768 periods", get_t().s, 11);
        osc(SECOND - 1);
        ckv("the next also needs 32768", get_t().s, 11);
        osc(1);
        ckv("... and gets them", get_t().s, 12);
    }

    // ---- 12/24 hour ([DS] p. 3, 8 (d), 11 (c)) ---------------------------------
    printf("tb_msm6242b: 12 and 24 hour\n");
    {
        wr(CF, REST | H24); ckv("CF: 24-hour written with REST = 1 sticks", rd(CF) & H24, H24);
        wr(CF, REST); ckv("CF: 12-hour written with REST = 1 sticks", rd(CF) & H24, 0);
        wr(CF, H24); ckv("UNV: 24/12 is not changed by a write with REST = 0 ([DS] p. 11 (c))", rd(CF) & H24, 0);
        wr(CF, REST | H24); wr(CF, 0); ckv("UNV: a write with REST = 0 keeps the 24/12 bit it found (24-hour)", rd(CF) & H24, H24);
        // 11:59:58 a.m. in the 12-hour mode
        wr(CF, REST);
        wr(H1, 1); wr(H10, 1); wr(MI1, 9); wr(MI10, 5); wr(S1, 8); wr(S10, 5);
        wr(D1, 0); wr(D10, 1); wr(WK, 1);
        wr(CF, 0);
        ckv("12-hour a.m.: h10 = 1, PM/AM 0", rd(H10), 1);
        secs(2);
        ckv("11:59:59 a.m. + 2 s: 12 p.m., ones 2", rd(H1), 2);
        ckv("... h10 D0 = 1 and the PM bit (D2) set", rd(H10), 5);
        ckv("... the day did not change", rd(D1) + 10 * rd(D10), 10);
        wr(S1, 9); wr(S10, 5); wr(MI1, 9); wr(MI10, 5);
        wr(CF, REST); wr(CF, 0);
        secs(1);
        ckv("12:59:59 p.m. -> 1:00:00 p.m.: ones 1", rd(H1), 1);
        ckv("... h10 0 and PM stays", rd(H10), 4);
        wr(CF, REST);
        wr(H1, 1); wr(H10, 5); wr(S1, 9); wr(S10, 5); wr(MI1, 9); wr(MI10, 5);
        wr(CF, 0);
        secs(1);
        ckv("11:59:59 p.m. -> 12:00:00 a.m.: ones 2", rd(H1), 2);
        ckv("... h10 1, PM clear", rd(H10), 1);
        ckv("... the day carried", rd(D1) + 10 * rd(D10), 11);
        ckv("... and the week", rd(WK), 2);
        // h20 in the 12-hour mode reads 0 ([DS] p. 8 (d))
        wr(CF, REST); wr(H10, 0x7); ckv("12-hour: h20 (D1) reads 0, h10 and PM stay", rd(H10), 5);
        wr(CF, REST | H24); wr(H10, 0x7);
        ckv("24-hour: PM/AM (D2) reads 0, D1 D0 are digits", rd(H10), 3);
        wr(CF, H24);
        // 24-hour: 12 stays 12, 23 -> 00
        put_t((T){59, 59, 11, 1, 10, 6, 25}); secs(1);
        ckt("24-hour: 11:59:59 -> 12:00:00", get_t(), (T){0, 0, 12, 1, 10, 6, 25});
        put_t((T){59, 59, 12, 1, 10, 6, 25}); secs(1);
        ckt("24-hour: 12:59:59 -> 13:00:00", get_t(), (T){0, 0, 13, 1, 10, 6, 25});
        // switching the mode converts nothing (UNV)
        put_t((T){0, 0, 23, 1, 10, 6, 25});
        wr(CF, REST); wr(CF, 0);
        ckv("UNV: 24 -> 12 hour keeps the digits (1-hour)", rd(H1), 3);
        ckv("UNV: ... h10 D0 as it was, h20 reads 0 in the 12-hour mode, no PM", rd(H10), 0);
        // the PM bit reads 0 in the 24-hour mode whatever it held ([DS] p. 8 (d))
        wr(H10, 0x5);
        ckv("12-hour: PM set", rd(H10), 5);
        wr(CF, REST | H24); wr(CF, H24);
        ckv("24-hour: a PM bit left over from the 12-hour mode reads 0", rd(H10), 1);
    }

    // ---- HOLD and BUSY ([DS] p. 8-9, figure 10) ---------------------------------
    printf("tb_msm6242b: HOLD and BUSY\n");
    {
        // a carry that arrives while HOLD = 1 is applied when it goes 0
        put_t((T){9, 0, 1, 1, 1, 1, 25});
        osc(SECOND - 100);
        wr(CD, IRQ | HOLD);
        ckv("HOLD set well before a carry: BUSY 0", rd(CD) & BUSY, 0);
        ckv("HOLD reads 1", rd(CD) & HOLD, HOLD);
        osc(300);
        ckv("HOLD = 1 across the carry: seconds (ones) unchanged", rd(S1), 9);
        ckv("... and tens unchanged", rd(S10), 0);
        ckv("... BUSY still 0", rd(CD) & BUSY, 0);
        wr(CD, IRQ);
        idle(2);
        ckv("HOLD back to 0: the carry is applied (ones)", rd(S1), 0);
        ckv("... tens", rd(S10), 1);
        osc(SECOND - 201);
        ckv("... and the clock goes on: the next second has not yet passed", rd(S1), 0);
        osc(1);
        ckv("... passes on time (the held carry cost nothing)", rd(S1), 1);

        // HOLD set while a carry is rippling: BUSY
        put_t((T){9, 0, 1, 1, 1, 1, 25});
        osc(SECOND);
        wr(CD, IRQ | HOLD);
        ckv("HOLD set at the carry: BUSY 1", rd(CD) & BUSY, BUSY);
        ckv("... BUSY stays while HOLD is 1", (osc(40), rd(CD)) & BUSY, BUSY);
        wr(CD, IRQ);
        ckv("HOLD 0: BUSY is not cleared at once", rd(CD) & BUSY, BUSY);
        osc(1);
        ckv("... nor after one period (sampled at about 16 kHz: two)", rd(CD) & BUSY, BUSY);
        osc(1);
        ckv("... it clears within two oscillator periods (about 16 kHz)", rd(CD) & BUSY, 0);
        put_t((T){9, 0, 1, 1, 1, 1, 25});
        osc(SECOND + 40);
        wr(CD, IRQ | HOLD);
        ckv("HOLD set a little after the carry: BUSY 0", rd(CD) & BUSY, 0);
        wr(CD, IRQ);
        // the data sheet's figure 10 protocol, with the carry at every offset around it
        unsigned torn = 0, lost = 0;
        for (int k = 0; k < 14; k++) {
            put_t((T){9, 0, 1, 1, 1, 1, 25});
            osc(SECOND - 7 + k);
            unsigned s;
            for (int tries = 0; ; tries++) {
                wr(CD, IRQ | HOLD);
                if (!(rd(CD) & BUSY)) { s = rd(S1) + 10 * rd(S10); break; }
                wr(CD, IRQ);
                osc(8);
                if (tries > 5) { s = 99; break; }
            }
            wr(CD, IRQ);
            if (s != 9 && s != 10) torn++;
            osc(30);
            if (rd(S1) + 10 * rd(S10) != 10) lost++;
        }
        ckv("figure 10: every read is the second before or after the carry", torn, 0);
        ckv("figure 10: the carry is applied in every case", lost, 0);
        // CS1 low clears HOLD and REST ([DS] p. 9, 10)
        wr(CD, IRQ | HOLD);
        top->cs1 = 0; idle(2); top->cs1 = 1;
        ckv("CS1 low clears HOLD", rd(CD) & HOLD, 0);
        wr(CF, H24 | REST);
        ckv("REST reads 1", rd(CF) & REST, REST);
        top->cs1 = 0; idle(2); top->cs1 = 1;
        ckv("CS1 low clears REST", rd(CF) & REST, 0);
        wr(CF, H24);
    }

    // ---- STD.P and the IRQ FLAG ([DS] p. 9-11, figure 12, table 2) -------------------
    printf("tb_msm6242b: STD.P\n");
    {
        // interrupt mode, 1/64 s
        put_t((T){0, 0, 1, 1, 1, 1, 25});
        wr(CE, 2);                             // t1 t0 = 00, ITRPT/STND = 1, MASK = 0
        wr(CD, 0); wr(CD, IRQ);                // clear what the earlier sections left
        osc(511);
        ckv("1/64 s: nothing yet after 511 periods", pull(), 0);
        osc(1);
        ckv("1/64 s: STD.P low at 512 periods", pull(), 1);
        ckv("... IRQ FLAG set", rd(CD) & IRQ, IRQ);
        osc(1500);
        ckv("interrupt mode: STD.P stays low until written (and ignores new events)", pull(), 1);
        wr(CD, IRQ | HOLD); wr(CD, IRQ);
        ckv("a write with the IRQ FLAG bit 1 leaves it set", rd(CD) & IRQ, IRQ);
        ckv("... and STD.P low", pull(), 1);
        wr(CD, 0);                             // IRQ FLAG <- 0
        ckv("a 0 written to IRQ FLAG releases STD.P", pull(), 0);
        ckv("... and the flag", rd(CD) & IRQ, 0);
        osc(1);
        wr(CD, IRQ);
        osc(1000);                             // up to the next event at tick 2048
        ckv("the next event is at the next 512-period boundary, not before", pull(), 1);
        wr(CD, 0);
        // writing a 1 to IRQ FLAG never sets it ([DS] p. 9)
        ckv("writing 1 to the IRQ FLAG does not set it", (wr(CD, IRQ), rd(CD) & IRQ), 0);
        // writing HOLD with IRQ FLAG = 0 clears a flag set meanwhile (p. 14)
        wr(CE, 2); osc(2048);
        ckv("flag set again by the next event", rd(CD) & IRQ, IRQ);
        wr(CD, HOLD);                          // HOLD with IRQ FLAG bit 0
        ckv("UNV (p. 14): a write with IRQ = 0 clears the flag whatever else it writes", rd(CD) & IRQ, 0);
        wr(CD, IRQ);
        // rates
        for (unsigned r = 0; r < 4; r++) {
            const char *nm[] = {"1/64 s", "1 s", "1 minute", "1 hour"};
            char n[100];
            T st;
            long first_at;
            unsigned ce = (r << 2) | 2;
            if (r == 0)      { st = (T){0, 0, 1, 1, 1, 1, 25}; first_at = 512; }
            else if (r == 1) { st = (T){0, 0, 1, 1, 1, 1, 25}; first_at = SECOND; }
            else if (r == 2) { st = (T){59, 5, 1, 1, 1, 1, 25}; first_at = SECOND; }
            else             { st = (T){59, 59, 1, 1, 1, 1, 25}; first_at = SECOND; }
            if (r == 3) {          // a minute carry is not an hour carry
                put_t((T){59, 58, 1, 1, 1, 1, 25});
                wr(CE, ce); wr(CD, IRQ);
                secs(1);
                ckv("1 hour: no event at a minute carry", pull(), 0);
            }
            put_t(st);
            wr(CE, ce); wr(CD, IRQ);
            osc(first_at - 1);
            snprintf(n, sizeof n, "%s: no event one period early", nm[r]); ckv(n, pull(), 0);
            osc(1);
            snprintf(n, sizeof n, "%s: event at the carry", nm[r]); ckv(n, pull(), 1);
            wr(CD, 0);
            snprintf(n, sizeof n, "%s: cleared by a write", nm[r]); ckv(n, pull(), 0);
            wr(CD, IRQ);
        }
        // the minute and hour events are the carries, not the time of day
        put_t((T){58, 5, 1, 1, 1, 1, 25});
        wr(CE, 0xA); wr(CD, IRQ);
        secs(1);
        ckv("minute rate: no event at second 59", pull(), 0);
        secs(1);
        ckv("minute rate: event when the minutes count", pull(), 1);
        wr(CD, 0);
        // MASK
        put_t((T){0, 0, 1, 1, 1, 1, 25});
        wr(CE, 3); wr(CD, IRQ);                // 1/64 s, interrupt mode, MASK = 1
        osc(2000);
        ckv("MASK = 1: STD.P stays open", pull(), 0);
        ckv("MASK = 1: no IRQ FLAG (UNV)", rd(CD) & IRQ, 0);
        wr(CE, 2);
        osc(1100);
        ckv("MASK back to 0: events resume", pull(), 1);
        wr(CE, 3);
        ckv("MASK set while low: the pin is open at once", pull(), 0);
        wr(CE, 2); wr(CD, 0);

        // standard pulse mode: low for 7.8125 ms ([DS] p. 11 (d)) = 256 periods
        put_t((T){0, 0, 1, 1, 1, 1, 25});
        wr(CE, 0);                             // 1/64 s, standard pulse, MASK 0
        wr(CD, IRQ);
        osc(512);
        ckv("standard pulse: low at the event", pull(), 1);
        ckv("... the IRQ FLAG follows it", rd(CD) & IRQ, IRQ);
        osc(255);
        ckv("... still low after 255 periods", pull(), 1);
        osc(1);
        ckv("... high after 256 (7.8125 ms)", pull(), 0);
        ckv("... the IRQ FLAG cleared itself", rd(CD) & IRQ, 0);
        osc(255);
        ckv("1/64 s: next pulse after 512 periods (255 into it)", pull(), 0);
        osc(1);
        ckv("... on time", pull(), 1);
        wr(CD, 0);
        ckv("a 0 written to the IRQ FLAG ends the pulse early", pull(), 0);
        wr(CD, IRQ);
        // second pulses are the same width; minute pulses too
        put_t((T){0, 0, 1, 1, 1, 1, 25});
        wr(CE, 4); wr(CD, IRQ);                // 1 s, standard pulse
        osc(SECOND);
        osc(255);
        ckv("1 s pulse: low 255 periods into it", pull(), 1);
        osc(1);
        ckv("1 s pulse: high after 256", pull(), 0);

        // STOP freezes the divider and the pulse in it ([DS] p. 10-11 (g))
        put_t((T){0, 0, 1, 1, 1, 1, 25});
        wr(CE, 0); wr(CD, IRQ);
        osc(512 + 100);
        ckv("pulse started", pull(), 1);
        wr(CF, H24 | STOP);
        osc(2000);
        ckv("STOP: the pulse is frozen low", pull(), 1);
        wr(CF, H24);
        osc(155);
        ckv("STOP released: 155 periods later the pulse is still low", pull(), 1);
        osc(1);
        ckv("... and ends 156 after (256 - 100)", pull(), 0);
        wr(CE, 2); wr(CD, IRQ);
    }

    // ---- STOP, REST, TEST ([DS] p. 10-11) -------------------------------------------
    printf("tb_msm6242b: STOP, REST, TEST\n");
    {
        wr(CE, 3);                             // MASK on: leave STD.P alone
        put_t((T){20, 0, 1, 1, 1, 1, 25});
        wr(CF, H24 | STOP);
        secs(3);
        ckv("STOP = 1: the clock does not count", get_t().s, 20);
        wr(CF, H24);
        osc(SECOND);
        ckv("STOP = 0: it counts again", get_t().s, 21);
        put_t((T){30, 0, 1, 1, 1, 1, 25});
        osc(1000);
        wr(CF, H24 | STOP); osc(8000); wr(CF, H24);
        osc(SECOND - 1000 - 1);
        ckv("a stop of 8000 periods delays the second by as many (no step early)", get_t().s, 30);
        osc(8000);
        ckv("... and the second passes 8000 periods later", get_t().s, 31);
        // STOP gates the carry into the 8192 Hz stage: the two stages below go on, so a
        // stop that is not a multiple of 4 periods is lost to the phase (up-ticks at
        // multiples of 4 periods: 2000 of them fall in 8002, so the second ends at 40768)
        put_t((T){30, 0, 1, 1, 1, 1, 25});
        osc(1000);
        wr(CF, H24 | STOP); osc(8002); wr(CF, H24);
        osc(40768 - 9002 - 1);
        ckv("a stop of 8002 periods: no step 1 period early", get_t().s, 30);
        osc(1);
        ckv("... the second ends at 40768 (the prescaler kept running)", get_t().s, 31);
        // REST holds the divider at 0 ([DS] p. 11 (a))
        put_t((T){40, 0, 1, 1, 1, 1, 25});
        osc(20000);
        wr(CF, H24 | REST); secs(2);
        ckv("REST = 1: the clock does not count", get_t().s, 40);
        wr(CF, H24);
        osc(SECOND - 1);
        ckv("REST released: a whole second again (no step at 32767)", get_t().s, 40);
        osc(1);
        ckv("... steps at 32768", get_t().s, 41);
        // TEST: STOP and REST do not inhibit counting ([DS] p. 10 (d))
        put_t((T){50, 0, 1, 1, 1, 1, 25});
        wr(CF, H24 | TEST | STOP | REST);
        secs(1);
        ckv("TEST = 1: STOP and REST do not inhibit counting", get_t().s, 51);
        // ... but HOLD does
        wr(CD, IRQ | HOLD); secs(1);
        ckv("TEST = 1: HOLD still holds", rd(S1) + 10 * rd(S10), 51);
        wr(CD, IRQ);
        wr(CF, H24);
    }

    // ---- 30-s ADJ ([DS] p. 9 (d), 11 (f)) ----------------------------------------------
    printf("tb_msm6242b: 30-second adjust\n");
    {
        wr(CE, 3);
        put_t((T){29, 10, 5, 1, 1, 1, 25});
        wr(CD, IRQ | ADJ);
        T t = get_t();
        ckv("ADJ at 29 s: seconds to 00", t.s, 0);
        ckv("ADJ at 29 s: minute unchanged", t.mi, 10);
        ckv("ADJ bit reads 1 after the write", rd(CD) & ADJ, ADJ);
        wr(S1, 5); wr(S10, 4);
        wr(CD, IRQ | ADJ);
        ckv("UNV: a second ADJ write inside the 125 ms is ignored", rd(S1) + 10 * rd(S10), 45);
        wr(S1, 0); wr(S10, 0);
        osc(4095);
        ckv("ADJ bit still 1 after 4095 periods", rd(CD) & ADJ, ADJ);
        osc(1);
        ckv("ADJ bit back to 0 after 125 ms (4096 periods)", rd(CD) & ADJ, 0);
        put_t((T){30, 10, 5, 1, 1, 1, 25});
        wr(CD, IRQ | ADJ);
        t = get_t();
        ckv("ADJ at 30 s: seconds to 00", t.s, 0);
        ckv("ADJ at 30 s: minute +1", t.mi, 11);
        osc(4096);
        put_t((T){59, 59, 23, 1, 31, 12, 25});
        wr(CD, IRQ | ADJ);
        t = get_t();
        ckv("ADJ at 23:59:59: carries through the hour", t.h * 10000 + t.mi * 100 + t.s, 0);
        ckv("... the day", t.d, 1);
        ckv("... the year", t.y, 26);
        osc(4096);
        put_t((T){0, 10, 5, 1, 1, 1, 25});
        wr(CD, IRQ | ADJ);
        ckv("ADJ at 00 s: nothing moves", get_t().mi, 10);
        osc(4096);
        // [DS] p. 11 (f): the carry can raise STD.P at minute rate
        put_t((T){40, 10, 5, 1, 1, 1, 25});
        wr(CE, 0xA); wr(CD, IRQ);
        wr(CD, IRQ | ADJ);
        ckv("minute rate: the adjust's minute carry raises STD.P", pull(), 1);
        wr(CD, 0); osc(4096);
        put_t((T){20, 10, 5, 1, 1, 1, 25});
        wr(CE, 0xA); wr(CD, IRQ);
        wr(CD, IRQ | ADJ);
        ckv("minute rate: no carry (and no STD.P) when the seconds are below 30", pull(), 0);
        osc(4096);
        wr(CE, 3);
    }

    // ---- host port ---------------------------------------------------------------------
    printf("tb_msm6242b: host port\n");
    {
        wr(CF, REST | H24); wr(CF, H24);
        top->pre_sec = 0x45; top->pre_min = 0x32; top->pre_hour = 0x17; top->pre_dow = 4;
        top->pre_day = 0x28; top->pre_mon = 0x02; top->pre_year = 0x24;
        osc(12345);                                    // the divider is not at a second
        top->pre_load = 1; clk1(); idle(1);
        ckv("preset: t_sec", top->t_sec, 0x45);
        ckv("preset: t_min", top->t_min, 0x32);
        ckv("preset: t_hour", top->t_hour, 0x17);
        ckv("preset: t_dow", top->t_dow, 4);
        ckv("preset: t_day", top->t_day, 0x28);
        ckv("preset: t_mon", top->t_mon, 0x02);
        ckv("preset: t_year", top->t_year, 0x24);
        T t = get_t();
        ckt("preset: the bus reads it", t, (T){45, 32, 17, 4, 28, 2, 24});
        osc(SECOND - 1);
        ckv("preset restarts the divider: no step at 32767", get_t().s, 45);
        osc(1);
        ckv("preset: the clock runs from it (a whole second after)", get_t().s, 46);
        // a carry held by HOLD is dropped by a preset
        wr(CD, IRQ | HOLD); osc(SECOND + 100);
        top->pre_sec = 0x20; top->pre_load = 1; clk1(); idle(1);
        wr(CD, IRQ); idle(4);
        ckv("preset drops a carry held by HOLD", get_t().s, 20);
        wr(CF, REST); wr(CF, 0);                       // 12-hour
        top->pre_hour = 0x15; top->pre_load = 1; clk1(); idle(1);
        ckv("12-hour: preset 15:xx reads 3 in the ones", rd(H1), 3);
        ckv("12-hour: ... with the PM bit (D2)", rd(H10), 4);
        ckv("12-hour: t_hour gives 24-hour BCD", top->t_hour, 0x15);
        top->pre_hour = 0x00; top->pre_load = 1; clk1(); idle(1);
        ckv("12-hour: preset 00:xx is 12 a.m.: ones", rd(H1), 2);
        ckv("12-hour: ... h10 1, no PM", rd(H10), 1);
        ckv("12-hour: t_hour gives 00", top->t_hour, 0x00);
        top->pre_hour = 0x12; top->pre_load = 1; clk1(); idle(1);
        ckv("12-hour: preset 12:xx is 12 p.m.", rd(H10), 5);
        wr(CF, REST | H24); wr(CF, H24);
        top->pre_hour = 0x17; top->pre_load = 1; clk1(); idle(1);
        wr(CF, REST); wr(CF, 0);
        ckv("UNV: preset 17:xx in the 24-hour mode, then 12-hour: digits kept, no PM", rd(H10), 1);
        wr(CF, REST | H24); wr(CF, H24);
    }

    printf("tb_msm6242b: reset\n");
    {
        wr(CE, 2); wr(CD, 0); wr(CD, IRQ);
        osc(600);
        ckv("an interrupt is pending", rd(CD) & IRQ, IRQ);
        top->rst = 1; idle(2); top->rst = 0; idle(1);
        ckv("rst clears the IRQ FLAG", rd(CD) & IRQ, 0);
        ckv("rst clears CE", rd(CE), 0);
        ckt("rst puts the clock back to 00:00:00 1 January year 00", get_t(), (T){0, 0, 0, 0, 1, 1, 0});
    }

    printf("tb_msm6242b: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
