// tb_rp5c01.cpp - the RP5C01A core: bus map and banks, BCD time across
// every rollover, 12/24 hour, leap year counter, Timer EN, divider reset,
// alarm, 16 Hz / 1 Hz outputs, ADJ, RAM and the host port.
//
//     make check-rp5c01
//
// Every expectation is derived from the data sheet, cited where used:
//   [DS] Ricoh RP/RF5C01A data sheet EK-086-9804 (June 1995): p. 5
//        address mapping, p. 6 MODE register / 12-24 / leap counter /
//        reset controller, p. 2 pins (ADJ, ALARM).
// Marked UNV: the data sheet does not say, the core's choice is checked so
// that a change of it is seen (doc/rp5c01.md lists them).
// One oscillator period is one `osc_en` clock; a second is 32768 of them.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vrp5c01.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vrp5c01 *top;
static int fails, checks;

static void ckv(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

// ---- clocking -------------------------------------------------------
static void clk1() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->wr = 0; top->pre_load = 0; top->ram_we = 0;
}
static void idle(int n = 1) { top->osc_en = 0; for (int i = 0; i < n; i++) clk1(); }
// n oscillator periods, one core clock each
static void osc(long n) {
    top->osc_en = 1;
    for (long i = 0; i < n; i++) clk1();
    top->osc_en = 0;
}
static const long SECOND = 32768;   // [DS] p. 1: 32.768 kHz crystal
static void secs(long n) { osc(n * SECOND); }

// ---- bus ------------------------------------------------------------
enum { S1 = 0, S10, MI1, MI10, H1, H10, WK, D1, D10, MO1, MO10, Y1, Y10, MODE, TEST, RESET };
static void wr(unsigned a, unsigned d) {
    top->a = a; top->din = d; top->cs1 = 1; top->cs0_n = 0; top->rd = 0; top->wr = 1;
    top->osc_en = 0; clk1();
    top->cs1 = 0; top->cs0_n = 1; top->eval();
}
static unsigned rd(unsigned a) {
    top->a = a; top->cs1 = 1; top->cs0_n = 0; top->rd = 1; top->osc_en = 0; clk1();
    unsigned v = top->dout;
    top->rd = 0; top->cs1 = 0; top->cs0_n = 1; top->eval();
    return v;
}
static unsigned g_en = 8;     // the Timer EN / Alarm EN bits bank() keeps
static void bank(unsigned m, unsigned en = ~0u) { wr(MODE, (en == ~0u ? g_en : en) | m); }

static void divreset() { wr(RESET, 0xE); wr(RESET, 0xC); }          // [DS] p. 6: F D1 resets the divider; D3 D2 = 1: clocks off

struct T { unsigned s, mi, h, w, d, mo, y; };
static T cur_t;

static void put_t(const T &t) {   // bank 0, 24-hour counting
    bank(0);
    wr(S1, t.s % 10); wr(S10, t.s / 10);
    wr(MI1, t.mi % 10); wr(MI10, t.mi / 10);
    wr(H1, t.h % 10); wr(H10, t.h / 10);
    wr(WK, t.w);
    wr(D1, t.d % 10); wr(D10, t.d / 10);
    wr(MO1, t.mo % 10); wr(MO10, t.mo / 10);
    wr(Y1, t.y % 10); wr(Y10, t.y / 10);
    divreset();
}
static T get_t() {
    T t;
    bank(0);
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

// Set `a`, run `n` seconds, expect `b`. The leap counter is set first.
static void roll(const char *w, T a, unsigned lp, T b, int n = 1) {
    bank(1); wr(11, lp);                // bank 1, address B: leap year counter
    bank(1); wr(10, 1);                 // address A: 24-hour
    put_t(a);
    secs(n);
    ckt(w, get_t(), b);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vrp5c01;
    top->rst = 1; idle(4); top->rst = 0; idle(2);
    top->cs1 = 0; top->cs0_n = 1; top->rd = 0; top->adj = 0;
    top->pre_load = 0; top->ram_we = 0; top->ram_a = 0; top->ram_d = 0;

    printf("tb_rp5c01: power-on state (UNV: the data sheet gives none)\n");
    {
        T t = get_t();
        ckt("rst: 00:00:00 Sunday, 1 January of year 00", t, (T){0, 0, 0, 0, 1, 1, 0});
        ckv("rst: MODE = Timer EN, bank 0", rd(MODE), 8);
        bank(1, 0); ckv("rst: 24-hour", rd(10), 1); ckv("rst: leap counter 0", rd(11), 0);
        ckv("rst: alarm minute 0", rd(2) + rd(3), 0); ckv("rst: alarm hour 0", rd(4) + rd(5), 0);
        ckv("rst: alarm day of week 0", rd(6), 0); ckv("rst: alarm day 0", rd(7) + rd(8), 0);
        wr(MODE, 0xC);
        unsigned lows = 0;
        top->osc_en = 1;
        for (long i = 0; i < SECOND; i++) { clk1(); lows += top->alarm_pull; }
        top->osc_en = 0;
        ckv("rst: no clock on ALARM (16 Hz and 1 Hz off) and no alarm at 00:00 day 0", lows, 0);
        ckv("rst: the divider runs and the clock counts (1 s)", get_t().s, 1);
        wr(MODE, 0x8);
    }

    printf("tb_rp5c01: bus, banks, registers\n");
    // chip select ([DS] p. 2: enabled when CS = H and /CS = L)
    top->a = MODE; top->din = 0xF; top->wr = 1; top->cs1 = 0; top->cs0_n = 0; clk1();
    top->cs1 = 1; top->cs0_n = 1; top->wr = 1; clk1(); top->wr = 0;
    top->cs1 = 1; top->cs0_n = 0; top->rd = 1; top->a = MODE; top->eval();
    ckv("a write with CS low or /CS high does not land", top->dout, 0x8);   // power-on UNV: Timer EN
    ckv("a read is driven with CS and /CS and RD", top->dout_oe, 1);
    top->rd = 0; top->eval();
    ckv("no drive without RD", top->dout_oe, 0);
    top->rd = 1; top->cs1 = 0; top->eval();
    ckv("no drive with CS low", top->dout_oe, 0);
    top->cs1 = 1; top->cs0_n = 1; top->eval();
    ckv("no drive with /CS high", top->dout_oe, 0);
    top->rd = 0; top->cs1 = 0;

    // MODE register: all four bits read and write ([DS] p. 6)
    wr(MODE, 0x0); ckv("MODE reads back 0", rd(MODE), 0x0);
    wr(MODE, 0x5); ckv("MODE reads back 5", rd(MODE), 0x5);
    wr(MODE, 0xA); ckv("MODE reads back A", rd(MODE), 0xA);
    wr(MODE, 0xF); ckv("MODE reads back F", rd(MODE), 0xF);
    wr(MODE, 0x8);

    // register widths: bits a register has hold, bits it lacks read 0 ([DS] p. 5)
    {
        wr(MODE, 0x0);   // Timer EN 0: nothing moves while we write
        struct { unsigned a, want; const char *n; } w[] = {
            {S1, 0xF, "1-second 4 bits"}, {S10, 0x7, "10-second 3 bits"},
            {MI1, 0xF, "1-minute 4 bits"}, {MI10, 0x7, "10-minute 3 bits"},
            {H1, 0xF, "1-hour 4 bits"}, {H10, 0x3, "10-hour 2 bits"},
            {WK, 0x7, "day-of-week 3 bits"}, {D1, 0xF, "1-day 4 bits"},
            {D10, 0x3, "10-day 2 bits"}, {MO1, 0xF, "1-month 4 bits"},
            {MO10, 0x1, "10-month 1 bit"}, {Y1, 0xF, "1-year 4 bits"},
            {Y10, 0xF, "10-year 4 bits"},
        };
        // 24-hour mode so that the h10 nibble is two plain bits
        wr(MODE, 0x1); wr(10, 1); wr(MODE, 0x0);
        for (auto &e : w) { wr(e.a, 0xF); ckv(e.n, rd(e.a), e.want); wr(e.a, 0x0); }
        wr(TEST, 0xF); ckv("TEST register reads 0 (write only)", rd(TEST), 0);
        ckv("TEST register value is kept", top->test_o, 0xF);
        wr(RESET, 0xC); ckv("reset controller reads 0 (write only)", rd(RESET), 0);
        wr(TEST, 0x0);
    }

    // bank 1 holds the alarm: its registers are separate from the time
    {
        wr(MODE, 0x0);
        wr(MI1, 0x3); wr(MI10, 0x2);
        bank(1, 0); wr(2, 0x9); wr(3, 0x4);
        ckv("alarm minute 1 reads", rd(2), 0x9);
        ckv("alarm minute 10 reads", rd(3), 0x4);
        bank(0, 0);
        ckv("the time's minutes are not the alarm's (1)", rd(MI1), 0x3);
        ckv("the time's minutes are not the alarm's (10)", rd(MI10), 0x2);
        bank(1, 0);
        wr(4, 0xF); wr(5, 0xF); wr(6, 0xF); wr(7, 0xF); wr(8, 0xF);
        ckv("alarm 1-hour 4 bits", rd(4), 0xF);
        ckv("alarm 10-hour 2 bits", rd(5), 0x3);
        ckv("alarm day of week 3 bits", rd(6), 0x7);
        ckv("alarm 1-day 4 bits", rd(7), 0xF);
        ckv("alarm 10-day 2 bits", rd(8), 0x3);
        wr(3, 0xF); ckv("alarm 10-minute 3 bits", rd(3), 0x7);
        wr(0, 0xF); wr(1, 0xF); wr(9, 0xF); wr(12, 0xF);
        ckv("bank 1 address 0 does not exist: reads 0", rd(0), 0);
        ckv("bank 1 address 1 does not exist: reads 0", rd(1), 0);
        ckv("bank 1 address 9 does not exist: reads 0", rd(9), 0);
        ckv("bank 1 address C does not exist: reads 0", rd(12), 0);
        wr(10, 0xF); ckv("12/24 select has one bit (address A)", rd(10), 1);
        wr(10, 0x0); ckv("12/24 select reads 0 for 12-hour", rd(10), 0);
        wr(10, 0x1);
        wr(11, 0xF); ckv("leap year counter has two bits (address B)", rd(11), 3);
        wr(11, 0);
        // F D0: reset every alarm register ([DS] p. 6)
        wr(RESET, 0xD);
        ckv("F D0 clears alarm minute 1", rd(2), 0);
        ckv("F D0 clears alarm 10-minute", rd(3), 0);
        ckv("F D0 clears alarm 1-hour", rd(4), 0);
        ckv("F D0 clears alarm 10-hour", rd(5), 0);
        ckv("F D0 clears alarm day of week", rd(6), 0);
        ckv("F D0 clears alarm 1-day", rd(7), 0);
        ckv("F D0 clears alarm 10-day", rd(8), 0);
        ckv("F D0 leaves 12/24 alone", rd(10), 1);
        wr(RESET, 0xC);
    }

    // ---- RAM ([DS] p. 5, 6: 26 x 4 bits, blocks 10 and 11) -----------------
    printf("tb_rp5c01: RAM\n");
    {
        for (unsigned i = 0; i < 13; i++) { bank(2, 0); wr(i, (i + 1) & 0xF); bank(3, 0); wr(i, (0xF - i) & 0xF); }
        unsigned bad2 = 0, bad3 = 0;
        for (unsigned i = 0; i < 13; i++) {
            bank(2, 0); bad2 |= (rd(i) != ((i + 1) & 0xF)) << i;
            bank(3, 0); bad3 |= (rd(i) != ((0xF - i) & 0xF)) << i;
        }
        ckv("block 10: 13 nibbles keep their own values", bad2, 0);
        ckv("block 11: 13 nibbles keep their own values", bad3, 0);
        bank(2, 0); wr(0, 0x6);
        bank(3, 0); ckv("a write to block 10 does not change block 11", rd(0), 0xF);
        bank(2, 0); wr(0, 0x1);
        bank(2, 0); ckv("MODE (address D) is the register, not RAM, in a RAM bank", rd(MODE), 0x2);
        bank(3, 0); ckv("MODE reads the same in block 11", rd(MODE), 0x3);
        bank(2, 0); wr(TEST, 0xA); ckv("the test register is not RAM in a RAM bank", rd(TEST), 0);
        wr(TEST, 0); wr(MODE, 0x2);
        // host port: the same 26 nibbles
        for (unsigned i = 0; i < 26; i++) { top->ram_a = i; top->ram_d = (i * 7 + 3) & 0xF; top->ram_we = 1; clk1(); }
        unsigned badh = 0;
        for (unsigned i = 0; i < 26; i++) { top->ram_a = i; top->eval(); badh |= (top->ram_q != ((i * 7 + 3) & 0xF)) << (i % 26); }
        ckv("host port reads back its 26 nibbles", badh, 0);
        unsigned badb = 0;
        for (unsigned i = 0; i < 13; i++) {
            bank(2, 0); badb |= (rd(i) != (((i) * 7 + 3) & 0xF)) << i;
            bank(3, 0); badb |= (rd(i) != (((i + 13) * 7 + 3) & 0xF)) << i;
        }
        ckv("host nibbles 0-12 are block 10, 13-25 block 11 on the bus", badb, 0);
        bank(3, 0); wr(5, 0x9);
        // the other registers are not RAM: writing them leaves the 26 nibbles alone
        bank(1, 0); for (unsigned i = 2; i <= 8; i++) wr(i, 0x1);
        bank(0, 0); for (unsigned i = 0; i <= 12; i++) wr(i, 0x0);
        bank(2, 0);
        unsigned bady = 0;
        for (unsigned i = 0; i < 13; i++) bady |= (rd(i) != (((i) * 7 + 3) & 0xF)) << i;
        ckv("writes to the alarm and time registers leave RAM block 10 alone", bady, 0);
        bank(3, 0);
        bady = 0;
        for (unsigned i = 0; i < 13; i++) bady |= (rd(i) != (i == 5 ? 0x9u : (((i + 13) * 7 + 3) & 0xF))) << i;
        ckv("... and RAM block 11", bady, 0);
        // and RAM writes do not reach the alarm registers
        bank(1, 0); wr(RESET, 0xD);
        bank(3, 0); for (unsigned i = 2; i <= 8; i++) wr(i, 0xF);
        bank(2, 0); for (unsigned i = 2; i <= 8; i++) wr(i, 0xF);
        bank(1, 0);
        unsigned bada = 0;
        for (unsigned i = 2; i <= 8; i++) bada |= rd(i);
        ckv("RAM writes leave the alarm registers alone", bada, 0);
        bank(3, 0); wr(5, 0x9);
        top->ram_a = 18; top->eval();
        ckv("a bus write to block 11 address 5 is host nibble 18", top->ram_q, 0x9);
        top->ram_a = 26; top->eval(); ckv("host nibble 26 does not exist: reads 0", top->ram_q, 0);
        // the battery keeps RAM across a power-on reset; the clock is cleared
        top->rst = 1; idle(2); top->rst = 0; idle(1);
        top->ram_a = 18; top->eval();
        ckv("RAM survives rst", top->ram_q, 0x9);
        ckv("rst puts MODE back to Timer EN, bank 0 (UNV)", rd(MODE), 0x8);
    }

    // ---- time and the rollovers ([DS] p. 1, 5) ------------------------------
    printf("tb_rp5c01: counting\n");
    {
        // [DS] p. 5: the clock registers are BCD counters; second, minute, hour...
        T a = {58, 12, 12, 3, 15, 6, 25};
        T b = a; b.s = 59;
        roll("one second", a, 1, b, 1);
        a = (T){59, 12, 12, 3, 15, 6, 25}; b = (T){0, 13, 12, 3, 15, 6, 25};
        roll("59 s -> next minute", a, 1, b);
        a = (T){59, 59, 12, 3, 15, 6, 25}; b = (T){0, 0, 13, 3, 15, 6, 25};
        roll("59:59 -> next hour", a, 1, b);
        a = (T){59, 58, 12, 3, 15, 6, 25}; b = (T){0, 59, 12, 3, 15, 6, 25};
        roll("58:59 -> 59:00, no hour carry", a, 1, b);
        a = (T){59, 59, 22, 3, 15, 6, 25}; b = (T){0, 0, 23, 3, 15, 6, 25};
        roll("22:59:59 -> 23:00:00, same day", a, 1, b);
        a = (T){59, 59, 23, 3, 15, 6, 25}; b = (T){0, 0, 0, 4, 16, 6, 25};
        roll("23:59:59 -> next day, week day +1", a, 1, b);
        a = (T){59, 59, 23, 6, 15, 6, 25}; b = (T){0, 0, 0, 0, 16, 6, 25};
        roll("week day 6 wraps to 0", a, 1, b);
        a = (T){59, 59, 9, 1, 9, 6, 25}; b = (T){0, 0, 10, 1, 9, 6, 25};
        roll("hour 9 -> 10 (BCD carry)", a, 1, b);
        a = (T){59, 59, 19, 1, 9, 6, 25}; b = (T){0, 0, 20, 1, 9, 6, 25};
        roll("hour 19 -> 20 (BCD carry)", a, 1, b);
        a = (T){59, 59, 23, 1, 9, 6, 25}; b = (T){0, 0, 0, 2, 10, 6, 25};
        roll("day 9 -> 10", a, 1, b);
        a = (T){59, 59, 23, 1, 19, 6, 25}; b = (T){0, 0, 0, 2, 20, 6, 25};
        roll("day 19 -> 20", a, 1, b);
        a = (T){59, 59, 23, 1, 29, 6, 25}; b = (T){0, 0, 0, 2, 30, 6, 25};
        roll("day 29 -> 30 in a 30-day month's neighbour (June 29)", a, 1, b);
        a = (T){59, 59, 23, 5, 30, 6, 25}; b = (T){0, 0, 0, 6, 1, 7, 25};
        roll("June 30 -> July 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 1, 25}; b = (T){0, 0, 0, 6, 1, 2, 25};
        roll("Jan 31 -> Feb 1", a, 1, b);
        {
            unsigned m31[] = {1, 3, 5, 7, 8, 10, 12};
            for (unsigned m : m31) {
                char n[60];
                snprintf(n, sizeof n, "month %u: day 30 -> day 31", m);
                a = (T){59, 59, 23, 2, 30, m, 25}; b = (T){0, 0, 0, 3, 31, m, 25};
                roll(n, a, 1, b);
            }
        }
        a = (T){59, 59, 23, 5, 31, 3, 25}; b = (T){0, 0, 0, 6, 1, 4, 25};
        roll("Mar 31 -> Apr 1", a, 1, b);
        a = (T){59, 59, 23, 5, 30, 4, 25}; b = (T){0, 0, 0, 6, 1, 5, 25};
        roll("Apr 30 -> May 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 5, 25}; b = (T){0, 0, 0, 6, 1, 6, 25};
        roll("May 31 -> Jun 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 7, 25}; b = (T){0, 0, 0, 6, 1, 8, 25};
        roll("Jul 31 -> Aug 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 8, 25}; b = (T){0, 0, 0, 6, 1, 9, 25};
        roll("Aug 31 -> Sep 1", a, 1, b);
        a = (T){59, 59, 23, 5, 30, 9, 25}; b = (T){0, 0, 0, 6, 1, 10, 25};
        roll("Sep 30 -> Oct 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 10, 25}; b = (T){0, 0, 0, 6, 1, 11, 25};
        roll("Oct 31 -> Nov 1", a, 1, b);
        a = (T){59, 59, 23, 5, 30, 11, 25}; b = (T){0, 0, 0, 6, 1, 12, 25};
        roll("Nov 30 -> Dec 1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 12, 25}; b = (T){0, 0, 0, 6, 1, 1, 26};
        roll("Dec 31 -> Jan 1, year +1", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 12, 99}; b = (T){0, 0, 0, 6, 1, 1, 0};
        roll("Dec 31 1999 -> Jan 1 00", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 12, 9}; b = (T){0, 0, 0, 6, 1, 1, 10};
        roll("year 09 -> 10", a, 1, b);
        a = (T){59, 59, 23, 5, 31, 12, 98}; b = (T){0, 0, 0, 6, 1, 1, 99};
        roll("year 98 -> 99", a, 1, b);
        // Leap year counter ([DS] p. 6): 0 is a leap year
        a = (T){59, 59, 23, 1, 28, 2, 24}; b = (T){0, 0, 0, 2, 29, 2, 24};
        roll("Feb 28 -> Feb 29 with the counter at 0", a, 0, b);
        a = (T){59, 59, 23, 2, 29, 2, 24}; b = (T){0, 0, 0, 3, 1, 3, 24};
        roll("Feb 29 -> Mar 1 with the counter at 0", a, 0, b);
        for (unsigned lc = 1; lc < 4; lc++) {
            char n[80];
            a = (T){59, 59, 23, 1, 28, 2, 25}; b = (T){0, 0, 0, 2, 1, 3, 25};
            snprintf(n, sizeof n, "Feb 28 -> Mar 1 with the counter at %u", lc);
            roll(n, a, lc, b);
        }
        // the counter steps with the year ([DS] p. 6: 00, 01, 10, 11, 00)
        bank(1); wr(11, 2); wr(10, 1);
        put_t((T){59, 59, 23, 1, 31, 12, 20});
        secs(1);
        bank(1); ckv("leap counter 2 -> 3 at the year carry", rd(11), 3);
        put_t((T){59, 59, 23, 1, 31, 12, 21});
        secs(1);
        bank(1); ckv("leap counter 3 -> 0 at the year carry", rd(11), 0);
        put_t((T){59, 59, 23, 1, 31, 12, 22});
        secs(1);
        bank(1); ckv("leap counter 0 -> 1 at the year carry", rd(11), 1);
        put_t((T){59, 59, 23, 1, 30, 11, 22});
        secs(1);
        bank(1); ckv("leap counter is not stepped by a month carry", rd(11), 1);
        // UNV: a day the month lacks goes to the 1st of the next month at the carry
        bank(1); wr(11, 1);
        a = (T){59, 59, 23, 1, 30, 2, 25}; b = (T){0, 0, 0, 2, 1, 3, 25};
        roll("UNV: Feb 30 -> Mar 1 at the day carry", a, 1, b);
        a = (T){59, 59, 23, 1, 31, 11, 25}; b = (T){0, 0, 0, 2, 1, 12, 25};
        roll("UNV: Nov 31 -> Dec 1 at the day carry", a, 1, b);
        // several seconds in a row, each one a step
        a = (T){57, 59, 23, 6, 31, 12, 25}; b = (T){1, 0, 0, 0, 1, 1, 26};
        roll("four seconds across a year end", a, 1, b, 4);
        // a second takes exactly 32768 periods
        bank(1); wr(11, 1); put_t((T){10, 0, 0, 1, 1, 1, 25});
        osc(SECOND - 1);
        ckv("a second has not passed after 32767 periods", get_t().s, 10);
        osc(1);
        ckv("a second has passed after 32768 periods", get_t().s, 11);
        osc(SECOND - 1);
        ckv("and the next one takes 32768 too", get_t().s, 11);
        osc(1);
        ckv("... passes on the 32768th", get_t().s, 12);
    }

    // ---- 12/24 hour ([DS] p. 6) -------------------------------------------
    printf("tb_rp5c01: 12 and 24 hour\n");
    {
        auto hr = [&]() { bank(0); return rd(H1) + 10 * (rd(H10) & 1) + 100 * (rd(H10) >> 1); };
        // 12-hour: D0 = 0; h10 D1 = 1 is p.m.
        bank(1); wr(10, 0);
        ckv("12/24 select reads 0: 12-hour", rd(10), 0);
        put_t((T){58, 59, 11, 1, 10, 6, 25});          // written in 24-hour digits ...
        // ... but in the 12-hour mode: write digits directly, 11:59:58 a.m.
        bank(0); wr(H1, 1); wr(H10, 1); wr(MI1, 9); wr(MI10, 5); wr(S1, 8); wr(S10, 5);
        divreset();
        ckv("12-hour a.m.: h10 reads 1 (11), D1 clear", rd(H10), 1);
        secs(2);
        bank(0);
        ckv("11:59:59 a.m. +2 s: hour 12, ones", rd(H1), 2);
        ckv("... h10 D0 = 1 (12) and D1 = 1: p.m.", rd(H10), 3);
        ckv("... minute 00", rd(MI1) + 10 * rd(MI10), 0);
        ckv("... the day did not change", rd(D1) + 10 * rd(D10), 10);
        bank(0); wr(S1, 9); wr(S10, 5); wr(MI1, 9); wr(MI10, 5); divreset();   // 12:59:59 p.m.
        secs(1);
        ckv("12:59:59 p.m. -> 1:00:00 p.m.: ones", rd(H1), 1);
        ckv("... h10 D1 (p.m.) stays, D0 clear", rd(H10), 2);
        bank(0); wr(H1, 1); wr(H10, 3); wr(S1, 9); wr(S10, 5); wr(MI1, 9); wr(MI10, 5); divreset();
        secs(1);
        ckv("11:59:59 p.m. -> 12:00:00 a.m.: ones 2", rd(H1), 2);
        ckv("... h10 reads 1 (12), a.m.", rd(H10), 1);
        ckv("... and the day carried (10 -> 11)", rd(D1) + 10 * rd(D10), 11);
        ckv("... and the week day too (1 -> 2)", rd(WK), 2);
        // 24-hour: set to 24-hour mode, hour 23 reads as digits 2 and 3
        bank(1); wr(10, 1);
        put_t((T){0, 0, 23, 1, 10, 6, 25});
        bank(0); ckv("24-hour: 23 reads ones 3", rd(H1), 3);
        ckv("24-hour: 23 reads h10 2 (both bits are digits)", rd(H10), 2);
        (void)hr;
        // switching the mode converts nothing (UNV)
        bank(1); wr(10, 0);
        bank(0); ckv("UNV: 24 -> 12 hour leaves the digits (ones)", rd(H1), 3);
        ckv("UNV: ... h10 reads D0 of the digit, D1 is the p.m. flag (0)", rd(H10), 0);
        bank(1); wr(10, 1);
    }

    // ---- Timer EN ([DS] p. 6) ---------------------------------------------
    printf("tb_rp5c01: Timer EN and the divider\n");
    {
        bank(1); wr(11, 1); wr(10, 1);
        put_t((T){20, 0, 1, 1, 1, 1, 25});
        wr(MODE, 0x0); g_en = 0;                // Timer EN = 0
        secs(3);
        ckv("Timer EN 0: the seconds do not count", get_t().s, 20);
        g_en = 8; wr(MODE, 0x8);
        osc(1);
        ckv("Timer EN 0 -> 1: one held carry is applied", get_t().s, 21);
        secs(1);
        ckv("... and counting goes on", get_t().s, 22);
        // a stop shorter than a second costs nothing ([DS] p. 6 note)
        put_t((T){30, 0, 1, 1, 1, 1, 25});
        osc(20000);
        wr(MODE, 0x0); osc(5000); wr(MODE, 0x8);
        osc(SECOND - 25000 - 1);
        ckv("a short stop: no step one period early", get_t().s, 30);
        osc(1);
        ckv("a short stop: the second ends on time", get_t().s, 31);
        // the divider reset ([DS] p. 6: F D1)
        osc(20000);
        divreset();
        osc(SECOND - 1);
        ckv("divider reset: a whole second restarts (32767: no step)", get_t().s, 31);
        osc(1);
        ckv("divider reset: ... and steps at 32768", get_t().s, 32);
        wr(RESET, 0xE);
        secs(2);
        ckv("UNV: F D1 held at 1 keeps the divider reset", get_t().s, 32);
        wr(RESET, 0xC);
        secs(1);
        ckv("... released: counting again", get_t().s, 33);
        // a held-over carry is not lost when the reset is in
        wr(MODE, 0x0); secs(2); wr(RESET, 0xE); wr(MODE, 0x8); idle(4); wr(RESET, 0xC);
        ckv("a divider reset drops the held carry", get_t().s, 33);
    }

    // ---- alarm ([DS] p. 1, 6) ----------------------------------------------
    printf("tb_rp5c01: alarm\n");
    {
        auto set_alarm = [&](unsigned mi, unsigned h, unsigned w, unsigned d) {
            bank(1, 0);
            wr(2, mi % 10); wr(3, mi / 10); wr(4, h % 10); wr(5, h / 10);
            wr(6, w); wr(7, d % 10); wr(8, d / 10);
            wr(10, 1);
        };
        auto go = [&](T t, unsigned mode) {
            bank(1, 0); wr(11, 1);
            put_t(t);
            wr(MODE, mode);
        };
        set_alarm(30, 8, 2, 14);
        go((T){58, 29, 8, 2, 14, 6, 25}, 0x8);        // Alarm EN = 0
        osc(3 * SECOND);
        ckv("Alarm EN 0: no alarm", top->alarm_pull, 0);
        go((T){58, 29, 8, 2, 14, 6, 25}, 0xC);        // Alarm EN = 1
        ckv("before the minute: no alarm", top->alarm_pull, 0);
        secs(1);
        ckv("one second before: no alarm", top->alarm_pull, 0);
        secs(1);
        ckv("08:30 on the right day: ALARM pulls low", top->alarm_pull, 1);
        secs(30);
        ckv("... and stays there (UNV: the whole minute)", top->alarm_pull, 1);
        secs(30);
        ckv("08:31: released", top->alarm_pull, 0);
        wr(MODE, 0x8);
        go((T){59, 29, 8, 2, 14, 6, 25}, 0x8);
        secs(2);
        ckv("a match with Alarm EN 0: the pin stays high", top->alarm_pull, 0);
        wr(MODE, 0xC);
        ckv("... Alarm EN set during the match pulls it", top->alarm_pull, 1);
        // every field takes part ([DS] p. 5: minute, hour, day of week, day)
        struct { unsigned mi, h, w, d; const char *n; } mm[] = {
            {31, 8, 2, 14, "minute"}, {30, 9, 2, 14, "hour"}, {30, 8, 3, 14, "day of week"}, {30, 8, 2, 15, "day"},
            {30, 8, 6, 14, "day of week (bit 2)"}, {40, 8, 2, 14, "10-minute"}, {30, 18, 2, 14, "10-hour"}, {30, 8, 2, 24, "10-day"}, {32, 8, 2, 14, "1-minute"},
        };
        for (auto &m : mm) {
            char n[80];
            set_alarm(m.mi, m.h, m.w, m.d);
            go((T){59, 29, 8, 2, 14, 6, 25}, 0xC);
            secs(2);
            snprintf(n, sizeof n, "alarm %s differs: no alarm", m.n);
            ckv(n, top->alarm_pull, 0);
        }
        // F D0 clears the alarm registers: 00:00 day 0, never on a real day
        set_alarm(30, 8, 2, 14);
        wr(RESET, 0xD); wr(RESET, 0xC);
        go((T){59, 29, 8, 2, 14, 6, 25}, 0xC);
        secs(2);
        ckv("alarm registers reset: no alarm", top->alarm_pull, 0);
        // the alarm hour follows the 12/24 mode: 12-hour p.m.
        set_alarm(15, 13, 4, 3);
        go((T){59, 14, 13, 4, 3, 6, 25}, 0xC);
        secs(1);
        ckv("24-hour alarm 13:15 matches 13:15", top->alarm_pull, 1);
        bank(1, 0); wr(10, 0);              // 12-hour counting
        bank(0, 0); wr(H1, 1); wr(H10, 2);  // 1 p.m., digits as written
        bank(1, 0); wr(4, 1); wr(5, 2);     // alarm 1 p.m.
        wr(2, 5); wr(3, 1); wr(6, 4); wr(7, 3); wr(8, 0);
        bank(0, 0); wr(MI1, 4); wr(MI10, 1); wr(S1, 9); wr(S10, 5); divreset();
        bank(0, 0); wr(MODE, 0xC);
        secs(1);
        ckv("12-hour alarm 1:15 p.m. matches (the p.m. bit is compared)", top->alarm_pull, 1);
        bank(1, 4); wr(5, 0);               // alarm 1 a.m.
        bank(0, 0); wr(MODE, 0xC);
        ckv("12-hour alarm 1:15 a.m. does not match 1:15 p.m.", top->alarm_pull, 0);
        bank(1, 0); wr(10, 1);
    }

    // ---- 16 Hz and 1 Hz outputs ([DS] p. 6, 7) -----------------------------
    printf("tb_rp5c01: ALARM pin clocks\n");
    {
        auto edges = [&](long periods) {
            int n = 0; unsigned prev = top->alarm_pull;
            top->osc_en = 1;
            for (long i = 0; i < periods; i++) {
                clk1();
                if (top->alarm_pull && !prev) n++;
                prev = top->alarm_pull;
            }
            top->osc_en = 0;
            return n;
        };
        wr(RESET, 0xD); wr(MODE, 0x8);         // alarm registers cleared, Alarm EN off
        wr(RESET, 0xC);
        ckv("F D3 D2 = 1: no clock on ALARM", edges(2 * SECOND), 0);
        divreset();
        divreset(); wr(RESET, 0x8);     // D2 = 0: 16 Hz
        ckv("F D2 = 0: 16 Hz, 16 pulses a second", edges(SECOND), 16);
        divreset(); wr(RESET, 0x4);     // D3 = 0: 1 Hz
        ckv("F D3 = 0: 1 Hz, one pulse a second", edges(3 * SECOND), 3);
        divreset(); wr(RESET, 0x0);     // both
        // UNV duty: the 1 Hz output is low for the second half of each second, whose
        // start meets the end of a 16 Hz pulse and swallows the 8 pulses inside it
        ckv("UNV: both on, wired together: 8 low-going edges a second", edges(SECOND), 8);
        wr(MODE, 0xC);      // Alarm EN does not stop them
        divreset(); wr(RESET, 0x8);
        ckv("Alarm EN set: the 16 Hz is not affected", edges(SECOND), 16);
        wr(MODE, 0x8);
        wr(RESET, 0xC);
        ckv("clocks off again", edges(SECOND), 0);
    }

    // ---- ADJ ([DS] p. 2) -----------------------------------------------------
    printf("tb_rp5c01: ADJ\n");
    {
        auto pulse = [&]() { top->adj = 1; idle(6); top->adj = 0; idle(6); };
        bank(1, 0); wr(10, 1);
        put_t((T){29, 10, 5, 1, 1, 1, 25});
        pulse();
        T t = get_t();
        ckv("ADJ at 29 s: seconds to 00", t.s, 0);
        ckv("ADJ at 29 s: minute unchanged", t.mi, 10);
        put_t((T){30, 10, 5, 1, 1, 1, 25});
        pulse();
        t = get_t();
        ckv("ADJ at 30 s: seconds to 00", t.s, 0);
        ckv("ADJ at 30 s: minute +1", t.mi, 11);
        put_t((T){59, 10, 5, 1, 1, 1, 25});
        pulse();
        t = get_t();
        ckv("ADJ at 59 s: seconds to 00, minute +1", t.s * 100 + t.mi, 11);
        put_t((T){45, 59, 23, 1, 31, 12, 25});
        pulse();
        t = get_t();
        ckv("ADJ carry ripples: 23:59:45 -> 00:00:00", t.h * 10000 + t.mi * 100 + t.s, 0);
        ckv("... into the day", t.d, 1);
        ckv("... into the year", t.y, 26);
        put_t((T){0, 10, 5, 1, 1, 1, 25});
        pulse();
        t = get_t();
        ckv("ADJ at 00 s: nothing moves", t.mi, 10);
        // UNV: edge triggered, so a pin held high adjusts once
        put_t((T){40, 10, 5, 1, 1, 1, 25});
        top->adj = 1; idle(6);
        secs(3);
        t = get_t();
        top->adj = 0;
        ckv("UNV: ADJ held high acts once (time runs on from 00)", t.s, 3);
        ckv("UNV: ... one minute added", t.mi, 11);
        // ADJ while the timer is stopped still adjusts (a pin, not a counter step)
        wr(MODE, 0x0);
        put_t((T){40, 10, 5, 1, 1, 1, 25});
        pulse();
        wr(MODE, 0x8);
        ckv("ADJ works with Timer EN 0 (UNV)", get_t().mi, 11);
    }

    // ---- host port: time ----------------------------------------------------
    printf("tb_rp5c01: host port\n");
    {
        bank(1, 0); wr(10, 1); wr(11, 1);
        top->pre_sec = 0x45; top->pre_min = 0x32; top->pre_hour = 0x17; top->pre_dow = 4;
        top->pre_day = 0x28; top->pre_mon = 0x02; top->pre_year = 0x24; top->pre_leap = 2;
        osc(12345);                                    // the divider is not at a second
        top->pre_load = 1; clk1(); idle(1);
        ckv("preset: t_sec", top->t_sec, 0x45);
        ckv("preset: t_min", top->t_min, 0x32);
        ckv("preset: t_hour", top->t_hour, 0x17);
        ckv("preset: t_dow", top->t_dow, 4);
        ckv("preset: t_day", top->t_day, 0x28);
        ckv("preset: t_mon", top->t_mon, 0x02);
        ckv("preset: t_year", top->t_year, 0x24);
        ckv("preset: t_leap", top->t_leap, 2);
        T t = get_t();
        ckv("preset: bus reads the seconds", t.s, 45);
        ckv("preset: bus reads the hour (24-hour)", t.h, 17);
        ckv("preset: bus reads the year", t.y, 24);
        bank(1, 0); ckv("preset: the leap counter on the bus", rd(11), 2);
        osc(SECOND - 1);
        ckv("preset restarts the divider: no step at 32767", get_t().s, 45);
        osc(1);
        ckv("preset: the clock runs on from it (a whole second after)", get_t().s, 46);
        // a carry held by Timer EN = 0 is dropped by a preset
        wr(MODE, 0x0); osc(SECOND + 100);
        top->pre_sec = 0x20; top->pre_load = 1; clk1(); idle(1);
        wr(MODE, 0x8); idle(4);
        ckv("preset drops a carry held by Timer EN = 0", get_t().s, 20);
        bank(1, 0); wr(2, 0x7); wr(3, 0x2);
        top->pre_load = 1; clk1(); idle(1);
        ckv("preset leaves the alarm registers alone", rd(2) + 16 * rd(3), 0x27);
        // in the 12-hour mode the preset's 24-hour hour is converted
        bank(1, 0); wr(10, 0);
        top->pre_hour = 0x15; top->pre_load = 1; clk1(); idle(1);
        bank(0, 8);
        ckv("12-hour: preset 15:xx reads 3 in the ones", rd(H1), 3);
        ckv("12-hour: ... with the p.m. bit", rd(H10), 2);
        ckv("12-hour: t_hour still gives 24-hour BCD", top->t_hour, 0x15);
        top->pre_hour = 0x00; top->pre_load = 1; clk1(); idle(1);
        ckv("12-hour: preset 00:xx is 12 a.m.: ones", rd(H1), 2);
        ckv("12-hour: ... h10 reads 1, no p.m.", rd(H10), 1);
        ckv("12-hour: t_hour gives 00", top->t_hour, 0x00);
        top->pre_hour = 0x12; top->pre_load = 1; clk1(); idle(1);
        ckv("12-hour: preset 12:xx is 12 p.m.: h10", rd(H10), 3);
        bank(1, 0); wr(10, 1);
        top->pre_hour = 0x17; top->pre_load = 1; clk1(); idle(1);
        bank(1, 0); wr(10, 0);
        bank(0, 8); ckv("UNV: preset 17:xx in the 24-hour mode, then 12-hour: digits kept, no PM", rd(H10), 1);
        bank(1, 0); wr(10, 1);
    }

    printf("tb_rp5c01: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
