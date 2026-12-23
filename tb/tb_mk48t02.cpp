// tb_mk48t02.cpp - the MK48T02 core: SRAM, clock registers, calendar,
// calibration, frequency test, stop bit, power-fail and the BOK flag.
//
//     make check-mk48t02      (tb_mk48t08.cpp includes this file with
//                              MK48T08 defined: make check-mk48t08)
//
// Every expectation is derived from the documents, cited where used:
//   [DS88] SGS-Thomson MK48T02/12(B) data sheet, June 1988 (14 pp.)
//   [AN89] SGS-Thomson Zero Power application notes, Feb 1989 (pages of
//          mk48t02_appnotes_sgs-thomson_1989.pdf)
//   [T08]  SGS-Thomson MK48T08(B) data sheet, June 1988
// One oscillator period is one `osc_en` clock.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmk48t02.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

#ifdef MK48T08
static const unsigned TOP = 0x1ff8;   // [T08] p. 7 Figure 6: 1FF8..1FFF
static const unsigned SIZE = 0x2000;
static const int CALC = 256;          // [T08] p. 8: "256 oscillator cycles"
static const bool KS = false;         // [T08] Figure 6: hours bit 7 is X
static const char *NAME = "tb_mk48t08";
#else
static const unsigned TOP = 0x7f8;    // [DS88] p. 5 Figure 5: 7F8..7FF
static const unsigned SIZE = 0x800;
static const int CALC = 128;          // [DS88] p. 5: "128 oscillator cycles"
static const bool KS = true;          // [DS88] Figure 5: KS is hours bit 7
static const char *NAME = "tb_mk48t02";
#endif
enum { CTRL = 0, SEC, MIN, HOUR, DAY, DATE, MONTH, YEAR };
static const unsigned W = 0x80, R = 0x40, S = 0x20;  // [DS88] Figure 5
static const long SECOND = 32768;                    // [DS88] p. 5

static Vmk48t02 *top;
static int fails, checks;
static long nclk;

static void ckv(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        nclk++;
        top->wr = 0; top->osc_en = 0;
    }
    top->eval();
}
// n oscillator periods, one core clock each
static void tick(long n) {
    top->osc_en = 1;
    for (long i = 0; i < n; i++) {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        nclk++;
    }
    top->osc_en = 0; top->eval();
}
static void wr(unsigned a, uint8_t d) {
    top->addr = a; top->din = d; top->cs = 1; top->we = 1; top->wr = 1;
    clk();
    top->cs = 0; top->we = 0; top->eval();
}
static uint8_t rd(unsigned a) {
    top->addr = a; clk();          // the read is synchronous
    return top->dout;
}
static uint8_t rg(int r) { return rd(TOP + r); }
static void wg(int r, uint8_t d) { wr(TOP + r, d); }

// Set the clock the data sheet's way ([DS88] p. 5, "Setting the Clock"):
// W = 1, load the registers, W = 0. `ctl` is the rest of the control
// byte (calibration), kept across.
static void set_time(uint8_t sec, uint8_t min, uint8_t hour, uint8_t day,
                     uint8_t date, uint8_t month, uint8_t year, uint8_t ctl = 0) {
    wg(CTRL, W | ctl);
    wg(SEC, sec); wg(MIN, min); wg(HOUR, hour); wg(DAY, day);
    wg(DATE, date); wg(MONTH, month); wg(YEAR, year);
    wg(CTRL, ctl);
}
// ticks until the seconds register changes (it is dumped once a second)
static long next_dump(long cap = 3 * SECOND) {
    top->addr = TOP + SEC; clk();
    uint8_t v = top->dout;
    long t = 0;
    top->osc_en = 1;               // held: one period per core clock
    while (t < cap) {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        nclk++; t++;
        if (top->dout != v) break;
    }
    top->osc_en = 0; top->eval();
    return t < cap ? t : -1;
}
struct Tm { unsigned sec, min, hour, day, date, month, year; };
static Tm get() {
    Tm t;
    t.sec = rg(SEC); t.min = rg(MIN); t.hour = rg(HOUR); t.day = rg(DAY);
    t.date = rg(DATE); t.month = rg(MONTH); t.year = rg(YEAR);
    return t;
}
static unsigned long packd(const Tm &t) {   // date, month, year, day
    return ((unsigned long)t.date << 24) | (t.month << 16) | (t.year << 8) | t.day;
}
static unsigned long packt(const Tm &t) {
    return ((unsigned long)t.hour << 16) | (t.min << 8) | t.sec;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmk48t02;
    top->vcc_ok = 1; top->bat_ok = 1;
    top->rst = 1; clk(4); top->rst = 0; clk(2);
    char msg[200];

    printf("%s: SRAM below the clock\n", NAME);
    wr(0x000, 0x11); wr(0x001, 0x22); wr(SIZE / 2, 0x33); wr(TOP - 1, 0x44);
    ckv("byte 0", rd(0x000), 0x11);
    ckv("byte 1", rd(0x001), 0x22);
    ckv("the top address bit is decoded (half way up)", rd(SIZE / 2), 0x33);
    ckv("the last RAM byte, just below the control register", rd(TOP - 1), 0x44);
    for (unsigned b = 0; b < 11 + (SIZE == 0x2000 ? 2 : 0); b++) wr(1u << b, 0xa0 + b);
    bool alias = false;
    for (unsigned b = 0; b < 11 + (SIZE == 0x2000 ? 2 : 0); b++)
        if (rd(1u << b) != 0xa0 + b) alias = true;
    ckv("every address line decoded (a byte at each power of two)", alias, 0);
    // the eight bytes half way down are RAM: the clock decode uses every
    // address line above A2
    for (unsigned i = 0; i < 8; i++) wr(TOP - SIZE / 2 + i, 0xc0 | i);
    unsigned bad = 0;
    for (unsigned i = 0; i < 8; i++) bad |= (rd(TOP - SIZE / 2 + i) != (0xc0 | i)) << i;
    ckv("the eight bytes at TOP - SIZE/2 are RAM", bad, 0);
    ckv("RAM writes leave the control register alone", rg(CTRL), 0x00);
    ckv("and the seconds register", rg(SEC), 0x00);
#ifdef MK48T08
    // 0x7F8 is the MK48T02's control register and plain RAM here
    wr(0x7f8, W); wr(0x7f9, 0x80);
    ckv("MK48T08: $7F8 is RAM, not the clock", rd(0x7f8), W);
    ckv("MK48T08: writing W at $7F8 did not halt the clock", rg(CTRL), 0x00);
#endif

    printf("read drive (truth table, [DS88] p. 1)\n");
    top->cs = 1; top->oe = 1; top->we = 0; top->eval();
    ckv("E low, G low, W high: driven", top->dout_oe, 1);
    top->oe = 0; top->eval();
    ckv("G high: high-Z", top->dout_oe, 0);
    top->oe = 1; top->we = 1; top->eval();
    ckv("W low: high-Z (a write)", top->dout_oe, 0);
    top->we = 0; top->cs = 0; top->eval();
    ckv("E high: high-Z", top->dout_oe, 0);
    top->cs = 1; top->vcc_ok = 0; top->eval();
    ckv("below VPFD: high-Z whatever the pins", top->dout_oe, 0);
    top->vcc_ok = 1; top->cs = 0; top->oe = 0; top->eval();

    printf("setting the clock ([DS88] p. 5)\n");
    set_time(0x58, 0x59, 0x23, 0x07, 0x31, 0x12, 0x99);
    Tm t = get();
    ckv("the registers hold what was written", packt(t), 0x235958);
    ckv("and the date", packd(t), 0x31129907);
    // the divider restarts at zero as W is released ([AN89] p. 8), so
    // the first second ends exactly 32768 periods later
    tick(SECOND - 1);
    ckv("one period short of a second: no update yet", rg(SEC), 0x58);
    tick(1);
    ckv("32768 periods after W was released: 59", rg(SEC), 0x59);
    tick(SECOND);
    t = get();
    ckv("23:59:59 -> 00:00:00", packt(t), 0x000000);
    ckv("31 Dec 99, day 7 -> 1 Jan 00, day 1", packd(t), 0x01010001);
    ckv("the next second is 32768 periods", next_dump(), SECOND);

    printf("Read bit: halts the registers, not the clock ([DS88] p. 5)\n");
    set_time(0x05, 0x10, 0x08, 0x02, 0x14, 0x03, 0x88);
    tick(SECOND);
    ckv("running: 08:10:06", packt(get()), 0x081006);
    wg(CTRL, R);
    tick(3 * SECOND);
    ckv("R set for three seconds: still 06", rg(SEC), 0x06);
    ckv("the control register reads R", rg(CTRL), R);
    wg(CTRL, 0);
    // "When the READ bit is reset to 0, the registers are updated within
    // a second": here at once when an update was missed (UNVERIFIED; the
    // docs reason is 167Bugs clock measurement)
    ckv("R cleared after three seconds: updated within a second (at once)", rg(SEC), 0x09);
    tick(SECOND);
    ckv("the count went on while halted: 06 + 3 + 1 = 10", rg(SEC), 0x10);
    wg(CTRL, R);
    wg(CTRL, 0);
    ckv("R set and cleared within a second: nothing missed, nothing changes", rg(SEC), 0x10);

    printf("Write bit: halts, then loads the counters ([DS88] p. 5)\n");
    wg(CTRL, W);
    tick(2 * SECOND + 100);
    ckv("W set: the registers do not move", rg(SEC), 0x10);
    wg(CTRL, 0);
    tick(SECOND);
    ckv("W released with nothing written: the halted time is loaded", rg(SEC), 0x11);
    ckv("minutes kept", rg(MIN), 0x10);

    printf("control register ([DS88] p. 5, [AN89] p. 8)\n");
    wg(CTRL, 0x15);
    tick(SECOND);
    ckv("calibration bits are RAM, not refreshed by an update", rg(CTRL), 0x15);
    wg(CTRL, 0x00);

    printf("BCD counting and carries ([DS88] p. 5 Figure 5)\n");
    struct { Tm in; unsigned long t, d; const char *w; } cs[] = {
        {{0x09, 0x00, 0x00, 1, 0x01, 0x01, 0x00}, 0x000010, 0x01010001, "seconds 09 -> 10"},
        {{0x59, 0x19, 0x00, 1, 0x01, 0x01, 0x00}, 0x002000, 0x01010001, "minutes 19 -> 20"},
        {{0x59, 0x59, 0x09, 1, 0x01, 0x01, 0x00}, 0x100000, 0x01010001, "hours 09 -> 10"},
        {{0x59, 0x59, 0x19, 1, 0x01, 0x01, 0x00}, 0x200000, 0x01010001, "hours 19 -> 20"},
        {{0x59, 0x59, 0x23, 3, 0x09, 0x01, 0x00}, 0x000000, 0x10010004, "date 09 -> 10, day 3 -> 4"},
        {{0x59, 0x59, 0x23, 6, 0x19, 0x01, 0x00}, 0x000000, 0x20010007, "date 19 -> 20, day 6 -> 7"},
        {{0x59, 0x59, 0x23, 7, 0x29, 0x01, 0x00}, 0x000000, 0x30010001, "date 29 -> 30, day 7 -> 1"},
        {{0x59, 0x59, 0x23, 2, 0x30, 0x09, 0x45}, 0x000000, 0x01104503, "30 Sep -> 1 Oct"},
        {{0x59, 0x59, 0x23, 2, 0x31, 0x12, 0x09}, 0x000000, 0x01011003, "year 09 -> 10"},
        {{0x59, 0x59, 0x23, 2, 0x31, 0x12, 0x79}, 0x000000, 0x01018003, "year 79 -> 80"},
        {{0x59, 0x59, 0x22, 2, 0x31, 0x12, 0x79}, 0x230000, 0x31127902, "22 -> 23 is not a day"},
        {{0x58, 0x59, 0x23, 2, 0x31, 0x12, 0x79}, 0x235959, 0x31127902, "58 -> 59 is not a minute"},
        {{0x59, 0x58, 0x23, 2, 0x31, 0x12, 0x79}, 0x235900, 0x31127902, "minute 58 -> 59 is not an hour"},
    };
    for (auto &c : cs) {
        set_time(c.in.sec, c.in.min, c.in.hour, c.in.day, c.in.date, c.in.month, c.in.year);
        tick(SECOND);
        t = get();
        snprintf(msg, sizeof msg, "%s: time", c.w);
        ckv(msg, packt(t), c.t);
        snprintf(msg, sizeof msg, "%s: date", c.w);
        ckv(msg, packd(t), c.d);
    }

    printf("month lengths and leap years ([DS88] p. 2: 28, 29, 30, 31)\n");
    // 31: Jan Mar May Jul Aug Oct Dec; 30: Apr Jun Sep Nov
    static const unsigned mlen[13] = {0, 0x31, 0, 0x31, 0x30, 0x31, 0x30, 0x31,
                                      0x31, 0x30, 0x31, 0x30, 0x31};
    for (unsigned m = 1; m <= 12; m++) {
        if (m == 2) continue;
        unsigned mb = m < 10 ? m : m + 6;       // BCD
        unsigned nb = m == 9 ? 0x10 : m == 12 ? 1 : m + 1 < 10 ? m + 1 : m + 7;
        set_time(0x59, 0x59, 0x23, 1, mlen[m] - 1, mb, 0x50);
        tick(SECOND);
        snprintf(msg, sizeof msg, "month %02x: the day before the last is not the end", mb);
        ckv(msg, rg(DATE), mlen[m]);
        set_time(0x59, 0x59, 0x23, 1, mlen[m], mb, 0x50);
        tick(SECOND);
        snprintf(msg, sizeof msg, "month %02x has %02x days", mb, mlen[m]);
        ckv(msg, (rg(DATE) << 8) | rg(MONTH), (0x01u << 8) | nb);
    }
    // leap years: a two-digit year divisible by four (00 included)
    static const unsigned yrs[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x10, 0x12,
                                   0x14, 0x16, 0x18, 0x26, 0x30, 0x88, 0x96, 0x98, 0x99};
    for (unsigned y : yrs) {
        unsigned bin = (y >> 4) * 10 + (y & 15);
        bool leap = bin % 4 == 0;
        set_time(0x59, 0x59, 0x23, 1, 0x28, 0x02, y);
        tick(SECOND);
        snprintf(msg, sizeof msg, "28 Feb %02x -> %s", y, leap ? "29 Feb" : "1 Mar");
        ckv(msg, (rg(DATE) << 8) | rg(MONTH), leap ? 0x2902 : 0x0103);
        if (leap) {
            set_time(0x59, 0x59, 0x23, 1, 0x29, 0x02, y);
            tick(SECOND);
            snprintf(msg, sizeof msg, "29 Feb %02x -> 1 Mar", y);
            ckv(msg, (rg(DATE) << 8) | rg(MONTH), 0x0103);
        }
    }

    printf("stop bit ([DS88] p. 7)\n");
    set_time(0x80 | 0x30, 0x00, 0x12, 1, 0x01, 0x01, 0x00);
    tick(3 * SECOND);
    ckv("ST = 1: the oscillator is stopped, nothing advances", rg(SEC), 0xb0);
    wg(CTRL, W); wg(SEC, 0x30); wg(CTRL, 0);
    tick(SECOND - 1);
    ckv("ST cleared: a whole second from W released", rg(SEC), 0x30);
    tick(1);
    ckv("then counting again, ST reads 0", rg(SEC), 0x31);
    wg(CTRL, W); wg(SEC, 0x80 | 0x31); wg(CTRL, 0);
    tick(SECOND / 2);
    ckv("stopped half way through a second", rg(SEC), 0xb1);
    wg(CTRL, W); wg(SEC, 0x31); wg(CTRL, 0);
    ckv("restart: the next second is whole", next_dump(), SECOND);

    printf("kick start ([DS88] p. 7, Figure 5)\n");
    wg(CTRL, W); wg(HOUR, 0x80 | 0x12); wg(CTRL, 0);
    tick(SECOND);
    snprintf(msg, sizeof msg, "KS %s in hours bit 7 after an update", KS ? "kept" : "absent");
    ckv(msg, rg(HOUR), KS ? 0x92 : 0x12);
    wg(CTRL, W); wg(HOUR, 0x12); wg(CTRL, 0);
    tick(SECOND);
    ckv("KS cleared", rg(HOUR), 0x12);

    printf("frequency test ([DS88] p. 6, [AN89] p. 8)\n");
    wg(CTRL, W); wg(DAY, 0x40 | 0x03); wg(CTRL, 0);
    top->addr = TOP + SEC; clk();
    int last = top->dout & 1, edges = 0, maxrun = 0, run = 0;
    for (long i = 0; i < 4096; i++) {
        top->osc_en = 1; clk();
        int b = top->dout & 1;
        if (b != last) { edges++; if (run > maxrun) maxrun = run; run = 0; }
        run++;
        last = b;
    }
    ckv("FT: DQ0 of the seconds register is 512 Hz: 128 edges in 4096 periods", edges, 128);
    ckv("a square wave: never more than 32 periods without a change", maxrun, 32);
    tick(SECOND);
    ckv("FT kept in day bit 6 by the once-a-second copy", rg(DAY), 0x43);
    wg(CTRL, R);
    unsigned a = rg(SEC);
    tick(100);
    ckv("with R set the seconds register reads as a register", rg(SEC), a);
    wg(CTRL, 0);
    // calibration does not move the frequency ([DS88] p. 6); 64 periods
    // of 512 Hz in 4096 is the same with the largest positive value
    wg(CTRL, W | S | 0x1f); wg(CTRL, S | 0x1f);
    edges = 0; top->addr = TOP + SEC; clk(); last = top->dout & 1;
    for (long i = 0; i < 4096; i++) {
        top->osc_en = 1; clk();
        int b = top->dout & 1;
        edges += b != last;
        last = b;
    }
    ckv("FT with calibration loaded: still 128 edges in 4096", edges, 128);
    wg(CTRL, W); wg(DAY, 0x03); wg(CTRL, 0);
    tick(SECOND);
    ckv("FT cleared: the day register reads plain", rg(DAY), 0x03);

    printf("calibration ([DS88] p. 5, [T08] p. 8)\n");
    // Over a whole 64-minute cycle, wherever it starts, a value n with
    // the sign set takes CALC periods off 2n seconds, one in each of 2n
    // minutes, and leaves the rest alone.
    set_time(0x00, 0x00, 0x00, 1, 0x01, 0x01, 0x00, S | 3);
    long total = 0, shortmin = 0, oddsec = 0, badsec = 0;
    for (int m = 0; m < 64; m++) {
        long mt = 0;
        for (int s = 0; s < 60; s++) {
            long d = next_dump();
            mt += d;
            if (d != SECOND) { oddsec++; if (d != SECOND - CALC) badsec++; }
        }
        total += mt;
        if (mt == 60 * SECOND - CALC) shortmin++;
    }
    ckv("+3: 64 minutes are 64 x 60 x 32768 - 6 x CALC periods", total,
        64 * 60 * SECOND - 6 * CALC);
    ckv("+3: six minutes are short", shortmin, 6);
    ckv("+3: six seconds altered, one in each of those minutes", oddsec, 6);
    ckv("+3: each by CALC periods exactly", badsec, 0);
    // -31: 62 of 64 minutes lengthened, so any three consecutive minutes
    // hold at least one long minute and none of another length
    wg(CTRL, W | 0x1f); wg(CTRL, 0x1f);
    long longmin = 0, othermin = 0;
    for (int m = 0; m < 3; m++) {
        long mt = 0;
        for (int s = 0; s < 60; s++) mt += next_dump();
        if (mt == 60 * SECOND + CALC) longmin++;
        else if (mt != 60 * SECOND) othermin++;
    }
    ckv("-31: at least one of three minutes lengthened by CALC", longmin >= 1, 1);
    ckv("-31: no minute of any other length", othermin, 0);
    // [AN89] p. 8: with the Read bit, "data contained in the calibration
    // bits will be entered into memory only"
    wg(CTRL, W); wg(CTRL, 0);              // calibration latch: 0
    wg(CTRL, R | S | 0x1f);
    wg(CTRL, S | 0x1f);
    long exact = 0;
    for (int m = 0; m < 3; m++) {
        long mt = 0;
        for (int s = 0; s < 60; s++) mt += next_dump();
        exact += mt == 60 * SECOND;
    }
    ckv("calibration written without W is not loaded: three exact minutes", exact, 3);
    ckv("but it is in the control byte", rg(CTRL), S | 0x1f);
    wg(CTRL, W); wg(CTRL, 0);

    printf("power-fail deselect and BOK ([DS88] pp. 1, 7)\n");
    set_time(0x00, 0x00, 0x00, 1, 0x01, 0x01, 0x00);
    wr(0x100, 0x5a);
    top->vcc_ok = 0; clk();
    wr(0x100, 0xa5);
    wg(CTRL, W);
    tick(5 * SECOND);
    top->vcc_ok = 1; clk();
    ckv("a write below VPFD does not land", rd(0x100), 0x5a);
    ckv("nor one to the control register", rg(CTRL), 0x00);
    ckv("the clock ran on the battery: 5 seconds", rg(SEC), 0x05);
    top->vcc_ok = 0; clk();
    top->bat_ok = 0; top->vcc_ok = 1; clk();
    wr(0x100, 0x11);
    ckv("battery low at power-up: the first write is blocked", rd(0x100), 0x5a);
    wr(0x100, 0x22);
    ckv("the flag cleared, the second write lands", rd(0x100), 0x22);
    wr(0x100, 0x33);
    ckv("and every one after it", rd(0x100), 0x33);
    top->vcc_ok = 0; clk();
    top->bat_ok = 1; top->vcc_ok = 1; clk();
    wr(0x100, 0x44);
    ckv("battery good at power-up: the first write lands", rd(0x100), 0x44);
    top->vcc_ok = 0; clk();
    top->bat_ok = 0; top->vcc_ok = 1; clk();
    wg(CTRL, W);
    ckv("the blocked write may be to the clock", rg(CTRL), 0x00);
    top->bat_ok = 1;

    printf("%s: %d checks, %d failed\n", NAME, checks, fails);
    delete top;
    return fails ? 1 : 0;
}
