// tb_mc146818.cpp - the MC146818 core, checked against the data sheet.
//
//     make check-mc146818
//
// Every expectation is derived from Motorola's data sheet ADI-856-R1
// (1983 8-Bit Microprocessor and Peripheral Data book; page numbers are
// the book's printed ones, 3-699..3-718) and written out where it is
// used. None was obtained by running the core and copying what it did.
// Where the data sheet does not settle something and a check tests the
// model's choice, the comment says UNVERIFIED (doc/mc146818.md lists them).
//
// Time: one OSC1 period is one core clock with `osc_en` set. A bus
// access is a core clock with `osc_en` clear, so accesses cost no time.
// At 32.768 kHz one OSC1 period is 30.518 us; 1 s is 32768 ticks.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc146818.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <functional>

static Vmc146818 *top;
static int fails, checks;

enum { SEC = 0, SECA = 1, MIN = 2, MINA = 3, HR = 4, HRA = 5, DOW = 6,
       DATE = 7, MON = 8, YR = 9, RA = 10, RB = 11, RC = 12, RD = 13 };
// register A: UIP | DV2..0 | RS3..0 (p. 3-713)
enum { UIP = 0x80 };
enum { DV_4M = 0x00, DV_1M = 0x10, DV_32K = 0x20, DV_RESET = 0x60 };
// register B (p. 3-714)
enum { SET = 0x80, PIE = 0x40, AIE = 0x20, UIE = 0x10, SQWE = 0x08,
       DM = 0x04, H24 = 0x02, DSE = 0x01 };
// register C (p. 3-714)
enum { IRQF = 0x80, PF = 0x40, AF = 0x20, UF = 0x10 };

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static void clk(bool osc) {
    top->osc_en = osc;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->osc_en = 0;
    top->acc = 0;
    top->eval();
}
static void osc(long n) { for (long i = 0; i < n; i++) clk(true); }

static uint8_t peek(int a) {
    top->cs = 0; top->addr = a; top->eval();
    return top->dout;
}
static uint8_t rd(int a) {
    top->cs = 1; top->rw = 1; top->addr = a; top->acc = 1; top->eval();
    uint8_t v = top->dout;
    clk(false);
    top->cs = 0;
    return v;
}
static void wr(int a, uint8_t v) {
    top->cs = 1; top->rw = 0; top->addr = a; top->din = v; top->acc = 1;
    clk(false);
    top->cs = 0;
}

// OSC ticks until pred() holds, at most max; -1 if never.
static long until(std::function<bool()> pred, long max) {
    for (long i = 0; i <= max; i++) {
        if (pred()) return i;
        clk(true);
    }
    return -1;
}

// Set the clock with the divider held in reset, then release it on the
// 32.768 kHz time base: the first update ends 0.5 s + tUC later.
static void set_time(uint8_t b, uint8_t s, uint8_t m, uint8_t h, uint8_t dw,
                     uint8_t dt, uint8_t mo, uint8_t y) {
    wr(RA, DV_RESET);
    wr(RB, b | SET);
    wr(SEC, s); wr(MIN, m); wr(HR, h); wr(DOW, dw); wr(DATE, dt);
    wr(MON, mo); wr(YR, y);
    wr(RB, b);
    rd(RC);
    wr(RA, DV_32K);
}
// Clear register C, then run until the next update has ended (UF set),
// at most 1.1 s. The flags are left for the caller to look at.
static bool next_update() {
    rd(RC);
    long n = until([] { return (peek(RC) & UF) != 0; }, 36045);
    return n >= 0;
}
static void ck_time(const char *w, uint8_t s, uint8_t m, uint8_t h, uint8_t dw,
                    uint8_t dt, uint8_t mo, uint8_t y) {
    uint8_t g[7] = {peek(SEC), peek(MIN), peek(HR), peek(DOW), peek(DATE),
                    peek(MON), peek(YR)};
    uint8_t e[7] = {s, m, h, dw, dt, mo, y};
    bool ok = true;
    for (int i = 0; i < 7; i++) ok = ok && g[i] == e[i];
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else {
        printf("  FAIL %s: got %02x:%02x:%02x dow %x %02x/%02x/%02x "
               "want %02x:%02x:%02x dow %x %02x/%02x/%02x\n", w,
               g[2], g[1], g[0], g[3], g[4], g[5], g[6], h, m, s, dw, dt, mo, y);
        fails++;
    }
}
// One second of the calendar: set, run one update, compare.
static void step1(const char *w, uint8_t b,
                  uint8_t s, uint8_t m, uint8_t h, uint8_t dw, uint8_t dt,
                  uint8_t mo, uint8_t y,
                  uint8_t s2, uint8_t m2, uint8_t h2, uint8_t dw2, uint8_t dt2,
                  uint8_t mo2, uint8_t y2) {
    set_time(b, s, m, h, dw, dt, mo, y);
    if (!next_update()) { ck(w, false); return; }
    ck_time(w, s2, m2, h2, dw2, dt2, mo2, y2);
}

// Ticks between successive PF flags with the given register A, starting
// from a divider reset: returns {first, second interval}.
static void pf_timing(const char *w, uint8_t a, long first, long period) {
    wr(RA, DV_RESET);
    rd(RC);
    wr(RA, a);
    long t1 = until([] { return (peek(RC) & PF) != 0; }, first + 10);
    rd(RC);
    long t2 = until([] { return (peek(RC) & PF) != 0; }, period + 10);
    rd(RC);
    char b[160];
    snprintf(b, sizeof b, "%s: first PF %ld ticks after reset", w, first);
    ckv(b, (unsigned)t1, (unsigned)first);
    snprintf(b, sizeof b, "%s: then every %ld ticks", w, period);
    ckv(b, (unsigned)t2, (unsigned)period);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc146818;
    top->reset_n = 1; top->ps = 1; top->ckfs = 0; top->osc1 = 0;
    top->rst = 1;
    for (int i = 0; i < 4; i++) clk(false);
    top->rst = 0;
    clk(false);

    printf("address map (Figure 15, p. 3-710)\n");
    wr(RA, DV_RESET);
    for (int a = 14; a < 64; a++) wr(a, (uint8_t)(a * 37 + 11));
    bool ok = true;
    for (int a = 14; a < 64; a++) ok = ok && rd(a) == (uint8_t)(a * 37 + 11);
    ck("50 bytes of user RAM at 0E..3F hold what is written", ok);
    wr(SECA, 0x12); wr(MINA, 0x34); wr(HRA, 0x56);
    wr(MIN, 0x21); wr(HR, 0x43); wr(DOW, 0x05); wr(DATE, 0x17);
    wr(MON, 0x09); wr(YR, 0x83);
    ckv("seconds alarm at 1", rd(SECA), 0x12);
    ckv("minutes alarm at 3", rd(MINA), 0x34);
    ckv("hours alarm at 5", rd(HRA), 0x56);
    ckv("minutes at 2", rd(MIN), 0x21);
    ckv("hours at 4", rd(HR), 0x43);
    ckv("day of week at 6", rd(DOW), 0x05);
    ckv("date at 7", rd(DATE), 0x17);
    ckv("month at 8", rd(MON), 0x09);
    ckv("year at 9", rd(YR), 0x83);
    ok = true;
    for (int a = 14; a < 64; a++) ok = ok && rd(a) == (uint8_t)(a * 37 + 11);
    ck("RAM untouched by the clock-byte writes", ok);

    printf("read-only bits (p. 3-709, 3-713, 3-714, 3-715)\n");
    wr(SEC, 0xff);
    ckv("seconds bit 7 is read only (reads 0)", peek(SEC), 0x7f);
    wr(RA, 0xff);
    ckv("register A bit 7 (UIP) is read only", peek(RA), 0x7f);
    wr(RA, DV_RESET | 0x05);
    ckv("register A bits 6..0 read back", peek(RA), 0x65);
    wr(RC, 0xff);
    ckv("register C cannot be written", peek(RC), 0x00);
    wr(RD, 0xff);
    ckv("register D cannot be written (VRT not set by a write)", peek(RD), 0x00);
    wr(RB, 0x5a);
    ckv("register B reads back", peek(RB), 0x5a);
    wr(RB, 0x00);

    printf("VRT and PS (p. 3-709, 3-715, Figure 8)\n");
    top->ps = 1;
    rd(RD);
    ckv("a read of register D sets VRT", rd(RD), 0x80);
    top->ps = 0; clk(false);
    ckv("PS low clears VRT", peek(RD), 0x00);
    rd(RD);
    ckv("a read of D does not set VRT while PS is low", peek(RD), 0x00);
    top->ps = 1; clk(false);
    ckv("VRT stays clear when PS returns high", peek(RD), 0x00);
    rd(RD);
    ckv("until register D is read again", peek(RD), 0x80);

    printf("the update cycle on 32.768 kHz (Table 6, Figure 16, p. 3-713/5)\n");
    // Divider reset released at tick 0. "When the divider reset is removed
    // the first update cycle begins one-half second later": 16384 ticks.
    // UIP rises tBUC = 244 us before: 244.14 us = 8 ticks, at 16376. The
    // update takes tUC = 1984 us = 65 ticks: UF at 16384 + 65 = 16449.
    wr(RA, DV_RESET);
    wr(RB, SET);
    wr(SEC, 0x00); wr(MIN, 0x00); wr(HR, 0x00);
    wr(RB, 0x00);
    rd(RC);
    wr(RA, DV_32K);
    long t = until([] { return (peek(RA) & UIP) != 0; }, 20000);
    ckv("UIP rises 0.5 s - 244 us after the divider leaves reset", t, 16376);
    ckv("the seconds are still readable and unchanged while UIP is high "
        "before the update", peek(SEC), 0x00);
    ckv("UF is not yet set", peek(RC) & UF, 0);
    osc(8);
    ckv("UIP still high in the update cycle", peek(RA) & UIP, UIP);
    ckv("time bytes read all ones during the update (UNVERIFIED: "
        "'undefined')", peek(SEC), 0xff);
    wr(40, 0xa5);
    ckv("user RAM fully available during the update (p. 3-711)", rd(40), 0xa5);
    ckv("register A readable during the update (p. 3-713)", rd(RA), 0xa0);
    t = until([] { return (peek(RC) & UF) != 0; }, 100);
    ckv("UF sets tUC = 1984 us (65 ticks) after the update begins", t, 65);
    ckv("UIP falls as the update ends", peek(RA) & UIP, 0);
    ckv("seconds advanced by the update", peek(SEC), 0x01);
    rd(RC);
    t = until([] { return (peek(RA) & UIP) != 0; }, 40000);
    ckv("the next UIP one second after the last (32768 - 8 - 65 ticks on)", t, 32768 - 8 - 65);
    osc(8 + 65);
    ckv("seconds advance once a second", peek(SEC), 0x02);

    printf("the update cycle on 4.194304 MHz (Tables 4 and 6)\n");
    // 22 stages: one update every 2^22 ticks. First update 2^21 ticks
    // after reset; UIP 244.14 us = 1024 ticks before; tUC 248 us = 1040.
    wr(RA, DV_RESET);
    rd(RC);
    wr(RA, DV_4M);
    t = until([] { return (peek(RA) & UIP) != 0; }, 2200000);
    ckv("UIP at 2^21 - 1024 ticks", t, 2097152 - 1024);
    t = until([] { return (peek(RC) & UF) != 0; }, 3000);
    ckv("UF 1024 + 1040 ticks later (tBUC + tUC = 244 + 248 us)", t, 1024 + 1040);
    rd(RC);
    t = until([] { return (peek(RC) & UF) != 0; }, 4200000);
    ckv("the divider ratio: one update every 2^22 ticks (22 stages)", t, 4194304);
    rd(RC);

    printf("the update cycle on 1.048576 MHz\n");
    // 20 stages after bypassing two: 2^20 ticks a second; UIP 256 ticks
    // (244.14 us) early; tUC 248 us = 260 ticks.
    wr(RA, DV_RESET);
    rd(RC);
    wr(RA, DV_1M);
    t = until([] { return (peek(RA) & UIP) != 0; }, 600000);
    ckv("UIP at 2^19 - 256 ticks", t, 524288 - 256);
    t = until([] { return (peek(RC) & UF) != 0; }, 1000);
    ckv("UF 256 + 260 ticks later", t, 256 + 260);
    rd(RC);
    t = until([] { return (peek(RC) & UF) != 0; }, 1100000);
    ckv("one update every 2^20 ticks", t, 1048576);
    rd(RC);

    printf("the divider held in reset (Table 4, p. 3-711)\n");
    wr(RA, DV_RESET | 0x06);
    wr(RB, SQWE);
    rd(RC);
    long sq = 0, pf = 0, uip = 0;
    for (int i = 0; i < 40000; i++) {
        clk(true);
        sq += top->sqw;
        pf += (peek(RC) & PF) != 0;
        uip += (peek(RA) & UIP) != 0;
    }
    ckv("DV = 110: no update for 1.2 s", (unsigned)(uip + ((peek(RC) & UF) != 0)), 0);
    ckv("DV = 110: no periodic flag", (unsigned)pf, 0);
    ckv("DV = 110: SQW does not run", (unsigned)sq, 0);
    wr(RB, 0);
    // DV = 111 resets the divider as well: run 3 ticks at RS = 3 (div at
    // 384 of 2^22), reset with 111, release: the first PF must again be
    // tPI/2 = 2 ticks later, not where the old count would put it.
    wr(RA, DV_32K | 3);
    osc(3);
    wr(RA, 0x70 | 3);
    osc(100);
    rd(RC);
    ckv("DV = 111: no periodic flag while held", peek(RC) & PF, 0);
    wr(RA, DV_32K | 3);
    ckv("DV = 111 resets the divider: first PF 2 ticks after release",
        until([] { return (peek(RC) & PF) != 0; }, 10), 2);
    wr(RA, DV_RESET);

    printf("periodic interrupt rates (Table 5, p. 3-712)\n");
    // PF on the rising edge of the tap: first PF tPI/2 after the reset.
    pf_timing("32.768 kHz RS=3 (122.070 us = 4 ticks)", DV_32K | 3, 2, 4);
    pf_timing("32.768 kHz RS=6 (976.562 us = 32 ticks)", DV_32K | 6, 16, 32);
    pf_timing("32.768 kHz RS=1 (3.90625 ms = 128 ticks)", DV_32K | 1, 64, 128);
    pf_timing("32.768 kHz RS=2 (7.8125 ms = 256 ticks)", DV_32K | 2, 128, 256);
    pf_timing("32.768 kHz RS=8 (3.90625 ms)", DV_32K | 8, 64, 128);
    pf_timing("32.768 kHz RS=15 (500 ms = 16384 ticks)", DV_32K | 15, 8192, 16384);
    pf_timing("4.194304 MHz RS=1 (30.517 us = 128 ticks)", DV_4M | 1, 64, 128);
    pf_timing("4.194304 MHz RS=2 (61.035 us = 256 ticks)", DV_4M | 2, 128, 256);
    pf_timing("4.194304 MHz RS=6 (976.562 us = 4096 ticks)", DV_4M | 6, 2048, 4096);
    pf_timing("1.048576 MHz RS=1 (30.517 us = 32 ticks)", DV_1M | 1, 16, 32);
    pf_timing("1.048576 MHz RS=4 (244.141 us = 256 ticks)", DV_1M | 4, 128, 256);
    wr(RA, DV_RESET);
    rd(RC);
    wr(RA, DV_4M);
    ckv("RS = 0: no periodic interrupt (4.194304 MHz, 40000 ticks)",
        until([] { return (peek(RC) & PF) != 0; }, 40000), (unsigned)-1);

    printf("the update half way between periodic flags (Figure 16)\n");
    // RS=15: PF at 0.25 s and 0.75 s; UIP rises at 0.5 s - 244 us.
    wr(RA, DV_RESET);
    rd(RC);
    wr(RA, DV_32K | 15);
    t = until([] { return (peek(RC) & PF) != 0; }, 20000);
    rd(RC);
    long t2 = until([] { return (peek(RA) & UIP) != 0; }, 20000);
    ckv("UIP rises tPI/2 - tBUC after a 2 Hz PF", t2, 8192 - 8);
    rd(RC);

    printf("square wave (Table 5, p. 3-712/4)\n");
    wr(RA, DV_RESET | 6);
    wr(RB, SQWE);
    wr(RA, DV_32K | 6);   // 1.024 kHz: 32 ticks a period
    long hi = 0, rises = 0;
    int last = top->sqw;
    for (int i = 0; i < 320; i++) {
        clk(true);
        hi += top->sqw;
        rises += (!last && top->sqw);
        last = top->sqw;
    }
    ckv("SQW at 1.024 kHz: 10 rising edges in 320 ticks", rises, 10);
    ckv("SQW is square: high 160 of 320 ticks", hi, 160);
    wr(RA, DV_32K | 3);   // 8.192 kHz: 4 ticks
    rises = 0; last = top->sqw;
    for (int i = 0; i < 400; i++) {
        clk(true);
        rises += (!last && top->sqw);
        last = top->sqw;
    }
    ckv("SQW at 8.192 kHz: 100 rising edges in 400 ticks", rises, 100);
    wr(RA, DV_32K | 1);   // 256 Hz on this time base: 128 ticks
    rises = 0; last = top->sqw;
    for (int i = 0; i < 1280; i++) {
        clk(true);
        rises += (!last && top->sqw);
        last = top->sqw;
    }
    ckv("SQW RS=1 on 32.768 kHz is 256 Hz: 10 edges in 1280 ticks", rises, 10);
    wr(RB, 0);
    hi = 0;
    for (int i = 0; i < 400; i++) { clk(true); hi += top->sqw; }
    ckv("SQWE = 0 holds SQW low", hi, 0);
    wr(RA, DV_4M | 0);
    wr(RB, SQWE);
    hi = 0;
    for (int i = 0; i < 400; i++) { clk(true); hi += top->sqw; }
    ckv("RS = 0: no square wave (4.194304 MHz)", hi, 0);
    wr(RB, 0);

    printf("interrupt flags and enables (p. 3-711, 3-714)\n");
    wr(RA, DV_RESET | 3);
    rd(RC);
    wr(RA, DV_32K | 3);
    osc(4);
    ckv("PF sets with PIE clear", peek(RC), PF);
    ckv("and /IRQ is not pulled", top->irq_pull, 0);
    wr(RB, PIE);
    ckv("enabling PIE with PF already set asserts /IRQ at once", top->irq_pull, 1);
    ckv("IRQF = PF.PIE", peek(RC) & IRQF, IRQF);
    ckv("reading C returns IRQF and PF", rd(RC) & 0xf0, IRQF | PF);
    ckv("the read clears PF and IRQF", peek(RC), 0x00);
    ckv("and releases /IRQ", top->irq_pull, 0);
    wr(RB, 0);
    // UF and AF against UIE and AIE
    set_time(0, 0x00, 0x00, 0x00, 1, 1, 1, 0);
    wr(SECA, 0xff); wr(MINA, 0xff); wr(HRA, 0xff);
    next_update();
    ckv("UF and AF set after an update (alarm all don't care)", peek(RC), UF | AF);
    ckv("neither pulls /IRQ with UIE and AIE clear", top->irq_pull, 0);
    wr(RB, UIE);
    ckv("UIE: UF pulls /IRQ", top->irq_pull, 1);
    ckv("IRQF = UF.UIE", peek(RC), IRQF | UF | AF);
    wr(RB, AIE);
    ckv("AIE alone: AF pulls /IRQ", top->irq_pull, 1);
    wr(RB, PIE);
    ckv("PIE alone with only UF and AF: no /IRQ", top->irq_pull, 0);
    ckv("and IRQF clear", peek(RC) & IRQF, 0);
    wr(RB, 0);
    rd(RC);

    printf("register C double latching (p. 3-711)\n");
    wr(RA, DV_RESET | 3);
    rd(RC);
    wr(RA, DV_32K | 3);
    // start a read of C before the first PF (2 ticks) and hold it
    top->cs = 1; top->rw = 1; top->addr = RC; top->eval();
    clk(true); clk(true); clk(true);
    ckv("a flag arriving during a read of C does not change the byte read",
        top->dout, 0x00);
    top->acc = 1; top->eval();
    clk(false);
    top->cs = 0;
    ckv("and is not lost: PF set after the read", peek(RC), PF);
    rd(RC);
    ckv("the next read clears it", peek(RC), 0x00);

    printf("SET (p. 3-713/4)\n");
    set_time(0, 0x30, 0x00, 0x00, 1, 1, 1, 0);
    wr(RB, SET);
    t = until([] { return (peek(RA) & UIP) || (peek(RC) & UF); }, 40000);
    ckv("SET = 1: no update cycle, no UIP, no UF for 1.2 s", t, (unsigned)-1);
    ckv("and the seconds do not advance", peek(SEC), 0x30);
    wr(RA, DV_32K | 6);
    osc(40);
    ckv("the periodic flag still sets while SET = 1 (p. 3-711)", peek(RC) & PF, PF);
    wr(RA, DV_32K);
    rd(RC);
    // SET written during UIP: UIP clears at once, no update
    set_time(0, 0x30, 0x00, 0x00, 1, 1, 1, 0);
    until([] { return (peek(RA) & UIP) != 0; }, 20000);
    wr(RB, SET);
    ckv("writing SET clears UIP at once", peek(RA) & UIP, 0);
    osc(200);
    ckv("and inhibits the update", peek(SEC), 0x30);
    ckv("no UF", peek(RC) & UF, 0);
    // SET written during the update cycle aborts it
    set_time(0, 0x30, 0x00, 0x00, 1, 1, 1, 0);
    until([] { return (peek(RA) & UIP) != 0; }, 20000);
    osc(8 + 30);
    wr(RB, SET);
    osc(200);
    ckv("SET during the update aborts it: seconds unchanged", peek(SEC), 0x30);
    ckv("no UF after an aborted update", peek(RC) & UF, 0);
    // SET written on the very OSC1 period the update would end on
    set_time(0, 0x30, 0x00, 0x00, 1, 1, 1, 0);
    osc(16384 + 64);
    ckv("one tick before the end of the update, UIP is high", peek(RA) & UIP, UIP);
    top->cs = 1; top->rw = 0; top->addr = RB; top->din = SET; top->acc = 1;
    clk(true);
    top->cs = 0;
    ckv("SET written on the update's last tick: no advance", peek(SEC), 0x30);
    ckv("and no UF", peek(RC) & UF, 0);
    wr(RB, UIE);
    wr(RB, SET | UIE);
    ckv("SET going high clears UIE", peek(RB), SET);
    wr(RB, 0);

    printf("the RESET pin (p. 3-708/9)\n");
    wr(RA, DV_RESET | 3);
    wr(RB, PIE | AIE | UIE | SQWE | DM | H24 | DSE);
    wr(30, 0x3c);
    wr(MIN, 0x17);
    wr(RA, DV_32K | 3);
    osc(4);
    ckv("PF set before RESET", peek(RC) & PF, PF);
    top->reset_n = 0;
    clk(false);
    ckv("RESET low releases /IRQ", top->irq_pull, 0);
    top->cs = 1; top->rw = 1; top->addr = 30; top->eval();
    ckv("the part is not accessible: no data driven", top->dout_oe, 0);
    top->cs = 0;
    wr(30, 0x99);
    osc(16);
    top->reset_n = 1;
    clk(false);
    ckv("a write while RESET is low is ignored", rd(30), 0x3c);
    ckv("RESET clears PIE AIE UIE SQWE and keeps DM 24/12 DSE",
        peek(RB), DM | H24 | DSE);
    ckv("RESET clears the flags (PF set during it too)", peek(RC), 0x00);
    ckv("RESET leaves DV and RS", peek(RA) & 0x7f, DV_32K | 3);
    ckv("RESET leaves the clock bytes", peek(MIN), 0x17);
    wr(RB, SET);
    top->reset_n = 0; clk(false); top->reset_n = 1; clk(false);
    ckv("RESET does not clear SET", peek(RB), SET);
    // the clock keeps running with RESET held low, UIP included
    set_time(H24, 0x00, 0x00, 0x00, 1, 1, 1, 0);
    top->reset_n = 0;
    t = until([] { return (peek(RA) & UIP) != 0; }, 20000);
    ckv("UIP is not affected by RESET (rises on time with it held)", t, 16376);
    osc(8 + 65);
    top->reset_n = 1; clk(false);
    ckv("the clock advanced under RESET", peek(SEC), 0x01);
    ckv("but UF stayed clear", peek(RC), 0x00);

    printf("CKOUT (Table 2, p. 3-708)\n");
    top->ckfs = 0;
    int ckr = 0, cklast = top->ckout;
    for (int i = 0; i < 16; i++) {
        clk(true);
        ckr += (!cklast && top->ckout);
        cklast = top->ckout;
    }
    ckv("CKFS low: OSC1 / 4 (4 rising edges in 16 periods)", ckr, 4);
    top->ckfs = 1;
    top->osc1 = 1; top->eval();
    int a1 = top->ckout;
    top->osc1 = 0; top->eval();
    ckv("CKFS high: CKOUT is OSC1", a1 * 2 + top->ckout, 2);
    top->ckfs = 0;

    printf("calendar, BCD, 24 hour (Table 3, p. 3-710)\n");
    step1("example 5:58:21 Thu 15 Feb 79, BCD", H24, 0x21, 0x58, 0x05, 5, 0x15, 0x02, 0x79,
          0x22, 0x58, 0x05, 5, 0x15, 0x02, 0x79);
    step1("12:34:59 -> 12:35:00", H24, 0x59, 0x34, 0x12, 3, 0x10, 0x06, 0x86,
          0x00, 0x35, 0x12, 3, 0x10, 0x06, 0x86);
    step1("09:59:59 -> 10:00:00 (BCD carry)", H24, 0x59, 0x59, 0x09, 3, 0x10, 0x06, 0x86,
          0x00, 0x00, 0x10, 3, 0x10, 0x06, 0x86);
    step1("12:59:59 -> 13:00:00", H24, 0x59, 0x59, 0x12, 3, 0x10, 0x06, 0x86,
          0x00, 0x00, 0x13, 3, 0x10, 0x06, 0x86);
    step1("23:59:59 Sat 31 Dec 99 -> 00:00:00 Sun 01 Jan 00", H24,
          0x59, 0x59, 0x23, 7, 0x31, 0x12, 0x99, 0x00, 0x00, 0x00, 1, 0x01, 0x01, 0x00);
    step1("Mon 31 Jan -> Tue 01 Feb", H24, 0x59, 0x59, 0x23, 2, 0x31, 0x01, 0x87,
          0x00, 0x00, 0x00, 3, 0x01, 0x02, 0x87);
    step1("30 Jan -> 31 Jan", H24, 0x59, 0x59, 0x23, 2, 0x30, 0x01, 0x87,
          0x00, 0x00, 0x00, 3, 0x31, 0x01, 0x87);
    step1("28 Feb 87 -> 01 Mar", H24, 0x59, 0x59, 0x23, 6, 0x28, 0x02, 0x87,
          0x00, 0x00, 0x00, 7, 0x01, 0x03, 0x87);
    step1("28 Feb 88 -> 29 Feb (leap year)", H24, 0x59, 0x59, 0x23, 1, 0x28, 0x02, 0x88,
          0x00, 0x00, 0x00, 2, 0x29, 0x02, 0x88);
    step1("29 Feb 88 -> 01 Mar", H24, 0x59, 0x59, 0x23, 2, 0x29, 0x02, 0x88,
          0x00, 0x00, 0x00, 3, 0x01, 0x03, 0x88);
    step1("28 Feb 92 -> 29 Feb (BCD 92 is a leap year)", H24, 0x59, 0x59, 0x23, 6, 0x28,
          0x02, 0x92, 0x00, 0x00, 0x00, 7, 0x29, 0x02, 0x92);
    step1("28 Feb 90 -> 01 Mar", H24, 0x59, 0x59, 0x23, 4, 0x28, 0x02, 0x90,
          0x00, 0x00, 0x00, 5, 0x01, 0x03, 0x90);
    step1("28 Feb 00 -> 29 Feb (UNVERIFIED: year % 4)", H24, 0x59, 0x59, 0x23, 1, 0x28,
          0x02, 0x00, 0x00, 0x00, 0x00, 2, 0x29, 0x02, 0x00);
    step1("30 Apr -> 01 May", H24, 0x59, 0x59, 0x23, 4, 0x30, 0x04, 0x87,
          0x00, 0x00, 0x00, 5, 0x01, 0x05, 0x87);
    step1("30 Jun -> 01 Jul", H24, 0x59, 0x59, 0x23, 3, 0x30, 0x06, 0x87,
          0x00, 0x00, 0x00, 4, 0x01, 0x07, 0x87);
    step1("31 Jul -> 01 Aug", H24, 0x59, 0x59, 0x23, 6, 0x31, 0x07, 0x87,
          0x00, 0x00, 0x00, 7, 0x01, 0x08, 0x87);
    step1("31 Aug -> 01 Sep", H24, 0x59, 0x59, 0x23, 2, 0x31, 0x08, 0x87,
          0x00, 0x00, 0x00, 3, 0x01, 0x09, 0x87);
    step1("30 Sep -> 01 Oct", H24, 0x59, 0x59, 0x23, 4, 0x30, 0x09, 0x87,
          0x00, 0x00, 0x00, 5, 0x01, 0x10, 0x87);
    step1("31 Oct -> 01 Nov", H24, 0x59, 0x59, 0x23, 7, 0x31, 0x10, 0x87,
          0x00, 0x00, 0x00, 1, 0x01, 0x11, 0x87);
    step1("30 Nov -> 01 Dec", H24, 0x59, 0x59, 0x23, 2, 0x30, 0x11, 0x87,
          0x00, 0x00, 0x00, 3, 0x01, 0x12, 0x87);
    step1("31 Dec 98 -> 01 Jan 99", H24, 0x59, 0x59, 0x23, 5, 0x31, 0x12, 0x98,
          0x00, 0x00, 0x00, 6, 0x01, 0x01, 0x99);
    step1("31 Dec 09 -> 01 Jan 10 (BCD year carry)", H24, 0x59, 0x59, 0x23, 5, 0x31,
          0x12, 0x09, 0x00, 0x00, 0x00, 6, 0x01, 0x01, 0x10);

    printf("calendar, binary (DM = 1)\n");
    uint8_t BH = DM | H24;
    step1("example 5:58:21 Thu 15 Feb 79, binary", BH, 0x15, 0x3a, 0x05, 5, 0x0f, 0x02,
          0x4f, 0x16, 0x3a, 0x05, 5, 0x0f, 0x02, 0x4f);
    step1("09:59:59 -> 10:00:00 is 0x0a in binary", BH, 0x3b, 0x3b, 0x09, 3, 0x0a, 0x06,
          0x56, 0x00, 0x00, 0x0a, 3, 0x0a, 0x06, 0x56);
    step1("00:00:09 -> 00:00:10 is 0x0a", BH, 0x09, 0x00, 0x00, 3, 0x0a, 0x06,
          0x56, 0x0a, 0x00, 0x00, 3, 0x0a, 0x06, 0x56);
    step1("23:59:59 Sat 31 Dec 99 -> 0:00:00 Sun 1 Jan 0", BH, 0x3b, 0x3b, 0x17, 7, 0x1f,
          0x0c, 0x63, 0x00, 0x00, 0x00, 1, 0x01, 0x01, 0x00);
    step1("28 Feb 88 -> 29 Feb", BH, 0x3b, 0x3b, 0x17, 1, 0x1c, 0x02, 0x58,
          0x00, 0x00, 0x00, 2, 0x1d, 0x02, 0x58);
    step1("28 Feb 87 -> 1 Mar", BH, 0x3b, 0x3b, 0x17, 6, 0x1c, 0x02, 0x57,
          0x00, 0x00, 0x00, 7, 0x01, 0x03, 0x57);
    step1("30 Apr -> 1 May", BH, 0x3b, 0x3b, 0x17, 4, 0x1e, 0x04, 0x57,
          0x00, 0x00, 0x00, 5, 0x01, 0x05, 0x57);
    step1("30 Nov -> 1 Dec (month 11 = 0x0b)", BH, 0x3b, 0x3b, 0x17, 4, 0x1e, 0x0b, 0x57,
          0x00, 0x00, 0x00, 5, 0x01, 0x0c, 0x57);
    step1("31 Oct -> 1 Nov (month 10 = 0x0a)", BH, 0x3b, 0x3b, 0x17, 4, 0x1f, 0x0a, 0x57,
          0x00, 0x00, 0x00, 5, 0x01, 0x0b, 0x57);

    printf("12 hour mode (Table 3: bit 7 = PM)\n");
    step1("BCD 11:59:59 AM -> 12:00:00 PM ($92), date kept", 0, 0x59, 0x59, 0x11, 3,
          0x10, 0x06, 0x86, 0x00, 0x00, 0x92, 3, 0x10, 0x06, 0x86);
    step1("BCD 12:59:59 PM -> 1:00:00 PM ($81)", 0, 0x59, 0x59, 0x92, 3, 0x10, 0x06,
          0x86, 0x00, 0x00, 0x81, 3, 0x10, 0x06, 0x86);
    step1("BCD 11:59:59 PM Wed -> 12:00:00 AM ($12) Thu, next date", 0, 0x59, 0x59,
          0x91, 4, 0x10, 0x06, 0x86, 0x00, 0x00, 0x12, 5, 0x11, 0x06, 0x86);
    step1("BCD 12:59:59 AM -> 1:00:00 AM", 0, 0x59, 0x59, 0x12, 3, 0x10, 0x06, 0x86,
          0x00, 0x00, 0x01, 3, 0x10, 0x06, 0x86);
    step1("BCD 9:59:59 PM -> 10:00:00 PM ($90)", 0, 0x59, 0x59, 0x89, 3, 0x10, 0x06,
          0x86, 0x00, 0x00, 0x90, 3, 0x10, 0x06, 0x86);
    step1("binary 11:59:59 AM -> 12 PM ($8c)", DM, 0x3b, 0x3b, 0x0b, 3, 0x0a, 0x06,
          0x56, 0x00, 0x00, 0x8c, 3, 0x0a, 0x06, 0x56);
    step1("binary 11:59:59 PM -> 12 AM ($0c), next date", DM, 0x3b, 0x3b, 0x8b, 3, 0x0a,
          0x06, 0x56, 0x00, 0x00, 0x0c, 4, 0x0b, 0x06, 0x56);
    step1("binary 12:59:59 PM ($8c) -> 1 PM ($81)", DM, 0x3b, 0x3b, 0x8c, 3, 0x0a, 0x06,
          0x56, 0x00, 0x00, 0x81, 3, 0x0a, 0x06, 0x56);

    printf("daylight saving (DSE, p. 3-714)\n");
    // Last Sunday in April: 24..30. Last Sunday in October: 25..31.
    step1("DSE: last Sunday in April 1:59:59 -> 3:00:00", H24 | DSE, 0x59, 0x59, 0x01, 1,
          0x28, 0x04, 0x86, 0x00, 0x00, 0x03, 1, 0x28, 0x04, 0x86);
    step1("DSE: 24 April is the earliest last Sunday", H24 | DSE, 0x59, 0x59, 0x01, 1,
          0x24, 0x04, 0x86, 0x00, 0x00, 0x03, 1, 0x24, 0x04, 0x86);
    step1("DSE: Sunday 23 April is not the last", H24 | DSE, 0x59, 0x59, 0x01, 1,
          0x23, 0x04, 0x86, 0x00, 0x00, 0x02, 1, 0x23, 0x04, 0x86);
    step1("DSE: a Saturday in late April is not", H24 | DSE, 0x59, 0x59, 0x01, 7,
          0x28, 0x04, 0x86, 0x00, 0x00, 0x02, 7, 0x28, 0x04, 0x86);
    step1("DSE: the last Sunday in May is not", H24 | DSE, 0x59, 0x59, 0x01, 1,
          0x26, 0x05, 0x86, 0x00, 0x00, 0x02, 1, 0x26, 0x05, 0x86);
    step1("DSE clear: no change on the last Sunday in April", H24, 0x59, 0x59, 0x01, 1,
          0x28, 0x04, 0x86, 0x00, 0x00, 0x02, 1, 0x28, 0x04, 0x86);
    step1("DSE: 12 hour mode, 1:59:59 AM -> 3:00:00 AM", DSE, 0x59, 0x59, 0x01, 1,
          0x28, 0x04, 0x86, 0x00, 0x00, 0x03, 1, 0x28, 0x04, 0x86);
    step1("DSE: 12 hour mode, 1:59:59 PM is not 1 AM", DSE, 0x59, 0x59, 0x81, 1,
          0x28, 0x04, 0x86, 0x00, 0x00, 0x82, 1, 0x28, 0x04, 0x86);
    step1("DSE: binary, last Sunday in April (0x1c)", DM | H24 | DSE, 0x3b, 0x3b, 0x01,
          1, 0x1c, 0x04, 0x56, 0x00, 0x00, 0x03, 1, 0x1c, 0x04, 0x56);
    step1("DSE: Sunday 24 October is not the last", H24 | DSE, 0x59, 0x59, 0x01, 1,
          0x24, 0x10, 0x86, 0x00, 0x00, 0x02, 1, 0x24, 0x10, 0x86);
    step1("DSE: last Sunday in October 1:59:59 -> 1:00:00", H24 | DSE, 0x59, 0x59, 0x01,
          1, 0x26, 0x10, 0x86, 0x00, 0x00, 0x01, 1, 0x26, 0x10, 0x86);
    // The second time 1:59:59 is reached it goes on to 2:00:00. Rather
    // than run an hour, the minutes and seconds are written back to
    // 59:59 (UNVERIFIED that a write does not count as "reaching").
    wr(RB, H24 | DSE | SET);
    wr(MIN, 0x59); wr(SEC, 0x59);
    wr(RB, H24 | DSE);
    next_update();
    ck_time("DSE: the second 1:59:59 that Sunday goes on to 2:00:00",
            0x00, 0x00, 0x02, 1, 0x26, 0x10, 0x86);
    step1("DSE: binary, last Sunday in October (0x1f)", DM | H24 | DSE, 0x3b, 0x3b, 0x01,
          1, 0x1f, 0x0a, 0x56, 0x00, 0x00, 0x01, 1, 0x1f, 0x0a, 0x56);
    step1("DSE clear: no repeat in October", H24, 0x59, 0x59, 0x01, 1,
          0x26, 0x10, 0x86, 0x00, 0x00, 0x02, 1, 0x26, 0x10, 0x86);

    printf("alarm (p. 3-711, 3-713/4)\n");
    set_time(H24, 0x03, 0x00, 0x00, 1, 1, 1, 0);
    wr(SECA, 0x05); wr(MINA, 0x00); wr(HRA, 0x00);
    next_update();
    ckv("00:00:04 against alarm 00:00:05: no AF", peek(RC) & AF, 0);
    next_update();
    ckv("00:00:05: AF (the time that has just been reached)", peek(RC) & AF, AF);
    rd(RC);
    next_update();
    ckv("00:00:06: no AF", peek(RC) & AF, 0);
    rd(RC);
    // hours don't care: once an hour
    set_time(H24, 0x59, 0x59, 0x05, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0x00); wr(HRA, 0xc0);
    next_update();
    ckv("hours alarm $C0 (don't care), 06:00:00: AF", peek(RC) & AF, AF);
    rd(RC);
    next_update();
    ckv("06:00:01: no AF", peek(RC) & AF, 0);
    rd(RC);
    set_time(H24, 0x59, 0x59, 0x05, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0x00); wr(HRA, 0x80);
    next_update();
    ckv("hours alarm $80 is not don't care (both top bits needed)", peek(RC) & AF, 0);
    set_time(H24, 0x59, 0x59, 0x05, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0x00); wr(HRA, 0x40);
    next_update();
    ckv("hours alarm $40 is not don't care either", peek(RC) & AF, 0);
    set_time(H24, 0x59, 0x30, 0x05, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0xff); wr(HRA, 0x06);
    next_update();
    ckv("minutes don't care, hour 06 against 05:31:00: no AF", peek(RC) & AF, 0);
    set_time(H24, 0x59, 0x30, 0x06, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0xff); wr(HRA, 0x06);
    next_update();
    ckv("minutes don't care, 06:31:00: AF", peek(RC) & AF, AF);
    set_time(H24, 0x59, 0x30, 0x06, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0x30); wr(HRA, 0x06);
    next_update();
    ckv("06:31:00 against alarm 06:30:00: no AF (minutes compared)", peek(RC) & AF, 0);
    set_time(H24, 0x10, 0x30, 0x06, 1, 1, 1, 0);
    wr(SECA, 0xc0); wr(MINA, 0x30); wr(HRA, 0x07);
    next_update();
    ckv("seconds don't care, hour wrong: no AF", peek(RC) & AF, 0);
    set_time(0, 0x59, 0x59, 0x12, 1, 1, 1, 0);       // 12:59:59 AM
    wr(SECA, 0x00); wr(MINA, 0x00); wr(HRA, 0x81);
    next_update();
    ckv("12 hour: 1:00:00 AM against alarm 1 PM ($81): no AF", peek(RC) & AF, 0);
    set_time(0, 0x59, 0x59, 0x92, 1, 1, 1, 0);
    wr(SECA, 0x00); wr(MINA, 0x00); wr(HRA, 0x81);
    next_update();
    ckv("12 hour: 1:00:00 PM against alarm 1 PM: AF", peek(RC) & AF, AF);
    rd(RC);

    printf("\ntb_mc146818: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
