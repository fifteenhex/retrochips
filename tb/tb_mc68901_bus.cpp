// tb_mc68901_bus.cpp - the MC68901's bus cycles at its pins, checked
// against the data sheet's timing (ADI-984 section 2.2 and 7.7, Figures
// 7-4..7-7).
//
//     make check-mc68901_bus
//
// The core clock is 32 MHz; CLK is 4 MHz (eight core clocks a period,
// the fastest the part allows, Table 7.6), XTAL1 2 MHz. Every expectation
// is derived from the figures and the AC table and written out where it
// is used; where a clock count is read off a drawing the comment says so.
// The register behaviour behind the bus is tb_mc68901's business.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc68901_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <functional>

static Vmc68901_bus *top;
static int fails, checks;

enum { GPIP, AER, DDR, IERA, IERB, IPRA, IPRB, ISRA, ISRB, IMRA, IMRB, VR,
       TACR, TBCR, TCDCR, TADR, TBDR, TCDR, TDDR, SCR, UCR, RSR, TSR, UDR };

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

// 32 MHz core clock; CLK 4 MHz (8 core clocks), XTAL1 2 MHz (16)
static const int CLKP = 8, XTALP = 16;
static long now;
static int falls, rises;           // CLK pin edges since the counters were zeroed
static long xtal_rises;

static void step() {
    now++;
    bool c = (now % CLKP) < CLKP / 2;
    if (top->clk_pin && !c) falls++;
    if (!top->clk_pin && c) rises++;
    top->clk_pin = c;
    bool x = (now % XTALP) < XTALP / 2;
    if (!top->xtal1 && x) xtal_rises++;
    top->xtal1 = x;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}
static void steps(long n) { for (long i = 0; i < n; i++) step(); }
static bool dtack_low() { return top->dtack_oe && !top->dtack_out; }
// run to just after the next rising edge of CLK (a safe place to start
// a cycle: the next falling edge is half a period away)
static void to_rise() {
    int r = rises;
    while (rises == r) step();
}

static long until(std::function<bool()> pred, long max) {
    for (long i = 0; i <= max; i++) {
        if (pred()) return i;
        step();
    }
    return -1;
}

static uint8_t bus_read(int a) {
    to_rise();
    top->rs = a; top->rw = 1; top->cs_n = 0; top->ds_n = 0;
    until(dtack_low, 200);
    uint8_t v = top->d_out;
    step();
    top->cs_n = 1; top->ds_n = 1;
    steps(4);
    return v;
}
static void bus_write(int a, uint8_t v) {
    to_rise();
    top->rs = a; top->rw = 0; top->d_in = v; top->cs_n = 0; top->ds_n = 0;
    until(dtack_low, 200);
    step();
    top->cs_n = 1; top->ds_n = 1;
    steps(4);
    top->rw = 1;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc68901_bus;
    top->cs_n = 1; top->ds_n = 1; top->rw = 1; top->iack_n = 1; top->iei_n = 0;
    top->reset_n = 1; top->si = 1; top->gpip_in = 0;
    top->por = 1; steps(4); top->por = 0; steps(4);

    // ================================================================
    printf("read cycle (2.2.1.1, Figure 7-4)\n");
    bus_write(AER, 0x5A);
    to_rise();
    falls = 0;
    top->rs = AER; top->rw = 1; top->cs_n = 0; top->ds_n = 0;
    long t_oe = until([] { return top->d_oe; }, 200);
    int f_oe = falls;
    ckv("the data bus is driven after the falling edge that recognises /CS", f_oe, 1);
    long t_dt = until(dtack_low, 200);
    ckv("/DTACK after the next falling edge (no. 5, drawn one clock on)", falls, 2);
    {
        // no. 5: "Clock Low to DTACK Low" at most 220 ns, 7 core clocks;
        // CLK falls at now % 8 == 4, so this is the time since it fell
        long since = (now % CLKP) - CLKP / 2;
        ck("within 220 ns of that falling edge (no. 5)", since >= 0 && since <= 7);
    }
    ck("read data are valid before /DTACK (no. 12)", t_oe >= 0 && t_dt >= 1);
    ckv("the register's value is on the bus", top->d_out, 0x5A);
    steps(20);
    ck("/DTACK held while /CS and /DS stay low", dtack_low() && top->d_oe);
    top->ds_n = 1;
    top->eval();
    ck("/DS rising: the data bus is released at once (no. 9, 50 ns)", !top->d_oe);
    step(); step();
    ck("/DTACK driven high within 60 ns (no. 6)", top->dtack_oe && top->dtack_out);
    step();
    ck("then released within 100 ns (no. 7)", !top->dtack_oe);
    top->cs_n = 1;
    steps(8);

    // ================================================================
    printf("write cycle (2.2.1.2, Figure 7-5)\n");
    to_rise();
    falls = 0;
    top->rs = DDR; top->rw = 0; top->d_in = 0x11; top->cs_n = 0; top->ds_n = 0;
    until(dtack_low, 200);
    ckv("/DTACK after the second falling edge", falls, 2);
    ck("the data bus is not driven on a write", !top->d_oe);
    top->d_in = 0x3C;                  // the CPU changes the data before /DS rises
    steps(CLKP);
    top->ds_n = 1; top->cs_n = 1;
    steps(4);
    top->rw = 1;
    ckv("the write takes the data that stood as /DS rose (2.1.3.2)", bus_read(DDR), 0x3C);
    ckv("DDR drives the I/O enables", top->gpip_oe, 0x3C);
    bus_write(DDR, 0);
    // a cycle shorter than recognition: /CS removed before a falling edge
    to_rise();
    top->rs = AER; top->rw = 0; top->d_in = 0xFF; top->cs_n = 0; top->ds_n = 0;
    steps(1);
    top->cs_n = 1; top->ds_n = 1;
    steps(CLKP * 2);
    top->rw = 1;
    ckv("a strobe no falling CLK edge saw is not a write (no. 4 note 1)", bus_read(AER), 0x5A);
    // consecutive cycles: no. 24 note 2, one clock of hold-off
    to_rise();
    falls = 0;
    top->rs = AER; top->rw = 1; top->cs_n = 0; top->ds_n = 0;
    until(dtack_low, 200);
    top->cs_n = 1; top->ds_n = 1;
    step();
    top->cs_n = 0; top->ds_n = 0;      // at once, inside the same CLK phase
    int f0 = falls;
    until(dtack_low, 200);
    ck("a back-to-back cycle still waits two falling edges", falls - f0 >= 2);
    // ended in the high half of CLK, after its rising edge: the hold-off
    // lasts to the NEXT rising edge, so recognition is a clock later and
    // /DTACK three falling edges on (note 2 to 7.7: at least one clock)
    to_rise();
    step();
    top->cs_n = 1; top->ds_n = 1;
    step();
    top->cs_n = 0; top->ds_n = 0;
    f0 = falls;
    until(dtack_low, 200);
    ckv("a cycle ended after a rising edge: one clock of hold-off (no. 24)", falls - f0, 3);
    top->cs_n = 1; top->ds_n = 1;
    steps(4);

    // ================================================================
    printf("interrupt acknowledge, IEI low (2.2.2, Figure 7-6)\n");
    bus_write(VR, 0x40);
    bus_write(AER, 0x01);
    bus_write(IERB, 0x01);
    bus_write(IMRB, 0x01);
    top->gpip_in = 0x01;
    steps(4);
    ck("I0's edge: /IRQ pulled low (open drain)", top->irq_pull);
    to_rise();
    falls = 0; rises = 0;
    top->iack_n = 0; top->ds_n = 0;
    long tv = until([] { return top->d_oe; }, 400);
    ckv("the vector is driven after the third falling edge (no. 16)", falls, 3);
    ck("within 300 ns of it (no. 16)", tv >= 0 && (now % CLKP) - CLKP / 2 <= 9);
    ckv("vector $40 | channel 0", top->d_out, 0x40);
    ck("IEO stays high: this MFP answers", top->ieo_n);
    until(dtack_low, 400);
    ckv("/DTACK after the fourth falling edge (Figure 7-6)", falls, 4);
    ck("on the rising edge that follows it (no. 18)", (now % CLKP) < CLKP / 2);
    ck("/IRQ negated: nothing else pending", !top->irq_pull);
    top->iack_n = 1; top->ds_n = 1;
    top->eval();
    ck("the data bus is released as /IACK rises", !top->d_oe);
    steps(8);
    ckv("the pending bit was cleared by the acknowledge", bus_read(IPRB), 0x00);

    // ================================================================
    printf("interrupt acknowledge with nothing pending (note 1 of 7-6)\n");
    to_rise();
    falls = 0;
    top->iack_n = 0; top->ds_n = 0;
    until([] { return !top->ieo_n; }, 400);
    ckv("IEO goes low on the third falling edge (no. 15)", falls, 3);
    steps(8 * CLKP);
    ck("and neither the data bus nor /DTACK is driven", !top->d_oe && !top->dtack_oe);
    top->iack_n = 1;
    step(); step(); step();
    ck("IEO returns high as /IACK rises (no. 17)", top->ieo_n);
    top->ds_n = 1;
    steps(8);

    // ================================================================
    printf("interrupt acknowledge, IEI high at first (Figure 7-7)\n");
    top->gpip_in = 0x00; steps(4);
    top->gpip_in = 0x01; steps(4);     // I0 pending again
    top->iei_n = 1;
    to_rise();
    falls = 0;
    top->iack_n = 0; top->ds_n = 0;
    steps(6 * CLKP);
    ck("IEI high: no vector, no /DTACK, no IEO", !top->d_oe && !top->dtack_oe && top->ieo_n);
    to_rise();
    top->iei_n = 0;                    // set up before the next falling edge
    int fi = falls;
    until(dtack_low, 400);
    ckv("/DTACK at point A: after the falling edge that sees IEI low (Figure 7-7)",
        falls - fi, 1);
    ck("on a rising edge (no. 18)", (now % CLKP) < CLKP / 2);
    ck("with the vector on the bus", top->d_oe && top->d_out == 0x40);
    top->iack_n = 1; top->ds_n = 1;
    steps(8);
    top->gpip_in = 0; steps(4);

    // ================================================================
    printf("XTAL1, RESET, /DS capture\n");
    bus_write(TDDR, 1);
    bus_write(TCDCR, 0x01);            // timer D, divide by 4
    until([] { return top->tdo; }, 2000);
    long x0 = xtal_rises;
    until([] { return !top->tdo; }, 2000);
    until([] { return top->tdo; }, 2000);
    ckv("TDO: data 01 at divide-by-4 is a period of 8 XTAL1 cycles", xtal_rises - x0, 8);
    bus_write(TCDCR, 0);
    bus_write(VR, 0x48);
    top->reset_n = 0; steps(8); top->reset_n = 1; steps(4);
    ckv("RESET low clears VR (TS p. 8-46)", bus_read(VR), 0);
    // a timer data read returns the counter "captured on the last
    // low-to-high transition of the DS pin" (5.2.1): the first read after
    // a pause returns the count as the previous access ended
    bus_write(TADR, 200);
    bus_write(TACR, 0x07);             // divide by 200: one count per 3200 core clocks
    steps(XTALP * 200 * 3 + 100);      // three counts
    uint8_t a = bus_read(TADR);
    uint8_t b = bus_read(TADR);
    ckv("the first read returns the count at the previous /DS edge", a, 200);
    ckv("the second, the count at the first read's /DS edge", b, 197);
    bus_write(TACR, 0);

    printf("tb_mc68901_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
