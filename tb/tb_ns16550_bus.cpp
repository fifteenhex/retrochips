// tb_ns16550_bus.cpp - the 16550 behind its pins: strobes, chip selects,
// the /ADS latch, DDIS, and XIN and RCLK as clock pins.
//
//     make check-ns16550_bus
//
// Expectations from the PC16550D data sheet (SNLS378C): the pin table
// (pp.4-7), the read and write cycles (p.11 Figures 4 and 5) and the
// baud output (p.10 Figure 3). The registers themselves are
// tb_ns16550's business; here they are only the means of seeing that an
// access arrived, once, at the right register.
//
// One loop iteration is one core clock. XIN is a square wave of eight
// core clocks; RCLK is either wired to /BAUDOUT, as boards do, or held.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vns16550_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vns16550_bus *top;
static int fails, checks;
static long cyc;
static bool rclk_wired = true;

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

static void settle() {
    top->xin = (cyc / 4) & 1;
    top->rclk = rclk_wired ? top->baudout_n : 0;
    top->eval();
}
static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        settle();
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        cyc++;
        settle();
    }
}

static void idle_bus() {
    top->rd = 0; top->rd_n = 1; top->wr = 0; top->wr_n = 1;
    top->cs0 = 1; top->cs1 = 1; top->cs2_n = 0; top->ads_n = 0;
}

// A write cycle: the data is valid only for the last part of the strobe
// and a little after it (tDS, tDH about the trailing edge, p.11 Figure 4);
// before that the bus holds something else.
static void wr_cycle(int a, uint8_t v, bool active_high = false) {
    top->a = a;
    top->d_in = (uint8_t)~v;
    if (active_high) top->wr = 1; else top->wr_n = 0;
    clk(4);
    top->d_in = v;
    clk(4);
    if (active_high) top->wr = 0; else top->wr_n = 1;
    clk(3);
    top->d_in = 0xee;
    clk(3);
}

struct RdRes { uint8_t v; bool stable, driven, ddis_ok, off_at_end; };
static RdRes rd_cycle(int a, bool active_high = false, int len = 10) {
    RdRes r = {0, true, false, true, true};
    top->a = a;
    clk(1);
    if (active_high) top->rd = 1; else top->rd_n = 0;
    bool seen = false;
    for (int i = 0; i < len; i++) {
        clk(1);
        if (top->d_oe) {
            if (seen && top->d_out != r.v) r.stable = false;
            r.v = top->d_out;
            seen = true;
        }
        if (top->ddis != !top->d_oe) r.ddis_ok = false;
    }
    r.driven = seen && top->d_oe;    // still driven on the strobe's last clock
    if (active_high) top->rd = 0; else top->rd_n = 1;
    settle();
    if (top->d_oe || !top->ddis) r.off_at_end = false;
    clk(4);
    return r;
}
static uint8_t rdv(int a) { return rd_cycle(a).v; }

static void mr() {
    top->mr = 1;
    clk(6);
    top->mr = 0;
    clk(4);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vns16550_bus;
    idle_bus();
    top->sin = 1;
    top->cts_n = top->dsr_n = top->dcd_n = top->ri_n = 1;
    mr();

    printf("strobes (p.5-6 RD, WR; p.11)\n");
    wr_cycle(3, 0x1b);
    RdRes r = rd_cycle(3);
    ckv("/WR writes, /RD reads (LCR)", r.v, 0x1b);
    ck("D driven through the read strobe", r.driven);
    ck("D released as the strobe ends", r.off_at_end);
    ck("DDIS low exactly while D is driven", r.ddis_ok);
    wr_cycle(7, 0x5a, true);
    ckv("WR writes, RD reads (SCR)", rd_cycle(7, true).v, 0x5a);
    ck("the write took the data at the end of the strobe, not the start", rdv(7) == 0x5a);
    {
        bool ddis_hi = true, no_d = true;
        top->a = 7; top->d_in = 0x33; top->wr_n = 0;
        for (int i = 0; i < 8; i++) { clk(1); if (!top->ddis) ddis_hi = false; if (top->d_oe) no_d = false; }
        top->wr_n = 1;
        clk(6);
        ck("DDIS high through a write", ddis_hi);
        ck("D not driven by a write", no_d);
    }

    printf("chip selects (p.4 CS0, CS1, CS2)\n");
    wr_cycle(7, 0x11);
    top->cs0 = 0; wr_cycle(7, 0x22); top->cs0 = 1;
    ckv("CS0 low: not selected", rdv(7), 0x11);
    top->cs1 = 0; wr_cycle(7, 0x22); top->cs1 = 1;
    ckv("CS1 low: not selected", rdv(7), 0x11);
    top->cs2_n = 1; wr_cycle(7, 0x22);
    r = rd_cycle(7);
    ck("/CS2 high: a read drives nothing", !r.driven && r.ddis_ok);
    top->cs2_n = 0;
    ckv("/CS2 high: not selected", rdv(7), 0x11);

    printf("address strobe (p.4 ADS)\n");
    top->a = 7; top->ads_n = 0;
    clk(4);
    top->ads_n = 1;          // rising edge latches A = 7 and the selects
    clk(2);
    top->a = 3; top->cs0 = 0;
    wr_cycle(3, 0x77);       // the pins now say LCR and not selected
    top->ads_n = 0; top->cs0 = 1;
    clk(2);
    ckv("/ADS latched: the write went to SCR", rdv(7), 0x77);
    ckv("and not to LCR", rdv(3), 0x1b);
    top->a = 3; top->ads_n = 0;
    clk(4);
    top->ads_n = 1;
    clk(2);
    top->a = 7; top->cs2_n = 1;
    r = rd_cycle(7);
    ckv("/ADS latched for a read: LCR", r.v, 0x1b);
    top->ads_n = 0; top->cs2_n = 0;
    clk(2);

    printf("one access per strobe (p.22 8.6.5)\n");
    top->cts_n = 0;
    clk(4);
    r = rd_cycle(6, false, 24);
    ckv("long MSR read: CTS and DCTS", r.v, 0x11);
    ck("D held through it (one read, its value frozen)", r.stable);
    ckv("the next read: DCTS cleared once", rdv(6), 0x10);
    top->cts_n = 1;
    clk(4);
    rdv(6);

    printf("MR (p.5)\n");
    mr();
    ckv("MR pin clears LCR", rdv(3), 0x00);
    ckv("MR pin clears SCR", rdv(7), 0x00);

    printf("XIN, /BAUDOUT, XOUT (p.10 Figure 3, p.6-7)\n");
    wr_cycle(3, 0x80);
    wr_cycle(0, 3);
    wr_cycle(1, 0);
    wr_cycle(3, 0x03);
    clk(48);
    int low = 0, falls = 0, last = top->baudout_n;
    for (int i = 0; i < 240; i++) {
        clk(1);
        low += !top->baudout_n;
        falls += last && !top->baudout_n;
        last = top->baudout_n;
    }
    // 240 core clocks are 30 XIN cycles: ten periods of three
    ckv("divisor 3 counts XIN pin edges: ten /BAUDOUT periods in 30 XIN cycles", falls, 10);
    ckv("divisor 3: /BAUDOUT low 2 XIN cycles of 3", low, 160);
    bool inv = true;
    for (int i = 0; i < 16; i++) { clk(1); if (top->xout == top->xin) inv = false; }
    ck("XOUT is XIN inverted", inv);

    printf("RCLK (p.5)\n");
    // divisor 2 so that /BAUDOUT is a square wave the RCLK pin can take
    wr_cycle(3, 0x80);
    wr_cycle(0, 2);
    wr_cycle(3, 0x03);
    wr_cycle(4, 0x10);          // loopback: the transmitter feeds the receiver
    rclk_wired = true;
    wr_cycle(0, 0x5c);
    clk(4000);
    ckv("RCLK wired to /BAUDOUT: the character arrives", rdv(5) & 1, 1);
    ckv("RBR", rdv(0), 0x5c);
    rclk_wired = false;
    wr_cycle(0, 0x33);
    clk(4000);
    ckv("RCLK held: the receiver does not run", rdv(5) & 1, 0);
    rclk_wired = true;

    printf("INTR (p.5)\n");
    wr_cycle(1, 0x02);
    clk(4);
    ck("THRE enabled: INTR high", top->intr);
    rdv(2);
    clk(2);
    ck("IIR read: INTR low", !top->intr);

    printf("tb_ns16550_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
