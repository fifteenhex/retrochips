// tb_ym2149_bus.cpp - the YM2149 behind its BDIR/BC2/BC1 bus, CLOCK, /SEL
// and /RESET pins.
//
//     make check-ym2149_bus
//
// Expectations from the Yamaha YM2149 data sheet (LSI-2121492): the bus
// decode (Table 1, p. 3), the modes (pp. 3-4), the address and data
// timing (p. 10, Figs. 5-9), /SEL and CLOCK (p. 3), /RESET (p. 3), chip
// select (pp. 4-5). Written out where used, none copied from a run.
//
// Time: the core clock. CLOCK is driven as a square wave of CK core
// clocks; every bus phase lasts PH core clocks, well over the SETTLE (3)
// clocks a mode needs to count.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vym2149_bus.h"
#include "verilated.h"
#include <cstdio>

static Vym2149_bus *top;
static int fails, checks;
static long now;
static const int CK = 6;    // CLOCK period in core clocks
static const int PH = 10;   // bus phase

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
static bool clock_run = false;
static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        if (clock_run) top->clock = (now % CK) < CK / 2;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        now++;
    }
}
static void bus(int d, int c2, int c1) { top->bdir = d; top->bc2 = c2; top->bc1 = c1; top->eval(); }
static void idle(int n = PH) { bus(0, 0, 0); clk(n); }

// address mode by one of Table 1's three codes, then inactive
static void addr(int a, int code = 1, int a8 = 1, int a9_n = 0) {
    top->da_in = a; top->a8 = a8; top->a9_n = a9_n;
    bus(code >> 2 & 1, code >> 1 & 1, code & 1);
    clk(PH);
    idle();
}
static void wdata(int v) { top->da_in = v; bus(1, 1, 0); clk(PH); idle(); }
static int rdata(bool *oe) {
    bus(0, 1, 1); clk(PH);
    int v = top->da_out; *oe = top->da_oe;
    idle();
    return v;
}
static void wr(int r, int v) { addr(r); wdata(v); }
static int rd(int r) { bool oe; addr(r); int v = rdata(&oe); return oe ? v : -1; }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vym2149_bus;
    top->sel_n = 1; top->a8 = 1; top->a9_n = 0;
    top->ioa_in = 0xff; top->iob_in = 0xff;
    top->reset_n = 0; idle(8); top->reset_n = 1; idle(8);

    printf("bus decode (Table 1, p. 3)\n");
    // the three address codes: 001, 100, 111
    // each code latches a different register, so a dead code would leave
    // the write in the register before
    for (int code : {1, 4, 7}) {
        int r = code == 1 ? 2 : code == 4 ? 4 : 11;
        addr(r, code); wdata(0x40 + code);
        char b[60]; snprintf(b, sizeof b, "address code %d%d%d latches R%d", code >> 2, code >> 1 & 1, code & 1, r);
        ckv(b, rd(r), 0x40 + code);
    }
    ck("and nothing else was written (R0)", rd(0) == 0);
    wr(2, 0x22);
    // the inactive codes: 000, 010, 101 neither write nor drive
    for (int code : {0, 2, 5}) {
        addr(2);
        top->da_in = 0x99; bus(code >> 2 & 1, code >> 1 & 1, code & 1); clk(PH);
        bool drv = top->da_oe;
        idle();
        char b[80]; snprintf(b, sizeof b, "code %d%d%d is inactive: no write, bus not driven",
                             code >> 2, code >> 1 & 1, code & 1);
        ck(b, !drv && rd(2) == 0x22);
    }
    {
        bool oe;
        addr(2);
        bus(0, 1, 1); top->eval();
        ck("read (011): not driven before the mode has settled", !top->da_oe);
        clk(PH);
        ck("read (011): driven once it has", top->da_oe);
        ckv("with R2", top->da_out, 0x22);
        bus(0, 0, 0);
        ck("released as soon as the pins leave read (tTS)", !top->da_oe);
        clk(PH);
        rdata(&oe);
        ck("110 writes, 011 reads: round trip", rd(2) == 0x22 && oe);
    }

    printf("timing (p. 10, Figs. 7-8: taken at the END of the mode)\n");
    {
        // the address changes inside the address mode: the last value counts
        top->da_in = 0x03; top->a8 = 1; top->a9_n = 0; bus(0, 0, 1); clk(PH);
        top->da_in = 0x02; clk(PH);
        // the lines end the mode and the address goes away on the same clock
        top->da_in = 0x05; bus(0, 0, 0); clk(PH);
        wdata(0x5a);
        ckv("address latched as the mode ended (R2)", rd(2), 0x5a);
        ck("not the address from after it (R5 unwritten)", rd(5) == 0);
        ck("nor from early in it (R3 unwritten)", rd(3) == 0);
        // write data: the value as the mode ends
        addr(4);
        top->da_in = 0x11; bus(1, 1, 0); clk(PH);
        top->da_in = 0x44; clk(PH);
        top->da_in = 0x77; bus(0, 0, 0); clk(PH);
        ckv("write data taken as the write mode ended", rd(4), 0x44);
    }

    printf("bus control switching (Fig. 5: tBD <= 50 ns between the lines)\n");
    {
        // From inactive to write, BDIR leads BC2 by three core clocks, so the
        // lines pass through 100 = address with the DATA on DA7..DA0.
        // The chip must not take the data for an address (UNVERIFIED how
        // it filters; the specification allows the skew).
        addr(1); wdata(0x00);
        addr(0);
        top->da_in = 0x0c;
        bus(1, 0, 0); clk(3);   // SETTLE clocks: 50 ns at 60 MHz
        bus(1, 1, 0); clk(PH);
        idle();
        ckv("the write went to R0, the latched register", rd(0), 0x0c);
        ckv("RC was not addressed by the transient", rd(12), 0);
        // and back: write -> inactive through 111 (address)
        addr(1);
        top->da_in = 0x0d; bus(1, 1, 0); clk(PH);
        bus(1, 1, 1); clk(3);
        bus(0, 0, 0); clk(PH);
        ckv("leaving write through 111 still writes R1", rd(1), 0x0d);
        ckv("and RD was not addressed", rd(13), 0);
    }

    {
        // the shortest mode that counts: SETTLE + 1 = 4 clocks. Its own
        // address must be latched, not what was on DA7..DA0 before it.
        wr(7, 0x00);
        top->da_in = 0x07; bus(0, 0, 0); clk(PH);
        top->da_in = 0x06; bus(0, 0, 1); clk(4);
        top->da_in = 0x07; bus(0, 0, 0); clk(PH);
        wdata(0x2a);
        ckv("an address mode of 4 clocks latches its own address (R6)", rd(6), 0x0a);
        ckv("R7 untouched", rd(7), 0x00);
    }

    printf("chip select pins (pp. 4-5)\n");
    {
        bool oe;
        wr(6, 0x15);
        addr(6, 1, 0, 0); rdata(&oe);
        ck("A8 low: the bus stays high impedance", !oe);
        addr(6, 1, 1, 1); rdata(&oe);
        ck("/A9 high: not selected", !oe);
        addr(0x16); rdata(&oe);
        ck("DA4 set: not selected", !oe);
        addr(6); int v = rdata(&oe);
        ck("A8 high, /A9 low, DA7..4 = 0: selected", oe && v == 0x15);
    }

    printf("CLOCK and /SEL (p. 3, p. 5: fT = fMaster / 16 TP)\n");
    {
        clock_run = true;
        wr(8, 15); wr(7, 0x3e); wr(0, 2); wr(1, 0);
        // half period 8 TP = 16 master clocks = 16 CLOCKs = 96 core clocks
        auto half = [] {
            int v = top->lvl_a; long t0 = now;
            while (top->lvl_a == v && now - t0 < 5000) clk();
            v = top->lvl_a; t0 = now;
            while (top->lvl_a == v && now - t0 < 5000) clk();
            return now - t0;
        };
        ckv("/SEL high: 16 CLOCK periods (96 core clocks)", half(), 16 * CK);
        top->sel_n = 0;
        half();
        ckv("/SEL low: 32 CLOCK periods", half(), 32 * CK);
        top->sel_n = 1;
        half();
        clock_run = false;
    }

    printf("/RESET and the ports\n");
    {
        top->reset_n = 0; idle(4); top->reset_n = 1; idle(4);
        ck("/RESET: R0 and R8 back to 0", rd(0) == 0 && rd(8) == 0);
        top->ioa_in = 0x3c; idle(4);
        ckv("port A pins read through RE (input after reset)", rd(14), 0x3c);
        wr(7, 0x80); wr(15, 0xa5);
        ck("port B driven with RF", top->iob_oe == 0xff && top->iob_out == 0xa5);
        ck("port A still an input", top->ioa_oe == 0);
    }

    top->final();
    delete top;
    printf("tb_ym2149_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
