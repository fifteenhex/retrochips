// tb_z85c30_bus.cpp - the Z85C30 behind its /CE /RD /WR bus.
//
//     make check-z85c30_bus
//
// Every expectation is from the Am85C30 Technical Manual (AMD, 1992):
//   2.3    A//B and D//C latched at the coincidence of /CE with /RD or
//          /WR; /RD and /WR ignored until /CE is low; /INTACK latched by
//          the rising edge of PCLK
//   2.3.1  the bus drivers are on while /CE and /RD are both low; a read
//          with D//C low returns the pointer to zero after it
//   2.3.2  the same for a write
//   2.3.3  while /INTACK is latched low, A//B, D//C and /WR are ignored;
//          /RD falling with an interrupt pending and IEI high is the
//          acknowledge: the vector goes on D7..D0, the IUS bit is set and
//          /INT goes inactive
//   1.5.1  the coincidence of /RD and /WR is a reset
//   fig 3-8 (Zilog TM): WR15 resets to F8 on a hardware reset
// Registers used: WR0 (pointer), WR2 (vector), WR12 (BRG time constant
// low, read back as RR12), WR15/RR15, WR1 D0 (Ext/Status IE), WR9 D3
// (MIE), WR15 D5 (CTS IE); RR0 D5 is the CTS pin inverted.
//
// PCLK is eight core clocks; the core clock is several times every pin.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vz85c30_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vz85c30_bus *top;
static int fails, checks;
static unsigned long long ticks;
static bool drove_unselected;   // D driven with /RD high or /CE high (no INTACK)

static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static int cts_a = 1;

static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        top->pclk = (ticks / 4) & 1;
        top->rtxc = 0;
        top->rxd = 3;
        top->cts_n = (cts_a << 1) | 1;
        top->dcd_n = 3;
        top->trxc_in = 3;
        top->sync_n_in = 3;
        top->iei = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        ticks++;
        bool sel_rd = !top->rd_n && (!top->ce_n || !top->intack_n);
        if (top->d_oe && !sel_rd) drove_unselected = true;
    }
}

static void idle() { top->ce_n = 1; top->rd_n = 1; top->wr_n = 1; }

// A write cycle: A//B and D//C set up, /CE and /WR low for 12 clocks.
static void wr(int ab, int dc, uint8_t d) {
    top->ab = ab; top->dc = dc; top->d_in = d;
    clk(2);
    top->ce_n = 0; top->wr_n = 0;
    clk(12);
    idle();
    clk(40);   // recovery: well over 3.5 PCLKs
}

// A read cycle; returns D7..D0 as seen just before /RD rises, and
// records whether it was stable and driven for the whole strobe.
static bool rd_stable, rd_driven;
static uint8_t rd(int ab, int dc, bool ce = true) {
    top->ab = ab; top->dc = dc;
    clk(2);
    top->ce_n = ce ? 0 : 1; top->rd_n = 0;
    clk(4);                     // synchronisers plus the access
    uint8_t first = top->d_out;
    rd_stable = true; rd_driven = top->d_oe;
    for (int i = 0; i < 10; i++) {
        clk();
        if (top->d_out != first) rd_stable = false;
        if (!top->d_oe) rd_driven = false;
    }
    uint8_t v = top->d_out;
    idle();
    clk(40);
    return v;
}

static void wreg(int ab, int r, uint8_t v) {
    if (r >= 8) wr(ab, 0, (uint8_t)(0x08 | (r & 7)));   // point high
    else if (r) wr(ab, 0, (uint8_t)r);
    wr(ab, 0, v);
}
static uint8_t rreg(int ab, int r) {
    if (r >= 8) wr(ab, 0, (uint8_t)(0x08 | (r & 7)));
    else if (r) wr(ab, 0, (uint8_t)r);
    return rd(ab, 0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vz85c30_bus;
    idle(); top->intack_n = 1; top->ab = 1; top->dc = 0; top->d_in = 0;
    top->por = 1; clk(20); top->por = 0; clk(20);

    printf("write and read through the pointer (2.3.1, 2.3.2)\n");
    wreg(1, 12, 0x5a);
    ckv("WR12A written, RR12A reads it back", rreg(1, 12), 0x5a);
    wreg(0, 12, 0xc3);
    ckv("A//B selects channel B's WR12", rreg(0, 12), 0xc3);
    ckv("and channel A's is untouched", rreg(1, 12), 0x5a);

    printf("drivers on only while /CE and /RD are low (2.3.1)\n");
    drove_unselected = false;
    wr(1, 0, 12);                       // pointer to 12
    uint8_t v = rd(1, 0);
    ckv("read of RR12A after the pointer write", v, 0x5a);
    ckv("D driven for the whole strobe", rd_driven, 1);
    ckv("D never driven outside /CE and /RD", drove_unselected, 0);
    v = rd(1, 0, false);
    ckv("/RD without /CE: D not driven", rd_driven, 0);

    printf("/WR without /CE is no access (2.3)\n");
    wr(1, 0, 12);                       // pointer to 12
    top->ab = 1; top->dc = 0; top->d_in = 0x3c;
    clk(2);
    top->ce_n = 1; top->wr_n = 0;       // /WR alone
    clk(12);
    idle(); clk(40);
    ckv("RR12A unchanged by a /WR with /CE high", rd(1, 0), 0x5a);

    printf("/RD without /CE is no access (2.3)\n");
    wr(1, 0, 12);                       // pointer to 12
    rd(1, 0, false);                    // ignored: the pointer stays
    ckv("pointer survives a /RD with /CE high", rd(1, 0), 0x5a);

    printf("a read holds its value though the pointer returned to 0\n");
    wr(1, 0, 12);
    v = rd(1, 0);
    ckv("RR12A for the whole strobe", rd_stable, 1);
    ckv("value at the end of the strobe is RR12A, not RR0A", v, 0x5a);

    printf("write data as it stands before /WR rises (2.3.2)\n");
    wr(1, 0, 12);
    top->ab = 1; top->dc = 0; top->d_in = 0x11;
    clk(2);
    top->ce_n = 0; top->wr_n = 0;
    clk(6);
    top->d_in = 0x77;
    clk(6);
    idle(); clk(40);
    ckv("the late data is what was written", rreg(1, 12), 0x77);

    printf("A//B latched at the coincidence (2.3.2)\n");
    wr(1, 0, 12);                       // pointer to 12 (shared)
    top->ab = 0; top->dc = 0; top->d_in = 0x99;
    clk(2);
    top->ce_n = 0; top->wr_n = 0;
    clk(4);
    top->ab = 1;                        // A//B changes during the strobe
    clk(8);
    idle(); clk(40);
    ckv("the write went to channel B", rreg(0, 12), 0x99);
    ckv("not to channel A", rreg(1, 12), 0x77);
    wr(1, 0, 12);
    top->ab = 1; top->dc = 0;
    clk(2);
    top->ce_n = 0; top->rd_n = 0;
    clk(4);
    top->ab = 0;
    clk(8);
    v = top->d_out;
    idle(); clk(40);
    ckv("a read latches A//B at the coincidence too", v, 0x77);

    printf("/RD and /WR together are a reset (1.5.1, fig 3-8)\n");
    wreg(1, 15, 0x00);
    ckv("WR15A written 00", rreg(1, 15), 0x00);
    top->ce_n = 1; top->rd_n = 0; top->wr_n = 0;
    clk(12);
    idle(); clk(40);
    ckv("WR15A back to F8 after /RD+/WR", rreg(1, 15), 0xf8);

    printf("interrupt acknowledge (2.3.3)\n");
    wreg(1, 2, 0x6c);                   // vector
    wreg(1, 15, 0x20);                  // CTS IE
    wr(1, 0, 0x10);                     // Reset Ext/Status: open the latches
    wr(1, 0, 0x10);
    wreg(1, 1, 0x01);                   // Ext/Status IE
    wreg(1, 9, 0x08);                   // MIE, vector unmodified
    clk(40);
    ckv("no interrupt before CTS moves", top->int_pull, 0);
    cts_a = 0; clk(80);
    ckv("CTS transition pulls /INT", top->int_pull, 1);
    // /WR during INTACK is ignored
    top->intack_n = 0; clk(16);         // two PCLK rising edges
    top->ab = 1; top->dc = 0; top->d_in = 0x0c;   // would point at 12
    top->ce_n = 0; top->wr_n = 0; clk(12); idle(); clk(8);
    top->ab = 1; top->dc = 1;
    top->rd_n = 0;                      // acknowledge: /RD alone
    clk(6);
    ckv("vector on the bus without /CE", top->d_out, 0x6c);
    ckv("and driven", top->d_oe, 1);
    clk(6);
    idle(); top->intack_n = 1; clk(40);
    ckv("IUS set: /INT released", top->int_pull, 0);
    // Had the /WR been taken, this control read would be RR12A (77);
    // RR0A has Rx Character Available 0, Zero Count 0, Tx Buffer Empty 1.
    v = rd(1, 0);
    ckv("the /WR during INTACK was ignored: RR0A, not RR12A", v & 0x07, 0x04);
    // RR0 D5 is the CTS pin inverted, latched at the transition.
    ckv("RR0A D5 = 1: /CTSA went low", v & 0x20, 0x20);

    printf("tb_z85c30_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
