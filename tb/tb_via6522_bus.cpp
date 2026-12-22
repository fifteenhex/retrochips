// tb_via6522_bus.cpp - the 6522 behind its PHI2 bus protocol.
//
//     make check-via6522_bus
//
// The 6522 data sheet's bus cycle: select and R/W set up while PHI2 is
// low, data valid while PHI2 is high, the access completes on PHI2's
// falling edge; D7..D0 driven only during PHI2 high of a selected read;
// the chip is selected only with CS1 high AND /CS2 low. Here PHI2 is
// eight core clocks long (four low, four high).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vvia6522_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vvia6522_bus *top;
static int fails, checks;
static bool drove_while_low, drove_unselected;

static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static void clk() {
    top->pa_in = 0xff; top->pb_in = 0xff;
    top->ca1 = 1; top->ca2_in = 1; top->cb1_in = 1; top->cb2_in = 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}

// One bus cycle. Returns what was on D7..0 at the end of PHI2 high.
static uint8_t cycle(bool sel, bool cs2_n_low, bool rw, int rs, uint8_t d) {
    top->cs1 = sel; top->cs2_n = cs2_n_low ? 0 : 1;
    top->rw = rw; top->rs = rs; top->d_in = d;
    top->phi2 = 0;
    for (int i = 0; i < 4; i++) {
        clk();
        if (top->d_oe) drove_while_low = true;
    }
    top->phi2 = 1;
    uint8_t v = 0;
    for (int i = 0; i < 4; i++) {
        clk();
        if (top->d_oe && !(sel && cs2_n_low && rw)) drove_unselected = true;
        v = top->d_oe ? top->d_out : 0xee;
    }
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vvia6522_bus;
    top->res_n = 0;
    for (int i = 0; i < 6; i++) cycle(false, true, true, 0, 0);
    top->res_n = 1;
    for (int i = 0; i < 4; i++) cycle(false, true, true, 0, 0);
    drove_while_low = drove_unselected = false;

    cycle(true, true, false, 3, 0x5a);           // DDRA = 5a
    ckv("write then read DDRA over the bus", cycle(true, true, true, 3, 0), 0x5a);
    cycle(true, false, false, 3, 0x11);          // /CS2 high: not selected
    ckv("/CS2 high deselects the chip", cycle(true, true, true, 3, 0), 0x5a);
    cycle(false, true, false, 3, 0x22);          // CS1 low: not selected
    ckv("CS1 low deselects the chip", cycle(true, true, true, 3, 0), 0x5a);
    ckv("an unselected read leaves D undriven",
        cycle(false, true, true, 3, 0), 0xee);
    ckv("D never driven while PHI2 is low", drove_while_low, 0);
    ckv("D never driven on an unselected cycle or a write", drove_unselected, 0);

    // The timers count PHI2 cycles, selected or not. T2 holds N right
    // after the cycle that loads it and reads N-k k cycles later; the
    // read sees the value before its own cycle's decrement. 20 loaded,
    // 10 idle cycles: the read shows 10.
    cycle(true, true, false, 8, 20);
    cycle(true, true, false, 9, 0);
    for (int i = 0; i < 10; i++) cycle(false, true, true, 0, 0);
    ckv("T2 counts one per PHI2 cycle while deselected",
        cycle(true, true, true, 8, 0), 10);

    printf("\ntb_via6522_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
