// tb_mc6840_bus.cpp - the MC6840 behind its pins: the E-clocked bus,
// /RESET, and the timer clock and gate pins as levels.
//
//     make check-mc6840_bus
//
// From the user's manual (MC6840UM; "p." is its chapter-page): selects,
// RS and R/W set up before E rises, write data set up before E falls and
// held after it, so a write is taken as E falls (Figure 2-5, p.2-5); read
// data driven while E is high and released after it falls (p.2-6); the
// chip is selected with CS1 high and /CS0 low (p.2-4, Figure 2-4); /RESET
// is active low (p.2-9); E is every timer's internal clock (p.3-4); /IRQ
// low when the composite interrupt is set (p.3-10). Here E is eight core
// clocks long (four low, four high).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc6840_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vmc6840_bus *top;
static int fails, checks;
static bool drove_while_low, drove_unselected;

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

static void clk() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}
static void idle(int n) { for (int i = 0; i < n; i++) clk(); }

// One bus cycle. Returns D7..0 at the end of E high (0xee if undriven).
// `d2`, if not negative, replaces the write data half way through E high.
static uint8_t cycle(bool cs0_n, bool cs1, bool rw, int rs, uint8_t d, int d2 = -1) {
    top->cs0_n = cs0_n; top->cs1 = cs1;
    top->rw = rw; top->rs = rs; top->d_in = d;
    top->e = 0;
    for (int i = 0; i < 4; i++) {
        clk();
        if (top->d_oe) drove_while_low = true;
    }
    top->e = 1;
    uint8_t v = 0;
    for (int i = 0; i < 4; i++) {
        if (i == 2 && d2 >= 0) top->d_in = d2;
        clk();
        if (top->d_oe && !(!cs0_n && cs1 && rw)) drove_unselected = true;
        v = top->d_oe ? top->d_out : 0xee;
    }
    top->e = 0;          // E falls on the next core clock, whatever follows
    return v;
}
static void wr(int rs, uint8_t d) { cycle(0, 1, 0, rs, d); }
static uint8_t rd(int rs) { return cycle(0, 1, 1, rs, 0); }
static void nop(int n = 1) { for (int i = 0; i < n; i++) cycle(1, 0, 1, 0, 0); }
// nop(n), then E low long enough for the last falling edge to be taken
static void nopw(int n) { nop(n); idle(4); }
static unsigned counter(int t) { unsigned h = rd(2 * t); return h << 8 | rd(2 * t + 1); }
static void reset() {
    top->reset_n = 0;
    nop(2);
    top->reset_n = 1;
    nop(1);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc6840_bus;
    top->c_n = 7; top->g_n = 0;
    top->reset_n = 1;
    idle(8);
    reset();
    drove_while_low = drove_unselected = false;

    // /RESET: latches $FFFF, timers preset (p.3-1)
    ckv("after /RESET: counter 1 = $FFFF", counter(1), 0xffff);
    ckv("status clear", rd(1), 0);

    // selection: CS1 high and /CS0 low
    wr(2, 0x12); wr(3, 0x34);
    ckv("selected latch write", counter(1), 0x1234);
    cycle(1, 1, 0, 3, 0x55);
    ckv("/CS0 high deselects", counter(1), 0x1234);
    cycle(0, 0, 0, 3, 0x55);
    ckv("CS1 low deselects", counter(1), 0x1234);
    ckv("an unselected read leaves D undriven", cycle(1, 1, 1, 2, 0), 0xee);
    ckv("D never driven while E is low", drove_while_low, 0);
    ckv("D never driven on an unselected cycle or a write", drove_unselected, 0);

    // write data is taken as E falls: data changed half way through E high
    cycle(0, 1, 0, 3, 0x11, 0x22);
    ckv("write data as it stands when E falls", counter(1), 0x1222);

    // E is the internal clock: N = 3, continuous, output enabled; O1 has
    // (N+1) = 4 E cycles per half period
    reset();
    wr(2, 0); wr(3, 3);
    wr(1, 0x01);
    wr(0, 0x82);                         // CR1: go, the initialisation E
    int changes[8], n = 0, k = 0, last = 0;
    for (k = 1; k <= 20 && n < 8; k++) {
        nopw(1);
        if ((int)(top->o & 1) != last) { last = top->o & 1; changes[n++] = k; }
    }
    ck("O1 changes every N+1 = 4 E cycles", n >= 4 && changes[0] == 4 &&
       changes[1] == 8 && changes[2] == 12 && changes[3] == 16);

    // /IRQ and the falling edge: a flag, then a latch write (CR14 = 0)
    // clears it, when E falls
    reset();
    wr(2, 0); wr(3, 1);
    wr(1, 0x01);
    wr(0, 0x42);                         // CR1: interrupt enabled, internal clock
    nop(3);
    ckv("time out: /IRQ pulled", top->irq_pull, 1);
    idle(4);
    top->g_n = 1;                        // stop timer 1
    nop(2);
    wr(2, 0);
    top->cs0_n = 0; top->cs1 = 1; top->rw = 0; top->rs = 3; top->d_in = 9;
    top->e = 0; idle(4);
    top->e = 1; idle(12);
    ckv("latch write: nothing yet while E is high", top->irq_pull, 1);
    top->e = 0; idle(4);
    ckv("... flag cleared when E falls", top->irq_pull, 0);
    top->cs1 = 0;
    top->g_n = 0;

    // read data driven while E is high: the status register
    nop(12);
    ckv("read of status while E is high", rd(1), 0x81);

    // /C1: external clock, counted at E. N = 1: two clock cycles.
    reset();
    wr(2, 0); wr(3, 1);
    wr(1, 0x01);
    wr(0, 0x40);                         // CR1: external clock, interrupt
    nop(4);
    ckv("no /C1 transitions: no count", top->irq_pull, 0);
    // a /C1 pulse that is over before E falls is not seen
    for (int i = 0; i < 4; i++) {
        top->cs1 = 0; top->e = 1; idle(1);
        top->c_n = 6; idle(1); top->c_n = 7; idle(5);
        top->e = 0; idle(4);
    }
    ckv("short /C1 pulses inside E high: no count", counter(1), 1);
    // pins change only while E is low and settled, never with its edge
    idle(4);
    top->c_n = 6; nopw(2); top->c_n = 7; nopw(2);
    ckv("one /C1 cycle: no time out", top->irq_pull, 0);
    top->c_n = 6; nopw(2); top->c_n = 7; nopw(2);
    ckv("two /C1 cycles (N+1): time out, /IRQ", top->irq_pull, 1);

    // /G1: continuous mode counts only while the gate is low (p.3-5)
    reset();
    wr(2, 0); wr(3, 9);
    wr(1, 0x01);
    idle(4);
    top->g_n = 1;
    wr(0, 0x42);
    nopw(20);
    ckv("gate high: no time out", top->irq_pull, 0);
    top->g_n = 0;
    nopw(10);                            // the first E is the falling gate
    ckv("gate low: no time out 9 E after the falling gate", top->irq_pull, 0);
    nopw(1);
    ckv("... time out at the 10th (N+1)", top->irq_pull, 1);

    printf("tb_mc6840_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
