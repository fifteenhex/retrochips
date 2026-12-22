// tb_i8042_bus.cpp - the 8042 behind its pins: the asynchronous host
// bus, the crystal divided into instruction cycles, /RESET, and which
// port pin carries which signal.
//
//     make check-i8042_bus
//
// Expectations from the UPI-41A User's Manual (UPI: table 2-4 p. 2-15,
// the divide-by-15 on p. 2-8), the W83C42 data sheet (W: pin description
// pp. 3-4) and IBM's PS/2 reference (PS2: output port p. 9, input port
// p. 8, the commands pp. 10-13). The core's own behaviour is
// tb_i8042's business; this checks the wiring around it.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8042_bus.h"
#include "verilated.h"
#include <cstdio>

static Vi8042_bus *top;
static int fails, checks;
static long xperiods;           // XIN periods so far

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

// The board: each PS/2 line is the wired-AND of the controller's port 2
// output and whatever outside holds it (1 = nothing). P1 bits 7..2 are
// straps.
static int ext_kclk = 1, ext_kdat = 1, ext_aclk = 1, ext_adat = 1;
static unsigned straps = 0xfc;
static void board() {
    unsigned p2 = top->p2;
    top->t0 = ext_kclk && (p2 >> 6 & 1);
    top->t1 = ext_aclk && (p2 >> 3 & 1);
    top->p1 = (straps & 0xfc) | ((ext_adat && (p2 >> 2 & 1)) << 1) |
              (ext_kdat && (p2 >> 7 & 1));
}

// Four core clocks per XIN period: XIN high for two, low for two.
static int phase;
static void clk1() {
    board();
    top->xin = phase < 2;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (++phase == 4) { phase = 0; xperiods++; }
}
static void clks(int n) { for (int i = 0; i < n; i++) clk1(); }
static void xp(int n) { clks(4 * n); }          // XIN periods

// Bus cycles: strobes held low for 6 core clocks, as an ISA cycle is
// long against a fast core clock.
static unsigned bus_rd(int a0) {
    top->a0 = a0; top->cs_n = 0; clks(1);
    top->rd_n = 0; clks(6);
    unsigned v = top->d_out;
    bool oe = top->d_oe;
    top->rd_n = 1; clks(1);
    top->cs_n = 1; clks(4);
    return oe ? v : 0x100;   // 0x100: nothing driven
}
static void bus_wr(int a0, unsigned v) {
    // data need only be valid 50 ns before /WR RISES (W83C42 T7): put
    // junk on the bus as /WR falls and the byte two clocks later
    top->a0 = a0; top->cs_n = 0; top->d_in = 0x5a ^ v; clks(1);
    top->wr_n = 0; clks(2);
    top->d_in = v; clks(4);
    // data and address hold time 0 (W83C42 T5, T8): both change with /WR
    top->wr_n = 1; top->d_in = 0xee; top->a0 = !a0; clks(1);
    top->cs_n = 1; clks(4);
}
static int wait_obf() {
    for (int i = 0; i < 400; i++) {
        if (bus_rd(1) & 1) return i;
        xp(1);
    }
    return -1;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8042_bus;
    top->cs_n = 1; top->rd_n = 1; top->wr_n = 1;
    top->reset_n = 0; xp(20);
    top->reset_n = 1; xp(20);

    printf("host bus (UPI table 2-4)\n");
    top->a0 = 1; top->cs_n = 1; top->rd_n = 0; clks(4);
    ck("/CS high: D7..D0 not driven (UPI table 2-4)", !top->d_oe);
    top->rd_n = 1; top->cs_n = 0; clks(4);
    ck("/CS low, /RD high: not driven", !top->d_oe);
    top->cs_n = 1; clks(4);
    ckv("status after /RESET: OBF, IBF, F0, F1 clear (UPI p. 2-14)", bus_rd(1) & 0x0f, 0);

    bus_wr(1, 0xaa);
    ck("AA through the pins: OBF (PS2 p. 7)", wait_obf() >= 0);
    ckv("A0 = 1 reads status: OBF, F1 = command (UPI p. 2-15)", bus_rd(1) & 0x0b, 0x09);
    ckv("A0 = 0 reads the output buffer: 55 (AT p. 1-52)", bus_rd(0), 0x55);
    ckv("OBF cleared by that read (UPI p. 2-15)", bus_rd(1) & 1, 0);
    bus_wr(1, 0xaa);
    wait_obf();
    top->a0 = 0; top->rd_n = 0; clks(8); top->rd_n = 1; clks(8);
    ckv("/RD with /CS high: OBF stays (UPI table 2-4, 'disable DBB')", bus_rd(1) & 1, 1);
    bus_rd(0);
    bus_wr(1, 0x60);
    xp(40);
    bus_wr(0, 0x45);   // the command byte, written as data
    xp(40);
    ckv("A0 = 0 write: F1 = data (UPI p. 2-15)", bus_rd(1) & 0x08, 0);
    bus_wr(1, 0x20);
    wait_obf();
    ckv("60 then 20 through the pins: the byte written, latched while /WR was low",
        bus_rd(0), 0x45);

    printf("crystal: one tick per 15 XIN periods (UPI p. 2-8)\n");
    // FE pulses P20 for PULSE_TICKS = 5 instruction cycles (about 6 us
    // at 12 MHz, AT p. 1-54): 75 XIN periods.
    bus_wr(1, 0xfe);
    long low = 0;
    for (int i = 0; i < 400; i++) { xp(1); low += !(top->p2 & 1); }
    ckv("P20 pulsed low for 5 x 15 XIN periods", low, 75);

    printf("port pins\n");
    bus_wr(1, 0xd1); xp(40); bus_wr(0, 0xfd); xp(40);
    ckv("D1 FD: P21 (gate A20) low (W p. 3, PS2 p. 9)", top->p2 & 0x02, 0);
    ckv("  P20 (reset) high", top->p2 & 0x01, 1);
    bus_wr(1, 0xd1); xp(40); bus_wr(0, 0xff); xp(40);
    bus_wr(1, 0xad); xp(40);
    ckv("AD: P26 (keyboard clock out) low (W p. 4, PS2 p. 9)", top->p2 & 0x40, 0);
    ckv("  P23 (aux clock out) high", top->p2 & 0x08, 0x08);
    bus_wr(1, 0xae); xp(40); bus_wr(1, 0xa7); xp(40);
    ckv("A7: P23 (aux clock out) low (PS2 p. 9)", top->p2 & 0x08, 0);
    ckv("  P26 high", top->p2 & 0x40, 0x40);
    bus_wr(1, 0xa8); xp(40);
    straps = 0x5c; ext_kdat = 0;   // P10 low: keyboard data line low
    xp(60);
    bus_wr(1, 0xc0);
    wait_obf();
    ckv("C0 reads port 1's pins (PS2 p. 8)", bus_rd(0), 0x5e);
    straps = 0xfc; ext_kdat = 1;
    bus_wr(1, 0x60); xp(40); bus_wr(0, 0x01); xp(40);
    bus_wr(1, 0xd2); xp(40); bus_wr(0, 0x12);
    wait_obf();
    ckv("D2 with IRQ1 enabled: P24 high (W p. 4: OBF interrupt)", top->p2 & 0x10, 0x10);
    ckv("  P25 low", top->p2 & 0x20, 0);
    bus_rd(0); xp(2);
    ckv("read: P24 low again", top->p2 & 0x10, 0);
    // The keyboard clock is read on T0: hold it low with the keyboard
    // released and the interface test reports clock stuck low (AT p. 1-52)
    ext_kclk = 0; xp(60);
    bus_wr(1, 0xab);
    wait_obf();
    ckv("AB with T0 held low: 01, so T0 is the keyboard clock", bus_rd(0), 0x01);
    ext_kclk = 1;
    ext_aclk = 0; xp(60);
    bus_wr(1, 0xa9);
    wait_obf();
    ckv("A9 with T1 held low: 01, so T1 is the aux clock (PS2 p. 13)", bus_rd(0), 0x01);
    ext_aclk = 1;
    ext_adat = 0; xp(60);
    bus_wr(1, 0xa9);
    wait_obf();
    ckv("A9 with P11 held low: 03, so P11 is the aux data line", bus_rd(0), 0x03);
    ext_adat = 1;
    bus_wr(1, 0xa9);
    wait_obf();
    ckv("A9 with the lines free: 00, so P23 and P22 drive T1 and P11", bus_rd(0), 0x00);

    top->reset_n = 0; xp(20);
    ckv("/RESET: status clear again", bus_rd(1) & 0x0f, 0);
    top->reset_n = 1; xp(20);

    delete top;
    printf("tb_i8042_bus: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
