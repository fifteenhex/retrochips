// tb_mk48t02_bus.cpp - the MK48T02 behind its asynchronous SRAM bus.
//
//     make check-mk48t02_bus
//
// The cycles are the data sheet's ([DS88] = SGS-Thomson MK48T02/12(B),
// June 1988, p. 1 truth table, pp. 3-4 READ MODE and WRITE MODE, Figures
// 3 and 4): a read is E low with W high, the outputs driven while G is
// low too; a write is E and W both low, begun by the later falling edge
// and ended by the earlier rising edge of the two, the data taken at that
// end (tDH = 0 ns); G is a don't-care in a write, and W low turns the
// outputs off. Core clocks per phase: 4 for set-up, 8 for a strobe.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmk48t02_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vmk48t02_bus *top;
static int fails, checks;
static bool drove_bad;        // drove DQ when the pins did not ask for it

static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}
static void pins_check() {
    bool rd = !top->e_n && !top->g_n && top->w_n && top->vcc_ok;
    if (top->dq_oe && !rd) drove_bad = true;
}
static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        pins_check();
        top->osc_en = 0;
    }
}
static void idle() { top->e_n = 1; top->g_n = 1; top->w_n = 1; top->eval(); pins_check(); clk(4); }

// E-controlled write: W low first, E pulses; the data change at the
// strobe's start and again half way (only the last value counts), and
// are replaced the instant E rises (tDH = 0).
static void wr_e(unsigned a, uint8_t d, bool g_low = false) {
    top->a = a; top->w_n = 0; top->g_n = !g_low; top->dq_in = (uint8_t)~d;
    top->eval(); pins_check(); clk(4);
    top->e_n = 0; clk(4);
    top->dq_in = d; clk(4);
    top->e_n = 1; top->dq_in = (uint8_t)~d; top->a = a ^ 0x7ff;  // tDH = 0: changes at the end
    top->eval(); pins_check();
    clk(4);
    idle();
}
// W-controlled write: E low first, W pulses.
static void wr_w(unsigned a, uint8_t d) {
    top->a = a; top->e_n = 0; top->g_n = 1; top->dq_in = d;
    top->eval(); pins_check(); clk(4);
    top->w_n = 0; clk(8);
    top->w_n = 1; top->dq_in = (uint8_t)~d; top->a = a ^ 0x7ff;
    top->eval(); pins_check();
    clk(4);
    idle();
}
// read: E and G low, W high; returns DQ at the end, 0xee if undriven
static unsigned rd(unsigned a) {
    top->a = a; top->e_n = 0; top->g_n = 0; top->w_n = 1;
    top->eval(); pins_check(); clk(8);
    unsigned v = top->dq_oe ? top->dq_out : 0xee;
    idle();
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmk48t02_bus;
    top->vcc_ok = 1; top->bat_ok = 1;
    top->e_n = 1; top->g_n = 1; top->w_n = 1;
    top->por = 1; clk(4); top->por = 0; clk(4);
    drove_bad = false;

    printf("writes and reads ([DS88] pp. 3-4)\n");
    wr_e(0x123, 0x5a);
    ckv("E-controlled write, then read", rd(0x123), 0x5a);
    wr_w(0x124, 0xa5);
    ckv("W-controlled write, then read", rd(0x124), 0xa5);
    ckv("the first byte untouched by the second write", rd(0x123), 0x5a);
    ckv("the address changing after the end of a write wrote nothing there",
        rd(0x123 ^ 0x7ff), 0x00);
    wr_e(0x125, 0x3c, true);
    ckv("G is a don't-care in a write (G low throughout)", rd(0x125), 0x3c);
    ckv("A10 is decoded", rd(0x523), 0x00);
    wr_e(0x7ff, 0x99);
    ckv("the year register through the bus", rd(0x7ff), 0x99);

    printf("ripple-through read and output control\n");
    top->a = 0x123; top->e_n = 0; top->g_n = 0; top->w_n = 1; top->eval(); clk(8);
    unsigned v1 = top->dq_oe ? top->dq_out : 0xee;
    top->a = 0x124; top->eval(); clk(8);
    unsigned v2 = top->dq_oe ? top->dq_out : 0xee;
    ckv("E held low: the data follow the address (first)", v1, 0x5a);
    ckv("E held low: the data follow the address (second)", v2, 0xa5);
    top->g_n = 1; top->eval();
    ckv("G high releases DQ at once", top->dq_oe, 0);
    top->g_n = 0; top->eval(); clk(2);
    ckv("G low again: driven", top->dq_oe, 1);
    top->dq_in = 0x00; top->w_n = 0; top->eval();
    ckv("W low turns the outputs off at once (tWEZ)", top->dq_oe, 0);
    clk(4);
    top->w_n = 1; top->eval(); clk(4);
    top->e_n = 1; top->eval();
    ckv("E high releases DQ at once", top->dq_oe, 0);
    idle();
    ckv("the W pulse with E and G low was a write (data were 0x00)", rd(0x124), 0x00);

    printf("power-fail deselect ([DS88] p. 7)\n");
    top->vcc_ok = 0; clk(4);
    wr_e(0x126, 0x77);
    ckv("below VPFD a read drives nothing", rd(0x123), 0xee);
    top->vcc_ok = 1; clk(4);
    ckv("below VPFD the write did not land", rd(0x126), 0x00);
    top->a = 0x123; top->e_n = 0; top->g_n = 0; top->eval(); clk(8);
    top->vcc_ok = 0; top->eval();
    ckv("Vcc falling during a read releases DQ at once", top->dq_oe, 0);
    top->vcc_ok = 1; idle(); clk(4);

    ckv("DQ never driven outside E low, G low, W high", drove_bad, 0);

    printf("the clock through the bus\n");
    wr_w(0x7f8, 0x80);
    wr_w(0x7f9, 0x41); wr_w(0x7fa, 0x07); wr_w(0x7fb, 0x15);
    wr_w(0x7f8, 0x00);
    // 32768 oscillator periods, one every 3 core clocks
    for (int i = 0; i < 32768; i++) { top->osc_en = 1; clk(); clk(2); }
    ckv("one second later: 15:07:42", (rd(0x7fb) << 16) | (rd(0x7fa) << 8) | rd(0x7f9),
        0x150742);
    wr_w(0x7f8, 0x40);
    ckv("the Read bit written through the bus", rd(0x7f8), 0x40);
    wr_w(0x7f8, 0x00);

    printf("tb_mk48t02_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
