/*
 * test_mc6840.c - checks the LIBRARY: that retrochips_mc6840.h's calls
 * reach the verilated MC6840 the way the header says (an access is one E
 * tick and counts on the internal clock, peek has no side effect, the
 * clock and gate pins, the clock ratio, outputs and /IRQ). The chip's
 * behaviour is tb/tb_mc6840's business. Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc6840.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static void latch(RetrochipsMc6840 *t, int timer, unsigned v) {
    retrochips_mc6840_write(t, 2 * timer, v >> 8);
    retrochips_mc6840_write(t, 2 * timer + 1, v & 0xff);
}

int main(void) {
    RetrochipsMc6840 *t = retrochips_mc6840_new();

    /* reset: latches $FFFF, timers held */
    ck("reset: status clear", retrochips_mc6840_peek(t, 1), 0);
    ck("reset: counter 1 MSB $FF", retrochips_mc6840_read(t, 2), 0xff);
    ck("reset: LSB buffer $FF", retrochips_mc6840_read(t, 3), 0xff);

    /* timer 1 on E, N = 9, interrupt enabled, output enabled */
    uint64_t t0 = retrochips_mc6840_ticks(t);
    latch(t, 1, 9);
    ck("an access is one E tick", (unsigned)(retrochips_mc6840_ticks(t) - t0), 2);
    retrochips_mc6840_write(t, 1, 0x01);
    retrochips_mc6840_write(t, 0, 0xc2);        /* CR1: go; this E initialises */
    retrochips_mc6840_tick(t, 9);
    ck("no interrupt after N E", (unsigned)retrochips_mc6840_irq(t), 0);
    ck("peek of the counter: 0", retrochips_mc6840_peek(t, 2), 0);
    retrochips_mc6840_tick(t, 1);
    ck("interrupt at N+1 E", (unsigned)retrochips_mc6840_irq(t), 1);
    ck("O1 high after the first time out", retrochips_mc6840_outputs(t), 1);
    ck("peek of status has no side effect", retrochips_mc6840_peek(t, 1), 0x81);
    retrochips_mc6840_read(t, 2);
    ck("counter read alone does not clear", (unsigned)retrochips_mc6840_irq(t), 1);
    retrochips_mc6840_read(t, 1);
    retrochips_mc6840_read(t, 2);
    ck("status then counter read clears", (unsigned)retrochips_mc6840_irq(t), 0);

    /* timer 2 on /C2 driven by hand: N = 2, three falling edges */
    latch(t, 2, 2);
    retrochips_mc6840_write(t, 1, 0x41);        /* CR2: external clock, IRQ */
    for (int i = 0; i < 2; i++) {
        retrochips_mc6840_set_clock(t, 2, 0); retrochips_mc6840_tick(t, 1);
        retrochips_mc6840_set_clock(t, 2, 1); retrochips_mc6840_tick(t, 1);
    }
    ck("two /C2 cycles: no flag", retrochips_mc6840_peek(t, 1) & 2, 0);
    retrochips_mc6840_set_clock(t, 2, 0); retrochips_mc6840_tick(t, 1);
    retrochips_mc6840_set_clock(t, 2, 1); retrochips_mc6840_tick(t, 1);
    ck("third /C2 cycle: timer 2 flag", retrochips_mc6840_peek(t, 1) & 2, 2);

    /* gate: timer 1 stops with /G1 high, a falling /G1 initialises */
    retrochips_mc6840_read(t, 1);
    retrochips_mc6840_read(t, 4);               /* clear timer 2 */
    retrochips_mc6840_write(t, 1, 0x01);        /* timer 2 off the interrupt */
    retrochips_mc6840_set_gate(t, 1, 1);
    retrochips_mc6840_tick(t, 1);
    retrochips_mc6840_read(t, 1);
    retrochips_mc6840_read(t, 2);
    ck("timer 1 flag clear", retrochips_mc6840_peek(t, 1) & 1, 0);
    retrochips_mc6840_tick(t, 50);
    ck("gate high: no time out", retrochips_mc6840_peek(t, 1) & 1, 0);
    retrochips_mc6840_set_gate(t, 1, 0);
    retrochips_mc6840_tick(t, 10);              /* the falling-gate E and 9 more */
    ck("gate low: no time out N E after the falling gate", retrochips_mc6840_peek(t, 1) & 1, 0);
    retrochips_mc6840_tick(t, 1);
    ck("... time out at N+1", retrochips_mc6840_peek(t, 1) & 1, 1);

    /* clock ratio: /C3 at E / 4, N = 4: a time out every 5 x 4 = 20 E */
    retrochips_mc6840_reset(t);
    latch(t, 3, 4);
    retrochips_mc6840_write(t, 0, 0x80);        /* CR3: external clock, output */
    retrochips_mc6840_write(t, 1, 0x01);
    retrochips_mc6840_set_clock_ratio(t, 3, 1, 4);
    retrochips_mc6840_write(t, 0, 0x00);        /* CR1: go */
    unsigned changes = 0, last = 0;
    for (int i = 0; i < 200; i++) {
        retrochips_mc6840_tick(t, 1);
        unsigned o = retrochips_mc6840_outputs(t) >> 2 & 1;
        if (o != last) { changes++; last = o; }
    }
    ck("/C3 at E/4, N = 4: O3 changes every 20 E (10 in 200)", changes, 10);
    retrochips_mc6840_set_clock_ratio(t, 3, 0, 1);

    /* cost: all three timers on E */
    retrochips_mc6840_reset(t);
    retrochips_mc6840_write(t, 0, 0x82);
    retrochips_mc6840_write(t, 1, 0x83);
    retrochips_mc6840_write(t, 0, 0x82);
    const uint64_t N = 2000000;
    double a = now();
    retrochips_mc6840_tick(t, N);
    double b = now();
    printf("  cost: %.1f ns per E tick, three timers running\n", (b - a) * 1e9 / N);
    retrochips_mc6840_set_clock_ratio(t, 1, 1, 4);
    retrochips_mc6840_write(t, 0, 0x80);
    a = now();
    retrochips_mc6840_tick(t, N);
    b = now();
    printf("  cost: %.1f ns per E tick with /C1 driven at E/4\n", (b - a) * 1e9 / N);

    retrochips_mc6840_free(t);
    printf("test_mc6840: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
