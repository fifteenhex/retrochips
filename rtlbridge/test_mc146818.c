/*
 * test_mc146818.c - checks the LIBRARY: that retrochips_mc146818.h's
 * calls reach the verilated MC146818 the way the header says (ticks, the
 * address/data pair, peek without side effects, pins, run_updates), and
 * measures the cost of a tick. The chip's behaviour is
 * tb/tb_mc146818's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc146818.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

enum { A = RETROCHIPS_MC146818_REG_A, B = RETROCHIPS_MC146818_REG_B,
       C = RETROCHIPS_MC146818_REG_C, D = RETROCHIPS_MC146818_REG_D };

int main(void) {
    RetrochipsMc146818 *r = retrochips_mc146818_new();

    retrochips_mc146818_write(r, 0x20, 0x5a);
    ck("direct write then read of a RAM byte", retrochips_mc146818_read(r, 0x20), 0x5a);
    retrochips_mc146818_write_addr(r, 0x80 | 0x21);   /* a PC's NMI bit set */
    retrochips_mc146818_write_data(r, 0xa5);
    ck("address/data pair: only AD5..AD0 address the chip",
       retrochips_mc146818_read(r, 0x21), 0xa5);
    retrochips_mc146818_write_addr(r, 0x20);
    ck("read_data uses the latched address", retrochips_mc146818_read_data(r), 0x5a);
    ck("and again without a new address", retrochips_mc146818_read_data(r), 0x5a);

    retrochips_mc146818_set_pins(r, 1, 1, 0);
    ck("peek of D has no side effect (VRT stays clear)",
       retrochips_mc146818_peek(r, D), 0x00);
    ck("peek again", retrochips_mc146818_peek(r, D), 0x00);
    retrochips_mc146818_read(r, D);
    ck("a read of D sets VRT", retrochips_mc146818_peek(r, D), 0x80);

    /* 32.768 kHz from a divider reset: the first update ends 0.5 s +
     * 1984 us (16384 + 65 ticks) later, the next 32768 ticks after it */
    retrochips_mc146818_write(r, A, 0x60);
    uint64_t t0 = retrochips_mc146818_ticks(r);
    retrochips_mc146818_write(r, A, 0x26);
    ck("register accesses take no tick", retrochips_mc146818_ticks(r) - t0, 0);
    ck("run_updates(1) from a divider reset", retrochips_mc146818_run_updates(r, 1, 100000),
       16384 + 65);
    ck("ticks() counts them", retrochips_mc146818_ticks(r) - t0, 16384 + 65);
    ck("run_updates(2) is two seconds", retrochips_mc146818_run_updates(r, 2, 100000),
       65536);
    ck("the seconds advanced three times", retrochips_mc146818_peek(r, 0), 3);
    ck("run_updates stops at its cap", retrochips_mc146818_run_updates(r, 1, 1000), 1000);

    /* /IRQ: periodic at 1.024 kHz (RS = 6) with PIE */
    retrochips_mc146818_read(r, C);
    retrochips_mc146818_write(r, B, 0x40);
    retrochips_mc146818_tick(r, 32);
    ck("PIE: /IRQ pulled after one period", retrochips_mc146818_irq(r), 1);
    retrochips_mc146818_read(r, C);
    ck("reading C releases it", retrochips_mc146818_irq(r), 0);
    retrochips_mc146818_write(r, B, 0x08);
    int hi = 0;
    for (int i = 0; i < 64; i++) { retrochips_mc146818_tick(r, 1); hi += retrochips_mc146818_sqw(r); }
    ck("SQW is a 50% square wave", hi, 32);

    retrochips_mc146818_write(r, B, 0x48 | 0x04);
    retrochips_mc146818_set_pins(r, 0, 1, 0);
    retrochips_mc146818_set_pins(r, 1, 1, 0);
    ck("the RESET pin clears PIE and SQWE, keeps DM", retrochips_mc146818_peek(r, B), 0x04);
    retrochips_mc146818_set_pins(r, 1, 0, 0);
    ck("PS low clears VRT", retrochips_mc146818_peek(r, D), 0x00);

    /* cost */
    retrochips_mc146818_write(r, A, 0x06);   /* 4.194304 MHz, busiest */
    struct timespec a, b;
    const uint64_t N = 4194304;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &a);
    retrochips_mc146818_tick(r, N);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / N;
    printf("  cost: %.1f ns of CPU time per tick (1 s at 4.194304 MHz = %.0f ms, "
           "at 32.768 kHz = %.2f ms)\n", ns, ns * N / 1e6, ns * 32768 / 1e6);

    retrochips_mc146818_free(r);
    printf("test_mc146818: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
