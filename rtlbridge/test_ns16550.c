/*
 * test_ns16550.c - checks the LIBRARY: that retrochips_ns16550.h's calls
 * reach the verilated 16550 the way the header says (ticks, accesses that
 * take no time, peek without side effects, pins, the serial helpers both
 * ways, an external RCLK). The chip's behaviour is tb/tb_ns16550's
 * business. Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ns16550.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static void setup(RetrochipsNs16550 *u, unsigned div, uint8_t lcr) {
    retrochips_ns16550_write(u, 3, 0x80);
    retrochips_ns16550_write(u, 0, div & 0xff);
    retrochips_ns16550_write(u, 1, div >> 8);
    retrochips_ns16550_write(u, 3, lcr);
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(void) {
    RetrochipsNs16550 *u = retrochips_ns16550_new();
    RetrochipsNs16550Pins p;

    retrochips_ns16550_write(u, 7, 0x5a);
    ck("write then read SCR", retrochips_ns16550_read(u, 7), 0x5a);
    uint64_t t0 = retrochips_ns16550_ticks(u);
    retrochips_ns16550_read(u, 5);
    retrochips_ns16550_write(u, 7, 0);
    ck("an access takes no XIN time", (unsigned)(retrochips_ns16550_ticks(u) - t0), 0);
    retrochips_ns16550_tick(u, 100);
    ck("tick(100) is 100 XIN cycles", (unsigned)(retrochips_ns16550_ticks(u) - t0), 100);

    /* modem pins: settled at once; peek leaves the delta, read clears it */
    retrochips_ns16550_set_modem(u, 0, 1, 1, 1);
    ck("CTS asserted shows in MSR with no tick", retrochips_ns16550_peek(u, 6), 0x11);
    ck("peek has no side effect", retrochips_ns16550_peek(u, 6), 0x11);
    ck("read returns it", retrochips_ns16550_read(u, 6), 0x11);
    ck("and clears the delta", retrochips_ns16550_peek(u, 6), 0x10);
    retrochips_ns16550_set_modem(u, 1, 1, 1, 1);
    retrochips_ns16550_read(u, 6);
    retrochips_ns16550_write(u, 4, 0x03);
    retrochips_ns16550_get_pins(u, &p);
    ck("MCR reaches /DTR and /RTS", (unsigned)(p.dtr_n | p.rts_n << 1), 0);
    retrochips_ns16550_write(u, 4, 0x00);

    /* divisor and format: char_ticks */
    setup(u, 12, 0x03);
    ck("char_ticks: 8N1 at divisor 12 (9600 baud)", (unsigned)retrochips_ns16550_char_ticks(u), 160 * 12);
    setup(u, 1, 0x1f);
    ck("char_ticks: 8E2 at divisor 1", (unsigned)retrochips_ns16550_char_ticks(u), 16 * 10 + 32);

    /* SIN helper: bytes arrive in RBR, at the programmed rate */
    setup(u, 3, 0x1b);
    retrochips_ns16550_write(u, 2, 0x01);           /* FIFOs on */
    retrochips_ns16550_sin_put(u, 0x41);
    retrochips_ns16550_sin_put(u, 0x42);
    ck("two bytes pending", retrochips_ns16550_sin_pending(u), 2);
    uint64_t ct = retrochips_ns16550_char_ticks(u);
    retrochips_ns16550_tick(u, ct - 16 * 3);
    ck("nothing in RBR before one character time", retrochips_ns16550_peek(u, 5) & 1, 0);
    retrochips_ns16550_tick(u, ct + 16 * 3 * 4);
    ck("both sent", retrochips_ns16550_sin_pending(u), 0);
    ck("first byte, no error", retrochips_ns16550_peek(u, 5) & 0x1f, 0x01);
    ck("RBR 0x41", retrochips_ns16550_read(u, 0), 0x41);
    ck("RBR 0x42", retrochips_ns16550_read(u, 0), 0x42);

    /* SOUT helper: what the guest writes comes back with its format */
    setup(u, 2, 0x0b);                               /* 8 bits, odd parity */
    retrochips_ns16550_write(u, 0, 0x96);
    retrochips_ns16550_write(u, 0, 0x3c);
    retrochips_ns16550_tick(u, 3 * retrochips_ns16550_char_ticks(u));
    uint8_t b = 0;
    unsigned fl = 9;
    ck("first character collected", retrochips_ns16550_sout_get(u, &b, &fl), 1);
    ck("its value", b, 0x96);
    ck("no errors", fl, 0);
    retrochips_ns16550_sout_get(u, &b, &fl);
    ck("second character", b, 0x3c);
    ck("queue empty", retrochips_ns16550_sout_get(u, &b, &fl), 0);

    /* a break on SIN reaches LSR as BI */
    setup(u, 1, 0x03);
    retrochips_ns16550_write(u, 2, 0x07);
    retrochips_ns16550_read(u, 5);
    retrochips_ns16550_sin_break(u, 2);
    retrochips_ns16550_tick(u, 4 * 160);
    ck("sin_break: BI and FE in LSR", retrochips_ns16550_peek(u, 5) & 0x18, 0x18);
    retrochips_ns16550_read(u, 0);
    retrochips_ns16550_read(u, 5);
    /* LCR break seen by the SOUT helper */
    retrochips_ns16550_write(u, 3, 0x43);
    retrochips_ns16550_tick(u, 400);
    retrochips_ns16550_write(u, 3, 0x03);
    retrochips_ns16550_tick(u, 40);
    ck("LCR break collected", retrochips_ns16550_sout_get(u, &b, &fl), 1);
    ck("as a break", fl, RETROCHIPS_NS16550_BREAK | RETROCHIPS_NS16550_FE);

    /* external RCLK: the SIN helper follows the receiver's clock */
    retrochips_ns16550_set_rclk(u, 5);
    retrochips_ns16550_sin_put(u, 0xa7);
    retrochips_ns16550_tick(u, 5 * 160 + 5 * 40);
    ck("RCLK = XIN/5: byte received", retrochips_ns16550_read(u, 0), 0xa7);
    retrochips_ns16550_set_rclk(u, 0);

    /* INTR */
    retrochips_ns16550_write(u, 1, 0x02);
    ck("THRE interrupt on INTR", retrochips_ns16550_intr(u), 1);
    retrochips_ns16550_read(u, 2);
    ck("acknowledged by reading IIR", retrochips_ns16550_intr(u), 0);
    retrochips_ns16550_write(u, 1, 0x00);

    /* reset keeps the divisor */
    retrochips_ns16550_reset(u);
    ck("reset: LCR 0", retrochips_ns16550_peek(u, 3), 0);
    retrochips_ns16550_write(u, 3, 0x80);
    ck("reset: divisor kept", retrochips_ns16550_read(u, 0), 1);
    retrochips_ns16550_write(u, 3, 0x03);

    /* cost: idle line, then a line kept busy both ways */
    const uint64_t N = 4000000;
    double a = now();
    retrochips_ns16550_tick(u, N);
    double idle_ns = (now() - a) * 1e9 / N;
    for (int i = 0; i < 200; i++) retrochips_ns16550_sin_put(u, (uint8_t)i);
    retrochips_ns16550_write(u, 2, 0x07);
    a = now();
    uint64_t done = 0;
    while (done < N) {
        if (retrochips_ns16550_peek(u, 5) & 0x20)
            for (int i = 0; i < 16; i++) retrochips_ns16550_write(u, 0, (uint8_t)i);
        while (retrochips_ns16550_peek(u, 5) & 1) retrochips_ns16550_read(u, 0);
        while (retrochips_ns16550_sout_get(u, NULL, NULL)) {}
        if (retrochips_ns16550_sin_pending(u) < 16)
            for (int i = 0; i < 64; i++) retrochips_ns16550_sin_put(u, (uint8_t)i);
        retrochips_ns16550_tick(u, 1000);
        done += 1000;
    }
    double busy_ns = (now() - a) * 1e9 / N;
    printf("  cost: %.1f ns per XIN cycle idle, %.1f ns with both directions busy;"
           " %.2f us per 8N1 character at divisor 1\n", idle_ns, busy_ns, busy_ns * 160 / 1000);
    retrochips_ns16550_free(u);

    printf("test_ns16550: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
