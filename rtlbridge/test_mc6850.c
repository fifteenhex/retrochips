/*
 * test_mc6850.c - checks the LIBRARY: that retrochips_mc6850.h's calls
 * reach the verilated MC6850 the way the header says (an access is one E
 * tick, peek has no side effect, the clock ratios, the pins, the serial
 * helpers both ways, a break). The chip's behaviour is tb/tb_mc6850's
 * business. Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc6850.h"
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

int main(void) {
    RetrochipsMc6850 *a = retrochips_mc6850_new();
    RetrochipsMc6850Pins p;

    /* power-on: held until master reset and a control word */
    retrochips_mc6850_get_pins(a, &p);
    ck("power-on: /RTS high, /IRQ released, Tx Data marking",
       (unsigned)(p.rts_n | p.irq_pull << 1 | p.txd << 2), 0x5);
    ck("power-on: TDRE clear", retrochips_mc6850_peek(a, 0) & 0x02, 0);
    uint64_t t0 = retrochips_mc6850_ticks(a);
    retrochips_mc6850_write(a, 0, 0x03);
    retrochips_mc6850_write(a, 0, 0x15);            /* /16, 8N1, RTS low */
    ck("an access is one E tick", (unsigned)(retrochips_mc6850_ticks(a) - t0), 2);
    ck("released: TDRE", retrochips_mc6850_peek(a, 0) & 0x02, 0x02);
    retrochips_mc6850_get_pins(a, &p);
    ck("/RTS low", p.rts_n, 0);

    /* clocks: Atari-like 5/8; char_ticks */
    retrochips_mc6850_set_clocks(a, 5, 5, 8);
    ck("char_ticks: 8N1 /16 at 5/8 of E", (unsigned)retrochips_mc6850_char_ticks(a), 256);
    retrochips_mc6850_tick(a, 100);
    ck("tick(100) is 100 E cycles", (unsigned)(retrochips_mc6850_ticks(a) - t0), 102);

    /* Rx Data helper: bytes reach RDR, one character time each */
    retrochips_mc6850_rx_put(a, 0x41);
    retrochips_mc6850_rx_put(a, 0x42);
    ck("two bytes pending", retrochips_mc6850_rx_pending(a), 2);
    retrochips_mc6850_tick(a, 256 - 32);
    ck("nothing in RDR before one character time", retrochips_mc6850_peek(a, 0) & 1, 0);
    retrochips_mc6850_tick(a, 64);
    ck("first byte arrived, no error", retrochips_mc6850_peek(a, 0) & 0x71, 0x01);
    ck("peek of data has no side effect", retrochips_mc6850_peek(a, 1), 0x41);
    ck("... RDRF still set", retrochips_mc6850_peek(a, 0) & 1, 1);
    ck("read data", retrochips_mc6850_read(a, 1), 0x41);
    ck("the read cleared RDRF", retrochips_mc6850_peek(a, 0) & 1, 0);
    retrochips_mc6850_tick(a, 300);
    ck("second byte", retrochips_mc6850_read(a, 1), 0x42);
    ck("queue drained", retrochips_mc6850_rx_pending(a), 0);

    /* receive interrupt on the /IRQ pin */
    retrochips_mc6850_write(a, 0, 0x95);            /* RIE */
    retrochips_mc6850_rx_put(a, 0x7e);
    retrochips_mc6850_tick(a, 300);
    ck("RDRF with RIE: irq()", (unsigned)retrochips_mc6850_irq(a), 1);
    retrochips_mc6850_read(a, 1);
    ck("read clears it", (unsigned)retrochips_mc6850_irq(a), 0);

    /* Tx Data helper, at the format programmed: 7O1 /64 */
    retrochips_mc6850_write(a, 0, 0x0e);            /* /64, 7 odd 1 */
    retrochips_mc6850_write(a, 1, 0x35);
    retrochips_mc6850_tick(a, retrochips_mc6850_char_ticks(a) + 200);
    uint8_t b = 0; unsigned fl = 9;
    ck("one character seen on Tx Data", (unsigned)retrochips_mc6850_tx_get(a, &b, &fl), 1);
    ck("its value", b, 0x35);
    ck("its flags (odd parity right)", fl, 0);
    ck("no more", (unsigned)retrochips_mc6850_tx_get(a, &b, &fl), 0);

    /* modem pins: /CTS high inhibits TDRE at once */
    retrochips_mc6850_set_modem(a, 1, 0);
    ck("/CTS high: CTS status, no TDRE", retrochips_mc6850_peek(a, 0) & 0x0a, 0x08);
    retrochips_mc6850_set_modem(a, 0, 0);

    /* break on Rx Data: framing error, all zeros */
    retrochips_mc6850_write(a, 0, 0x15);
    retrochips_mc6850_rx_break(a, 2);
    retrochips_mc6850_tick(a, 256 * 3);
    ck("break: FE, data zero", (unsigned)(retrochips_mc6850_peek(a, 0) & 0x10) |
       retrochips_mc6850_read(a, 1), 0x10);

    /* direct Rx Data pin, divide by 1 with RX CLK = E / 2 */
    retrochips_mc6850_write(a, 0, 0x14);            /* /1, 8N1 */
    retrochips_mc6850_set_clocks(a, 1, 1, 2);
    retrochips_mc6850_tick(a, 20);
    retrochips_mc6850_read(a, 1);
    retrochips_mc6850_read(a, 0);
    {
        const uint8_t v = 0xa5;
        int bits[10] = {0, 1, 0, 1, 0, 0, 1, 0, 1, 1};   /* start, a5 LSB first, stop */
        for (int i = 0; i < 10; i++) {
            retrochips_mc6850_set_rxd(a, bits[i]);
            retrochips_mc6850_tick(a, 2);
        }
        retrochips_mc6850_set_rxd(a, 1);
        retrochips_mc6850_tick(a, 6);
        ck("set_rxd at /1: the byte", retrochips_mc6850_read(a, 1), v);
    }

    /* cost: idle, then both directions busy */
    retrochips_mc6850_write(a, 0, 0x15);
    retrochips_mc6850_set_clocks(a, 5, 5, 8);
    const uint64_t N = 2000000;
    double c0 = now();
    retrochips_mc6850_tick(a, N);
    double idle_ns = (now() - c0) / N * 1e9;
    c0 = now();
    uint64_t done = 0;
    unsigned got = 0;
    while (done < N) {
        if (retrochips_mc6850_rx_pending(a) < 2) retrochips_mc6850_rx_put(a, (uint8_t)done);
        if (retrochips_mc6850_peek(a, 0) & 0x02) retrochips_mc6850_write(a, 1, 0x55);
        if (retrochips_mc6850_peek(a, 0) & 0x01) { retrochips_mc6850_read(a, 1); got++; }
        retrochips_mc6850_tick(a, 64);
        done += 64;
    }
    while (retrochips_mc6850_tx_get(a, 0, 0)) ;
    double busy_ns = (now() - c0) / N * 1e9;
    ck("characters flowed during the timing run", got > 1000, 1);
    printf("cost: %.0f ns per E tick idle, %.0f ns busy both ways (TX/RX CLK = 5/8 E)\n",
           idle_ns, busy_ns);

    retrochips_mc6850_free(a);
    printf("test_mc6850: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
