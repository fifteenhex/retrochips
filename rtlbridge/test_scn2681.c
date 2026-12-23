/*
 * test_scn2681.c - checks the LIBRARY: that retrochips_scn2681.h's calls
 * reach the verilated SCN2681 the way the header says (accesses take no
 * time, peek has no side effect, the MR pointer shadow, the pins, the far
 * ends both ways, following the guest and at a rate of their own, a
 * break). The chip's behaviour is tb/tb_scn2681's business. Also measures
 * the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_scn2681.h"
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

/* channel c: 8 bits no parity, one stop bit, both directions at CSR code */
static void setup(RetrochipsScn2681 *d, int c, uint8_t csr) {
    int b = c ? 8 : 0;
    retrochips_scn2681_write(d, b + 2, 0x10);      /* reset MR pointer */
    retrochips_scn2681_write(d, b + 0, 0x13);      /* MR1: 8 bits, no parity */
    retrochips_scn2681_write(d, b + 0, 0x07);      /* MR2: 1 stop bit */
    retrochips_scn2681_write(d, b + 1, csr);
    retrochips_scn2681_write(d, b + 2, 0x05);      /* enable Rx and Tx */
}

int main(void) {
    RetrochipsScn2681 *d = retrochips_scn2681_new();
    RetrochipsScn2681Pins p;

    retrochips_scn2681_get_pins(d, &p);
    ck("after reset: TxDA, TxDB marking", (unsigned)(p.txda | p.txdb << 1), 3);
    ck("after reset: OP7..0 high, INTRN released", (unsigned)(p.op | p.intr_pull << 8), 0xff);

    /* accesses take no time; the MR pointer */
    uint64_t t0 = retrochips_scn2681_ticks(d);
    setup(d, 0, 0xbb);                             /* 9600 */
    ck("accesses take no X1 time", (unsigned)(retrochips_scn2681_ticks(d) - t0), 0);
    retrochips_scn2681_write(d, 2, 0x10);
    ck("MR1A read back", retrochips_scn2681_read(d, 0), 0x13);
    ck("the read moved the pointer: MR2A", retrochips_scn2681_read(d, 0), 0x07);
    retrochips_scn2681_tick(d, 100);
    ck("tick(100) is 100 X1 periods", (unsigned)(retrochips_scn2681_ticks(d) - t0), 100);
    ck("SRA: TxRDY and TxEMT", retrochips_scn2681_peek(d, 1) & 0x0c, 0x0c);

    /* the far end following the guest: one 9600 character = 3840 X1 */
    ck("char_ticks at 9600 8N1", (unsigned)retrochips_scn2681_char_ticks(d, 0), 3840);
    retrochips_scn2681_rx_put(d, 0, 'A');
    retrochips_scn2681_rx_put(d, 0, 'B');
    ck("two items pending", retrochips_scn2681_rx_pending(d, 0), 2);
    retrochips_scn2681_tick(d, 3840 - 400);
    ck("nothing before the stop bit", retrochips_scn2681_peek(d, 1) & 1, 0);
    retrochips_scn2681_tick(d, 400);
    ck("first character arrived", retrochips_scn2681_peek(d, 1) & 1, 1);
    ck("peek RHR", retrochips_scn2681_peek(d, 3), 'A');
    ck("peek has no side effect: RxRDY still set", retrochips_scn2681_peek(d, 1) & 1, 1);
    ck("read RHR", retrochips_scn2681_read(d, 3), 'A');
    retrochips_scn2681_tick(d, 3840);
    ck("second", retrochips_scn2681_read(d, 3), 'B');
    ck("queue drained", retrochips_scn2681_rx_pending(d, 0), 0);

    /* TxD collected by the far end */
    retrochips_scn2681_write(d, 3, 0x5a);
    retrochips_scn2681_tick(d, 3840 * 2 + 400);
    uint8_t b = 0; unsigned fl = 9;
    ck("one character seen on TxDA", (unsigned)retrochips_scn2681_tx_get(d, 0, &b, &fl), 1);
    ck("its value", b, 0x5a);
    ck("no flags", fl, 0);
    ck("no more", (unsigned)retrochips_scn2681_tx_get(d, 0, &b, &fl), 0);

    /* a far end at its own rate: a CR at 9600 into a receiver set to 4800
     * arrives as 0xF2 (tb_scn2681 derives that from the sampling rule) */
    retrochips_scn2681_write(d, 1, 0x9b);          /* Rx 4800, Tx 9600 */
    RetrochipsScn2681Line l = {9600, 8, RETROCHIPS_SCN2681_PAR_NONE, 1};
    retrochips_scn2681_set_line(d, 0, &l);
    retrochips_scn2681_rx_idle(d, 0, 800);
    retrochips_scn2681_rx_put(d, 0, 0x0d);
    retrochips_scn2681_rx_idle(d, 0, 384 * 12);
    retrochips_scn2681_tick(d, 800 + 384 * 22);
    ck("9600 CR into a 4800 receiver: 0xF2", retrochips_scn2681_read(d, 3), 0xf2);
    ck("... and only that", retrochips_scn2681_peek(d, 1) & 1, 0);
    retrochips_scn2681_set_line(d, 0, NULL);
    retrochips_scn2681_write(d, 1, 0xbb);

    /* a break on RxDA: RB, zero, ISR[2] */
    retrochips_scn2681_rx_break(d, 0, 384 * 15);
    retrochips_scn2681_rx_idle(d, 0, 400);
    retrochips_scn2681_tick(d, 384 * 16);
    ck("break: RxRDY and RB", retrochips_scn2681_peek(d, 1) & 0x81, 0x81);
    ck("... ISR[2]", retrochips_scn2681_peek(d, 5) & 4, 4);
    ck("... zero", retrochips_scn2681_read(d, 3), 0);
    retrochips_scn2681_write(d, 2, 0x50);          /* reset break change */

    /* the interrupt pin */
    retrochips_scn2681_write(d, 5, 0x01);          /* IMR: TxRDYA */
    ck("IMR TxRDYA: irq()", (unsigned)retrochips_scn2681_irq(d), 1);
    retrochips_scn2681_write(d, 5, 0x00);
    ck("IMR 0: released", (unsigned)retrochips_scn2681_irq(d), 0);

    /* input and output ports */
    retrochips_scn2681_set_ip(d, 0x15);
    ck("IP register: bit 7 set, the pins", retrochips_scn2681_peek(d, 0xd), 0x95);
    retrochips_scn2681_write(d, 0xe, 0x03);
    retrochips_scn2681_get_pins(d, &p);
    ck("set OPR 1, 0: OP1, OP0 low", p.op, 0xfc);
    retrochips_scn2681_write(d, 0xd, 0x04);        /* OP3: C/T output */
    retrochips_scn2681_get_pins(d, &p);
    ck("OPCR 04: OP3 open drain", p.op_od, 0x08);
    retrochips_scn2681_write(d, 0xd, 0x00);
    retrochips_scn2681_write(d, 0xf, 0xff);
    retrochips_scn2681_set_ip(d, 0x7f);

    /* channel B, set_rxd directly at 38.4K: a bit is 96 X1 */
    setup(d, 1, 0xcc);
    retrochips_scn2681_tick(d, 200);
    {
        int bits[10] = {0, 1, 0, 1, 0, 0, 1, 0, 1, 1};   /* start, 0xa5 LSB first, stop */
        for (int i = 0; i < 10; i++) {
            retrochips_scn2681_set_rxd(d, 1, bits[i]);
            retrochips_scn2681_tick(d, 96);
        }
        retrochips_scn2681_set_rxd(d, 1, 1);
        retrochips_scn2681_tick(d, 100);
        ck("set_rxd on B: the byte", retrochips_scn2681_read(d, 0xb), 0xa5);
    }

    /* reset */
    retrochips_scn2681_reset(d);
    ck("reset: SRA zero", retrochips_scn2681_peek(d, 1), 0);

    /* cost: idle, then both channels busy both ways at 9600 */
    setup(d, 0, 0xbb);
    setup(d, 1, 0xbb);
    const uint64_t N = 2000000;
    double c0 = now();
    retrochips_scn2681_tick(d, N);
    double idle_ns = (now() - c0) / N * 1e9;
    c0 = now();
    uint64_t done = 0;
    unsigned got = 0;
    while (done < N) {
        for (int c = 0; c < 2; c++) {
            int r = c ? 8 : 0;
            if (retrochips_scn2681_rx_pending(d, c) < 2) retrochips_scn2681_rx_put(d, c, (uint8_t)done);
            if (retrochips_scn2681_peek(d, r + 1) & 0x04) retrochips_scn2681_write(d, r + 3, 0x55);
            if (retrochips_scn2681_peek(d, r + 1) & 0x01) { retrochips_scn2681_read(d, r + 3); got++; }
            while (retrochips_scn2681_tx_get(d, c, 0, 0)) ;
        }
        retrochips_scn2681_tick(d, 256);
        done += 256;
    }
    double busy_ns = (now() - c0) / N * 1e9;
    ck("characters flowed during the timing run", got > 500, 1);
    printf("cost: %.0f ns per X1 tick idle, %.0f ns busy (both channels both ways at 9600)\n",
           idle_ns, busy_ns);

    retrochips_scn2681_free(d);
    printf("test_scn2681: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
