/*
 * test_scc.c - checks the LIBRARY: that retrochips_scc.h's calls reach the
 * verilated Z85C30 the way the header says (register access through the
 * pointer, PCLK ticks, the RTxC ratio, the byte-level host side, the
 * pins and the acknowledge). The chip's behaviour is tb/tb_z85c30's.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_scc.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}
static void wreg(RetrochipsScc *s, int ab, int r, unsigned v) {
    if (r >= 8) retrochips_scc_write(s, ab, 0, 0x08 | (r & 7));
    else if (r) retrochips_scc_write(s, ab, 0, r);
    retrochips_scc_write(s, ab, 0, v);
}
static unsigned rreg(RetrochipsScc *s, int ab, int r) {
    if (r >= 8) retrochips_scc_write(s, ab, 0, 0x08 | (r & 7));
    else if (r) retrochips_scc_write(s, ab, 0, r);
    return retrochips_scc_read(s, ab, 0);
}

/* async 8N1 at x16 on RTxC, receiver and transmitter on */
static void async8n1(RetrochipsScc *s, int ch) {
    wreg(s, ch, 4, 0x44);
    wreg(s, ch, 11, 0x00);
    wreg(s, ch, 3, 0xc1);
    wreg(s, ch, 5, 0x6a);
}

/* PCLKs until a character comes out of tx_take, or 0 */
static unsigned send_time(RetrochipsScc *s, int ch, unsigned char c, unsigned char *got) {
    retrochips_scc_write(s, ch, 1, c);
    for (unsigned t = 1; t < 4000; t++) {
        retrochips_scc_tick(s, 1);
        if (retrochips_scc_tx_take(s, ch, got)) return t;
    }
    return 0;
}

int main(void) {
    RetrochipsScc *s = retrochips_scc_new();
    wreg(s, 1, 12, 0x5a);
    ck("WR12A through the pointer reads back as RR12A", rreg(s, 1, 12), 0x5a);
    wreg(s, 0, 12, 0x33);
    ck("channel B is a separate WR12", rreg(s, 0, 12), 0x33);

    uint64_t p0 = retrochips_scc_pclks(s);
    retrochips_scc_read(s, 1, 0);
    ck("an access is not a PCLK", (unsigned)(retrochips_scc_pclks(s) - p0), 0);
    retrochips_scc_tick(s, 100);
    ck("tick counts PCLKs", (unsigned)(retrochips_scc_pclks(s) - p0), 100);

    async8n1(s, 1);
    retrochips_scc_tick(s, 200);
    unsigned char got = 0;
    unsigned t1 = send_time(s, 1, 'A', &got);
    ck("tx_take returns the character written", got, 'A');
    /* ten bit cells of 16 RTxC clocks, plus the load on the next clock */
    ck("at the line rate: 160..180 PCLKs at RTxC = PCLK", t1 >= 160 && t1 <= 180, 1);
    retrochips_scc_set_rtxc(s, 1, 2, 1);
    unsigned t2 = send_time(s, 1, 'B', &got);
    ck("RTxC at twice PCLK: half the PCLKs (80..95)", t2 >= 80 && t2 <= 95, 1);
    retrochips_scc_set_rtxc(s, 1, 1, 1);

    retrochips_scc_tick(s, 400);
    ck("rx_offer accepted by an idle, enabled receiver", retrochips_scc_rx_offer(s, 1, 'Z'), 1);
    ck("RR0A D0: a character is available", retrochips_scc_read(s, 1, 0) & 1, 1);
    ck("the data register returns it", retrochips_scc_read(s, 1, 1), 'Z');
    ck("rx_offer refused on channel B (receiver off)", retrochips_scc_rx_offer(s, 0, 'Q'), 0);

    /* an external/status interrupt from /CTSA, acknowledged by INTACK */
    RetrochipsSccPins p;
    wreg(s, 1, 2, 0x40);
    wreg(s, 1, 15, 0x20);
    retrochips_scc_write(s, 1, 0, 0x10);
    retrochips_scc_write(s, 1, 0, 0x10);
    wreg(s, 1, 1, 0x01);
    wreg(s, 1, 9, 0x08);
    retrochips_scc_tick(s, 10);
    retrochips_scc_get_pins(s, &p);
    ck("no /INT yet", p.int_pull, 0);
    retrochips_scc_set_pins(s, 3, 1, 3, 3, 3, 1);   /* /CTSA low */
    retrochips_scc_tick(s, 10);
    retrochips_scc_get_pins(s, &p);
    ck("/CTSA falling pulls /INT", p.int_pull, 1);
    ck("/RTSA follows WR5 D1 (set: pin low)", p.rts_n & 2, 0);
    unsigned char vec = 0;
    ck("INTACK drives the bus", retrochips_scc_intack(s, &vec), 1);
    ck("with WR2", vec, 0x40);
    retrochips_scc_tick(s, 2);
    retrochips_scc_get_pins(s, &p);
    ck("IUS set: /INT released", p.int_pull, 0);

    /* cost: PCLKs per second of host time with one channel sending */
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < 200; i++) send_time(s, 1, (unsigned char)i, &got);
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
    printf("  cost: %.0f ns per PCLK (both channels clocked)\n",
           ns / (double)(retrochips_scc_pclks(s) - p0));
    retrochips_scc_free(s);
    printf("test_scc: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
