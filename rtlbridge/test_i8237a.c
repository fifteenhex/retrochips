/*
 * test_i8237a.c - checks the LIBRARY: that retrochips_i8237a.h's calls
 * reach the verilated 8237A the way the header says -- registers, DREQ,
 * HLDA, clocking, the memory and device callbacks, TC, a cascaded pair.
 * The chip's behaviour is tb/tb_i8237a's.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8237a.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static uint8_t mem[65536];
static uint8_t dev_out[64];
static int ndev_out, ndev_in, ntc, last_tc_ch = -1, fail_at = -1, nmem;

static int mem_read(void *op, int ch, uint16_t a, uint8_t *v) {
    (void)op; (void)ch;
    if (nmem++ == fail_at) return 1;
    *v = mem[a];
    return 0;
}
static int mem_write(void *op, int ch, uint16_t a, uint8_t v) {
    (void)op; (void)ch;
    nmem++;
    mem[a] = v;
    return 0;
}
static uint8_t dev_read(void *op, int ch) { (void)op; return (uint8_t)(0x80 + ch * 16 + ndev_in++); }
static void dev_write(void *op, int ch, uint8_t v) { (void)op; (void)ch; if (ndev_out < 64) dev_out[ndev_out++] = v; }
static void tc(void *op, int ch) { (void)op; ntc++; last_tc_ch = ch; }

static const RetrochipsI8237aHost host = { mem_read, mem_write, dev_read, dev_write, tc };

static void set_ac(RetrochipsI8237a *c, int ch, unsigned a, unsigned n) {
    retrochips_i8237a_write(c, 12, 0);
    retrochips_i8237a_write(c, ch * 2, a & 0xff);
    retrochips_i8237a_write(c, ch * 2, a >> 8);
    retrochips_i8237a_write(c, ch * 2 + 1, n & 0xff);
    retrochips_i8237a_write(c, ch * 2 + 1, n >> 8);
}

int main(void) {
    RetrochipsI8237a *c = retrochips_i8237a_new();
    retrochips_i8237a_set_host(c, &host, NULL);

    printf("registers\n");
    set_ac(c, 3, 0xa55a, 0x0102);
    retrochips_i8237a_write(c, 12, 0);
    unsigned lo = retrochips_i8237a_read(c, 6), hi = retrochips_i8237a_read(c, 6);
    ck("channel 3 address through the flip-flop", hi << 8 | lo, 0xa55a);
    ck("status after reset", retrochips_i8237a_read(c, 8), 0);
    ck("an Illegal read code reads FFh (not driven)", retrochips_i8237a_read(c, 9), 0xff);
    ck("no CLK spent on register accesses", (unsigned)retrochips_i8237a_clks(c), 0);

    printf("single read transfer, memory to device\n");
    for (int i = 0; i < 4; i++) mem[0x1230 + i] = 0x40 + i;
    set_ac(c, 2, 0x1230, 3);
    retrochips_i8237a_write(c, 11, 0x40 | 0x08 | 2);
    retrochips_i8237a_write(c, 10, 2);
    retrochips_i8237a_set_dreq(c, 2, 1);
    retrochips_i8237a_clock(c, 1);
    ck("HRQ one CLK after DREQ", retrochips_i8237a_hrq(c), 1);
    retrochips_i8237a_clock(c, 2);
    ck("DACK2 by the S2 of the first transfer", retrochips_i8237a_dack(c), 4);
    ck("DACK2 pin low (active low after reset)", retrochips_i8237a_dack_pins(c), 0xb);
    retrochips_i8237a_clock(c, 40);
    retrochips_i8237a_set_dreq(c, 2, 0);
    ck("four bytes to the device", ndev_out, 4);
    ck("the right bytes", dev_out[0] == 0x40 && dev_out[3] == 0x43, 1);
    ck("TC once, on channel 2", ntc * 16 + last_tc_ch, 16 + 2);
    ck("status TC 2", retrochips_i8237a_read(c, 8) & 0xf, 4);

    printf("block write transfer, device to memory\n");
    set_ac(c, 1, 0x2000, 2);
    retrochips_i8237a_write(c, 11, 0x80 | 0x04 | 1);
    retrochips_i8237a_write(c, 10, 1);
    ndev_in = 0;
    retrochips_i8237a_set_dreq(c, 1, 1);
    retrochips_i8237a_clock(c, 3);
    retrochips_i8237a_set_dreq(c, 1, 0);
    uint64_t t0 = retrochips_i8237a_clks(c);
    retrochips_i8237a_clock(c, 20);
    (void)t0;
    ck("the device's three bytes in memory", mem[0x2000] == 0x90 && mem[0x2001] == 0x91 &&
       mem[0x2002] == 0x92, 1);

    printf("memory to memory\n");
    for (int i = 0; i < 8; i++) mem[0x3000 + i] = 0xc0 ^ i;
    set_ac(c, 0, 0x3000, 7);
    set_ac(c, 1, 0x3100, 7);
    retrochips_i8237a_write(c, 11, 0x80 | 0x08 | 0);
    retrochips_i8237a_write(c, 11, 0x80 | 0x04 | 1);
    retrochips_i8237a_write(c, 8, 0x01);
    ntc = 0;
    uint64_t c0 = retrochips_i8237a_clks(c);
    retrochips_i8237a_write(c, 9, 4 | 0);
    retrochips_i8237a_clock(c, 80);
    ck("eight bytes copied", memcmp(mem + 0x3000, mem + 0x3100, 8) == 0, 1);
    ck("TC on channel 1", ntc * 16 + last_tc_ch, 16 + 1);
    ck("temporary register holds the last byte", retrochips_i8237a_read(c, 13), 0xc7);
    (void)c0;

    printf("a memory error ends the service\n");
    retrochips_i8237a_write(c, 13, 0);         /* Master Clear */
    set_ac(c, 3, 0x4000, 9);
    retrochips_i8237a_write(c, 11, 0x80 | 0x08 | 3);
    retrochips_i8237a_write(c, 10, 3);
    nmem = 0; fail_at = 2;
    retrochips_i8237a_set_dreq(c, 3, 1);
    retrochips_i8237a_clock(c, 3);
    retrochips_i8237a_set_dreq(c, 3, 0);
    retrochips_i8237a_clock(c, 40);
    fail_at = -1;
    retrochips_i8237a_write(c, 12, 0);
    lo = retrochips_i8237a_read(c, 7); hi = retrochips_i8237a_read(c, 7);
    ck("three transfers, the third failed: count 9 - 3 = 6", hi << 8 | lo, 6);
    ck("HRQ dropped", retrochips_i8237a_hrq(c), 0);

    printf("a cascaded pair\n");
    RetrochipsI8237a *m = retrochips_i8237a_new(), *s = retrochips_i8237a_new();
    retrochips_i8237a_set_host(s, &host, NULL);
    retrochips_i8237a_set_auto_hlda(s, 0);
    retrochips_i8237a_write(m, 11, 0xc0 | 0);   /* channel 4: cascade */
    retrochips_i8237a_write(m, 10, 0);
    for (int i = 0; i < 2; i++) mem[0x5000 + i] = 0x33 + i;
    set_ac(s, 2, 0x5000, 1);
    retrochips_i8237a_write(s, 11, 0x80 | 0x08 | 2);
    retrochips_i8237a_write(s, 10, 2);
    ndev_out = 0;
    retrochips_i8237a_set_dreq(s, 2, 1);
    int saw_hold = 0;
    for (int i = 0; i < 40; i++) {
        retrochips_i8237a_clock(s, 1);
        retrochips_i8237a_clock(m, 1);
        retrochips_i8237a_set_dreq(m, 0, retrochips_i8237a_hrq(s));
        retrochips_i8237a_set_hlda(s, retrochips_i8237a_dack(m) & 1);
        if (retrochips_i8237a_dack(s)) retrochips_i8237a_set_dreq(s, 2, 0);
        saw_hold |= retrochips_i8237a_hrq(m);
    }
    ck("the master asked the processor for the bus", saw_hold, 1);
    ck("the slave moved its two bytes", ndev_out == 2 && dev_out[0] == 0x33 && dev_out[1] == 0x34, 1);
    ck("and both let go", retrochips_i8237a_hrq(m) | retrochips_i8237a_hrq(s), 0);
    retrochips_i8237a_free(m);
    retrochips_i8237a_free(s);

    printf("cost\n");
    retrochips_i8237a_write(c, 13, 0);
    retrochips_i8237a_write(c, 11, 0x80 | 0x10 | 0x08 | 2);   /* block, autoinit, read */
    set_ac(c, 2, 0x0000, 0xffff);
    retrochips_i8237a_write(c, 10, 2);
    retrochips_i8237a_set_dreq(c, 2, 1);
    struct timespec a, b;
    const uint32_t N = 200000;
    clock_gettime(CLOCK_MONOTONIC, &a);
    retrochips_i8237a_clock(c, N);
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / N;
    printf("  %.0f ns per CLK in a block transfer (callbacks included)\n", ns);

    retrochips_i8237a_free(c);
    printf("test_i8237a: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
