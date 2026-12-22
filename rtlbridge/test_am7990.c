/*
 * test_am7990.c - checks the LIBRARY: that retrochips_am7990.h's calls
 * reach the verilated LANCE the way the header says (register access,
 * ticks, memory through the callbacks with a big-endian host and BSWP,
 * frames out through tx_frame and in through receive, the IRQ callback,
 * a bus error, the wire options), and measures the cost of a tick. The
 * chip's behaviour is tb/tb_am7990's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#define _POSIX_C_SOURCE 199309L
#include "retrochips_am7990.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

/* a big-endian host: the byte at an even address is the high half */
static uint8_t ram[65536];
static uint32_t bad_addr = 0xffffffff;
static int rd16(void *o, uint32_t a, uint16_t *v) {
    (void)o; if (a == bad_addr) return 1;
    *v = (uint16_t)(ram[a & 0xffff] << 8 | ram[(a + 1) & 0xffff]); return 0;
}
static int wr16(void *o, uint32_t a, uint16_t v) {
    (void)o; ram[a & 0xffff] = v >> 8; ram[(a + 1) & 0xffff] = v & 0xff; return 0;
}
static int rd8(void *o, uint32_t a, uint8_t *v) { (void)o; *v = ram[a & 0xffff]; return 0; }
static int wr8(void *o, uint32_t a, uint8_t v) { (void)o; ram[a & 0xffff] = v; return 0; }
static uint8_t txbuf[2048];
static size_t txlen;
static int txcount, irqs, irq_level;
static void txf(void *o, const uint8_t *b, size_t n) {
    (void)o; memcpy(txbuf, b, n < sizeof txbuf ? n : sizeof txbuf); txlen = n; txcount++;
}
static void irq(void *o, int l) { (void)o; irq_level = l; irqs++; }

static void w16(uint32_t a, uint16_t v) { wr16(0, a, v); }
static uint16_t r16(uint32_t a) { uint16_t v; rd16(0, a, &v); return v; }
static uint32_t crc(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++)
            c = ((c ^ (p[i] >> b)) & 1) ? (c >> 1) ^ 0xedb88320u : c >> 1;
    return c;
}
static double now(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

enum { IB = 0x100, TR = 0x200, RR = 0x300, TB = 0x1000, RB = 0x2000 };
static const uint8_t me[6] = {0x08, 0x00, 0x2b, 0x01, 0x02, 0x03};

static void setup(RetrochipsAm7990 *c) {
    memset(ram, 0, sizeof ram);
    w16(IB, 0);
    /* PADR's first byte in bits 7..0 of the word (the init block is not swapped) */
    for (int i = 0; i < 3; i++) w16(IB + 2 + 2 * i, me[2 * i] | me[2 * i + 1] << 8);
    w16(IB + 16, RR); w16(IB + 18, 0);          /* one receive entry */
    w16(IB + 20, TR); w16(IB + 22, 0);          /* one transmit entry */
    w16(RR, RB); w16(RR + 2, 0x8000); w16(RR + 4, 0xf000 | (-256 & 0xfff));
    retrochips_am7990_write(c, 1, 0); retrochips_am7990_write(c, 0, 4);
    retrochips_am7990_write(c, 1, 1); retrochips_am7990_write(c, 0, IB);
    retrochips_am7990_write(c, 1, 2); retrochips_am7990_write(c, 0, 0);
    retrochips_am7990_write(c, 1, 3); retrochips_am7990_write(c, 0, 4);   /* BSWP */
    retrochips_am7990_write(c, 1, 0); retrochips_am7990_write(c, 0, 1);   /* INIT */
}

int main(void) {
    RetrochipsAm7990Host h = {0, rd16, wr16, rd8, wr8, txf, irq};
    RetrochipsAm7990 *c = retrochips_am7990_new(&h, 0x1234);

    ck("CSR0 after reset is 0004", retrochips_am7990_read(c, 0), 0x0004);
    retrochips_am7990_write(c, 1, 3);
    ck("RAP written and read through adr 1", retrochips_am7990_read(c, 1), 3);
    uint64_t t0 = retrochips_am7990_ticks(c);
    retrochips_am7990_read(c, 0);
    retrochips_am7990_write(c, 0, 0);
    ck("register accesses take no tick", (unsigned)(retrochips_am7990_ticks(c) - t0), 0);
    retrochips_am7990_tick(c, 25);
    ck("tick(25) is 25 ticks", (unsigned)(retrochips_am7990_ticks(c) - t0), 25);

    setup(c);
    retrochips_am7990_tick(c, 100);
    ck("INIT through the callbacks: IDON", retrochips_am7990_read(c, 0) & 0x0100, 0x0100);
    retrochips_am7990_write(c, 0, 0x0100 | 0x0040 | 0x0002);            /* IDON, INEA, STRT */
    ck("started: TXON RXON", retrochips_am7990_read(c, 0) & 0x30, 0x30);

    /* transmit: a 64-byte frame at an odd address, from a big-endian host */
    uint8_t f[64];
    for (int i = 0; i < 64; i++) f[i] = (uint8_t)(i * 3 + 1);
    memcpy(f, "\x02\x00\x00\x00\x00\x01", 6);
    memcpy(ram + TB + 1, f, 64);
    w16(TR, TB + 1); w16(TR + 4, 0xf000 | (-64 & 0xfff)); w16(TR + 2, 0x8300);
    retrochips_am7990_write(c, 0, 0x0048);                                /* INEA TDMD */
    irqs = 0;
    for (int i = 0; i < 2000 && !txcount; i++) retrochips_am7990_tick(c, 1);
    ck("one frame handed to tx_frame", txcount, 1);
    ck("64 bytes and the FCS", (unsigned)txlen, 68);
    ck("the bytes are the buffer's (BSWP, odd start)", memcmp(txbuf, f, 64) == 0, 1);
    ck("the FCS is right", crc(txbuf, 68), 0xdebb20e3);
    retrochips_am7990_tick(c, 100);
    ck("TMD1 handed back", r16(TR + 2), 0x0300);
    ck("the irq callback saw /INTR asserted", irq_level && irqs > 0, 1);
    ck("retrochips_am7990_irq agrees", retrochips_am7990_irq(c), 1);
    retrochips_am7990_write(c, 0, 0x0200 | 0x0040);
    ck("TINT cleared: irq callback saw it released", irq_level, 0);

    /* receive: queued, the shim adds the FCS */
    uint8_t g[60];
    for (int i = 0; i < 60; i++) g[i] = (uint8_t)(0xa0 + i);
    memcpy(g, me, 6);
    ck("receive queued", retrochips_am7990_receive(c, g, 60, 1), 0);
    ck("one frame pending", retrochips_am7990_rx_pending(c), 1);
    for (int i = 0; i < 3000 && retrochips_am7990_rx_pending(c); i++) retrochips_am7990_tick(c, 1);
    retrochips_am7990_tick(c, 200);
    ck("the frame was put on the wire", retrochips_am7990_rx_pending(c), 0);
    ck("RMD1: OWN clear, STP ENP", r16(RR + 2), 0x0300);
    ck("RMD3: 64 bytes", r16(RR + 6), 64);
    ck("the buffer holds the frame, in host byte order", memcmp(ram + RB, g, 60) == 0, 1);
    ck("RINT", retrochips_am7990_read(c, 0) & 0x0400, 0x0400);

    /* no carrier echo: LCAR */
    retrochips_am7990_set_wire(c, 0, 1);
    w16(TR + 2, 0x8300);
    retrochips_am7990_write(c, 0, 0x0048);
    txcount = 0;
    for (int i = 0; i < 2000 && !txcount; i++) retrochips_am7990_tick(c, 1);
    retrochips_am7990_tick(c, 100);
    ck("echo off: LCAR in TMD3", r16(TR + 6) & 0x0800, 0x0800);
    retrochips_am7990_set_wire(c, 1, 1);

    /* a bus error from a callback: MERR */
    bad_addr = TR + 2;
    retrochips_am7990_write(c, 0, 0x0048);
    retrochips_am7990_tick(c, 50);
    ck("a callback error sets MERR", retrochips_am7990_read(c, 0) & 0x0800, 0x0800);
    bad_addr = 0xffffffff;

    /* cost: idle, then receiving back-to-back frames */
    retrochips_am7990_free(c);
    c = retrochips_am7990_new(&h, 0x1234);
    setup(c);
    retrochips_am7990_tick(c, 100);
    retrochips_am7990_write(c, 0, 0x0142);
    const uint64_t N = 2000000;
    double a = now();
    retrochips_am7990_tick(c, N);
    double idle = (now() - a) * 1e9 / N;
    for (int i = 0; i < 40; i++) retrochips_am7990_receive(c, g, 60, 1);
    a = now();
    uint64_t n = 0;
    while (retrochips_am7990_rx_pending(c)) {
        retrochips_am7990_tick(c, 100); n += 100;
        w16(RR + 2, 0x8000);              /* give the buffer back at once */
    }
    double busy = (now() - a) * 1e9 / n;
    printf("  cost: %.0f ns per tick idle, %.0f ns per tick receiving\n", idle, busy);
    retrochips_am7990_free(c);

    printf("test_am7990: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
