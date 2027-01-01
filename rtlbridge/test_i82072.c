/*
 * test_i82072.c - smoke test of retrochips_i82072.h: that each call reaches
 * the model and the drives the way the header says. The chip itself is
 * tested by tb/tb_i82072.cpp.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i82072.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

static int checks, fails;
static void check(int ok, const char *what) {
    checks++;
    if (!ok) fails++;
    printf("%s %s\n", ok ? "  ok  " : "  FAIL", what);
}

static uint8_t pattern(int c, int h, int r, int i) { return (uint8_t)(c * 3 + h * 5 + r * 11 + i); }

static int rd_sector(void *op, int drive, int cyl, int head, int sector, uint8_t *buf, int len) {
    (void)op; (void)drive;
    for (int i = 0; i < len; i++) buf[i] = pattern(cyl, head, sector, i);
    return 0;
}
static int w_cyl = -1, w_head = -1, w_sec = -1, w_len;
static uint8_t w_buf[256];
static void wr_sector(void *op, int drive, int cyl, int head, int sector, const uint8_t *buf, int len) {
    (void)op; (void)drive;
    /* the whole track comes back; keep the sector that changed */
    if (buf[0] != pattern(cyl, head, sector, 0)) {
        w_cyl = cyl; w_head = head; w_sec = sector; w_len = len;
        memcpy(w_buf, buf, len > 256 ? 256 : (size_t)len);
    }
}

static void cmd(RetrochipsI82072 *c, const uint8_t *b, int n) {
    for (int i = 0; i < n; i++) {
        int k = 0;
        while ((retrochips_i82072_read(c, 0) & 0xc0) != 0x80 && k++ < 100000) retrochips_i82072_tick(c, 4);
        retrochips_i82072_write(c, 1, b[i]);
    }
}
static int result(RetrochipsI82072 *c, uint8_t *r, int n) {
    int got = 0;
    for (int i = 0; i < n; i++) {
        int k = 0;
        while ((retrochips_i82072_read(c, 0) & 0xc0) != 0xc0 && k++ < 2000000) retrochips_i82072_tick(c, 4);
        if (k >= 2000000) break;
        r[got++] = retrochips_i82072_read(c, 1);
    }
    return got;
}
static int wait_irq(RetrochipsI82072 *c, long max) {
    for (long i = 0; i < max; i++) {
        if (retrochips_i82072_irq(c)) return 1;
        retrochips_i82072_tick(c, 1);
    }
    return 0;
}

int main(void) {
    RetrochipsI82072 *c = retrochips_i82072_new();
    uint8_t r[10];

    check(retrochips_i82072_read(c, 0) == 0x80, "read(0) is the MSR: 80h after reset");
    uint64_t t0 = retrochips_i82072_clks(c);
    retrochips_i82072_tick(c, 100);
    check(retrochips_i82072_clks(c) - t0 == 100, "tick(100) is 100 periods");
    retrochips_i82072_write(c, 0, 0x01);
    retrochips_i82072_tick(c, 4);
    check((retrochips_i82072_pins(c) >> 9) & 1, "write(0) is the DSR: 300 kbit/s shows on VCO/LD (pins bit 9)");
    retrochips_i82072_write(c, 0, 0x03);

    RetrochipsI82072Geometry g = {2, 2, 4, 1, 1, 3, 300};
    RetrochipsI82072Host h = {rd_sector, wr_sector};
    retrochips_i82072_insert(c, 0, &g, &h, NULL);

    const uint8_t spec[] = {0x03, 0xf1, 0x02}, conf[] = {0x13, 0x00, 0x10, 0x00};
    const uint8_t recal[] = {0x07, 0x00}, sis[] = {0x08};
    cmd(c, spec, 3);
    cmd(c, conf, 4);
    cmd(c, recal, 2);
    check(wait_irq(c, 4000000), "RECALIBRATE interrupts (irq)");
    cmd(c, sis, 1);
    check(result(c, r, 2) == 2 && r[0] == 0x20 && r[1] == 0, "SENSE INTERRUPT STATUS: 20h 00h");

    /* a DMA read of sector 2 with TC */
    const uint8_t rdc[] = {0x46, 0x00, 0, 0, 2, 1, 4, 0x0e, 0xff};
    cmd(c, rdc, 9);
    uint8_t buf[256];
    int n = retrochips_i82072_dma(c, 1, buf, 256, 1, 20000000);
    int same = n == 256;
    for (int i = 0; same && i < 256; i++) same = buf[i] == pattern(0, 0, 2, i);
    check(same, "dma(to_mem, 256, tc): the host's sector 2, through MFM and back");
    check(wait_irq(c, 4000000) && result(c, r, 7) == 7 && r[0] == 0x00 && r[5] == 3,
          "  the result: ST0 00h, R 3");

    /* a DMA write of sector 3 */
    const uint8_t wrc[] = {0x45, 0x00, 0, 0, 3, 1, 4, 0x0e, 0xff};
    cmd(c, wrc, 9);
    for (int i = 0; i < 256; i++) buf[i] = (uint8_t)(0xa5 ^ i);
    n = retrochips_i82072_dma(c, 0, buf, 256, 1, 20000000);
    int ok = wait_irq(c, 4000000) && result(c, r, 7) == 7 && r[0] == 0x00;
    check(n == 256 && ok, "dma(from mem, 256, tc): WRITE DATA completes");
    check(w_cyl == 0 && w_head == 0 && w_sec == 3 && w_len == 256 && memcmp(w_buf, buf, 256) == 0,
          "  write_sector() receives sector 3 as written");

    /* the head moves */
    const uint8_t seek[] = {0x0f, 0x00, 1};
    cmd(c, seek, 3);
    wait_irq(c, 4000000);
    cmd(c, sis, 1);
    result(c, r, 2);
    check(retrochips_i82072_cylinder(c, 0) == 1 && r[1] == 1, "SEEK: cylinder() follows the head");

    /* write protect, then a read of a missing sector through set_tc */
    retrochips_i82072_write_protect(c, 0, 1);
    const uint8_t sds[] = {0x04, 0x00};
    cmd(c, sds, 2);
    check(result(c, r, 1) == 1 && (r[0] & 0x40), "write_protect(): ST3 shows WP");
    retrochips_i82072_write_protect(c, 0, 0);

    const uint8_t dmaspec[] = {0x03, 0xf1, 0x02};
    const uint8_t nd[] = {0x03, 0xf1, 0x03};
    cmd(c, nd, 3);
    const uint8_t rd1[] = {0x46, 0x00, 1, 0, 1, 1, 4, 0x0e, 0xff};
    cmd(c, rd1, 9);
    int got = 0, k = 0;
    while (got < 256 && k++ < 20000000) {
        uint8_t s = retrochips_i82072_read(c, 0);
        if ((s & 0xe0) == 0xe0) { buf[got++] = retrochips_i82072_read(c, 1); }
        else retrochips_i82072_tick(c, 2);
    }
    retrochips_i82072_set_tc(c, 1);
    retrochips_i82072_tick(c, 30);
    retrochips_i82072_set_tc(c, 0);
    same = got == 256;
    for (int i = 0; same && i < 256; i++) same = buf[i] == pattern(1, 0, 1, i);
    check(same && result(c, r, 7) == 7 && r[0] == 0x00 && r[3] == 1 && r[5] == 2,
          "non-DMA read of cylinder 1 ended by set_tc(): ST0 00h, R 2");

    /* an FM disk in drive 1: 250 kbit/s FM is the DSR's 500 kbit/s cell doubled */
    RetrochipsI82072Geometry gf = {2, 2, 4, 1, 1, 0, 300, 1};
    retrochips_i82072_insert(c, 1, &gf, &h, NULL);
    retrochips_i82072_write(c, 0, 0x00);
    retrochips_i82072_tick(c, 4);
    cmd(c, dmaspec, 3);
    const uint8_t rdf[] = {0x06, 0x01, 0, 0, 2, 1, 4, 0x0e, 0xff};   /* MFM = 0, drive 1 */
    cmd(c, rdf, 9);
    n = retrochips_i82072_dma(c, 1, buf, 256, 1, 40000000);
    same = n == 256;
    for (int i = 0; same && i < 256; i++) same = buf[i] == pattern(0, 0, 2, i);
    check(same, "an FM disk (fm = 1): READ DATA with MFM = 0 returns the host's sector 2");
    check(wait_irq(c, 8000000) && result(c, r, 7) == 7 && r[0] == 0x01 && r[1] == 0 && r[5] == 3,
          "  the result: ST0 01h (drive 1), ST1 clear, R 3");
    w_sec = -1;
    const uint8_t wrf[] = {0x05, 0x01, 0, 0, 3, 1, 4, 0x0e, 0xff};
    cmd(c, wrf, 9);
    for (int i = 0; i < 256; i++) buf[i] = (uint8_t)(0x3c ^ (i * 7));
    n = retrochips_i82072_dma(c, 0, buf, 256, 1, 40000000);
    ok = wait_irq(c, 8000000) && result(c, r, 7) == 7 && r[0] == 0x01;
    check(n == 256 && ok && w_sec == 3 && w_len == 256 && memcmp(w_buf, buf, 256) == 0,
          "  WRITE DATA on it reaches write_sector() as written");
    const uint8_t rdm[] = {0x46, 0x01, 0, 0, 2, 1, 4, 0x0e, 0xff};    /* MFM = 1 on an FM disk */
    cmd(c, rdm, 9);
    k = 0;
    while ((retrochips_i82072_read(c, 0) & 0xc0) != 0xc0 && k++ < 40000000) retrochips_i82072_tick(c, 4);
    check(k < 40000000 && result(c, r, 7) == 7 && r[0] == 0x41 && (r[1] & 0x01),
          "  an MFM command on it finds no address mark: ST0 41h, MA");
    retrochips_i82072_eject(c, 1);

    /* the cost */
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    retrochips_i82072_tick(c, 2000000);
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / 2e6;
    printf("  cost: %.0f ns per oscillator period (%.1f times real time at 24 MHz)\n", ns, ns / 41.67);
    check(ns > 0, "tick() costs something");

    retrochips_i82072_eject(c, 0);
    retrochips_i82072_free(c);
    printf("test_i82072: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
