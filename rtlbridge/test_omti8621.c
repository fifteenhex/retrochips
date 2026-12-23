/*
 * test_omti8621.c - checks the LIBRARY: that retrochips_omti8621.h's calls
 * reach the verilated OMTI 8621 the way the header says -- port and word
 * accesses, ticks, the controller-side callbacks, IRQ14, -DACK cycles,
 * the software reset. The board's behaviour is tb/tb_omti8621's.
 *
 * The sequence is the Apollo DN3500 boot PROM's ($2B9E, $2DD8, $2F0A):
 * mask 0, TEST DRIVE READY, READ CONFIGURATION, READ of one 1056-byte
 * block by words, and REQUEST SENSE after an error; each step waits for
 * the STATUS port's low four bits as the PROM does.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_omti8621.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

enum { SECT = 1056 };
static uint8_t disk[4 * SECT], din_buf[SECT];
static uint32_t din_len, din_pos, dout_pos, dout_lba;
static uint8_t sense[4];
static int ncmds, nresets, last_lun = -1;

static void command(void *op, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status) {
    (void)op; (void)id; (void)cdb_len;
    ncmds++; last_lun = lun;
    *dir = 0; *len = 0; *status = 0;
    din_pos = 0; din_len = 0;
    if (cdb[0] == 0x03) {                        /* REQUEST SENSE */
        memcpy(din_buf, sense, 4); din_len = 4; *dir = 1; *len = 4;
        return;
    }
    if (lun) {                                   /* no drive 1 */
        sense[0] = 0x04; *status = 0x02;
        return;
    }
    switch (cdb[0]) {
    case 0x00: break;
    case 0xec: {
        uint8_t cf[10] = {0x03, 0xfe, 0x07, 0x11, 0x02, 0x44, 0, 0, 0, 0};
        memcpy(din_buf, cf, 10); din_len = 10; *dir = 1; *len = 10;
        break;
    }
    case 0x08: memcpy(din_buf, disk + cdb[2] * SECT, SECT); din_len = SECT; *dir = 1; *len = SECT; break;
    case 0x0a: dout_lba = cdb[2]; dout_pos = 0; *dir = 2; *len = SECT; break;
    default: sense[0] = 0x20; *status = 0x02;
    }
}
static int data_in(void *op, uint8_t *b) {
    (void)op;
    if (din_pos >= din_len) return 0;
    *b = din_buf[din_pos++];
    return 1;
}
static void data_out(void *op, uint8_t b) { (void)op; disk[dout_lba * SECT + dout_pos++] = b; }
static void reset_cb(void *op) { (void)op; nresets++; }

static RetrochipsOmti8621 *c;
static uint8_t st(void) { return retrochips_omti8621_read(c, 1); }
/* the PROM's $2ED2: poll STATUS bits 3..0 */
static int wait_st(uint8_t want) {
    for (int i = 0; i < 100000; i++)
        if ((st() & 0x0f) == want) return 1;
    return 0;
}
static int send(const uint8_t *cdb) {
    if (!wait_st(0x00)) return 0;
    retrochips_omti8621_write(c, 3, 0x00);      /* $2E70: mask, then SELECT */
    retrochips_omti8621_write(c, 2, 0x00);
    for (int i = 0; i < 6; i++) {
        if (!wait_st(0x0d)) return 0;
        retrochips_omti8621_write(c, 0, cdb[i]);
    }
    return 1;
}

int main(void) {
    for (int i = 0; i < (int)sizeof disk; i++) disk[i] = (uint8_t)(i * 5 + (i >> 8));
    RetrochipsOmti8621Host h = { command, data_in, data_out, reset_cb };
    c = retrochips_omti8621_new(0x0c);
    retrochips_omti8621_set_host(c, &h, NULL);

    printf("ports\n");
    ck("STATUS idle", st(), 0xc0);
    ck("CONFIGURATION: the jumpers", retrochips_omti8621_read(c, 2), 0x0c);
    retrochips_omti8621_set_jumpers(c, 0x03);
    ck("set_jumpers", retrochips_omti8621_read(c, 2), 0x03);
    ck("port 3: not answered", retrochips_omti8621_read(c, 3), 0xff);

    printf("the DN3500 PROM's commands\n");
    uint8_t tdr[6] = {0x00, 0x00, 0, 0, 0, 0};
    ck("TEST DRIVE READY sent", send(tdr), 1);
    ck("status phase", wait_st(0x0f), 1);
    ck("status byte", retrochips_omti8621_read(c, 0), 0x00);
    uint8_t rc[6] = {0xec, 0x00, 0, 0, 0, 0x01};
    send(rc);
    ck("READ CONFIGURATION: data in", wait_st(0x0b), 1);
    ck("word 0", retrochips_omti8621_read16(c), 0xfe03);
    for (int i = 1; i < 5; i++) { wait_st(0x0b); retrochips_omti8621_read16(c); }
    wait_st(0x0f);
    ck("status byte", retrochips_omti8621_read(c, 0), 0x00);

    uint8_t rd[6] = {0x08, 0x00, 0x02, 0x00, 0x01, 0x01};
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    uint64_t k0 = retrochips_omti8621_clks(c);
    send(rd);
    int ok = 1;
    for (int w = 0; w < SECT / 2; w++) {
        if (!wait_st(0x0b)) { ok = 0; break; }
        uint16_t v = retrochips_omti8621_read16(c);
        if (v != (disk[2 * SECT + 2 * w] | disk[2 * SECT + 2 * w + 1] << 8)) ok = 0;
    }
    ck("READ: 528 words, byte 0 in bits 7..0", ok, 1);
    wait_st(0x0f);
    ck("status byte", retrochips_omti8621_read(c, 0), 0x00);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    uint64_t k = retrochips_omti8621_clks(c) - k0;
    double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec));
    printf("  cost: %llu clocks for a 1056-byte READ, %.0f ns per clock, %.2f ms\n",
           (unsigned long long)k, ns / k, ns / 1e6);

    uint8_t t1d[6] = {0x00, 0x20, 0, 0, 0, 0};
    send(t1d);
    wait_st(0x0f);
    ck("drive 1: error, LUN bit", retrochips_omti8621_read(c, 0), 0x22);
    ck("lun passed to command()", last_lun, 1);
    uint8_t rs[6] = {0x03, 0x20, 0, 0, 0, 0x01};
    send(rs);
    wait_st(0x0b);
    ck("REQUEST SENSE word 0", retrochips_omti8621_read16(c) & 0xff, 0x04);
    wait_st(0x0b);
    retrochips_omti8621_read16(c);
    wait_st(0x0f);
    retrochips_omti8621_read(c, 0);

    printf("IRQ14, DMA, reset\n");
    wait_st(0x00);
    retrochips_omti8621_write(c, 3, 0x02);      /* INTE */
    retrochips_omti8621_write(c, 2, 0x00);
    for (int i = 0; i < 6; i++) { wait_st(0x0d); retrochips_omti8621_write(c, 0, tdr[i]); }
    wait_st(0x0f);
    ck("IREQ", st() & RETROCHIPS_OMTI8621_IREQ, RETROCHIPS_OMTI8621_IREQ);
    ck("IRQ14", retrochips_omti8621_irq(c), 1);
    retrochips_omti8621_read(c, 0);
    ck("cleared by the status byte", retrochips_omti8621_irq(c), 0);

    wait_st(0x00);
    retrochips_omti8621_write(c, 3, 0x01);
    retrochips_omti8621_write(c, 2, 0x00);
    uint8_t wr[6] = {0x0a, 0x00, 0x03, 0x00, 0x01, 0x01};
    for (int i = 0; i < 6; i++) { wait_st(0x0d); retrochips_omti8621_write(c, 0, wr[i]); }
    int words = 0;
    for (int n = 0; n < 100000 && words < SECT / 2; n++) {
        if (retrochips_omti8621_drq(c)) { retrochips_omti8621_dma_write(c, 0xa55a); words++; }
        else retrochips_omti8621_tick(c, 1);
    }
    ck("528 words by -DACK", words, SECT / 2);
    wait_st(0x0f);
    ck("status byte", retrochips_omti8621_read(c, 0), 0x00);
    ck("the block written", disk[3 * SECT] == 0x5a && disk[3 * SECT + 1] == 0xa5, 1);

    send(rd);
    wait_st(0x0b);
    retrochips_omti8621_write(c, 1, 0x00);
    ck("software reset: reset() called", nresets, 1);
    ck("STATUS cleared", st(), 0xc0);
    retrochips_omti8621_tick(c, 100);
    send(tdr);
    ck("then a command", wait_st(0x0f), 1);
    retrochips_omti8621_read(c, 0);
    retrochips_omti8621_reset(c);
    ck("RESET DRV: idle", st(), 0xc0);
    ck("busy", retrochips_omti8621_busy(c), 0);

    retrochips_omti8621_free(c);
    printf("test_omti8621: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
