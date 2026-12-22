/*
 * test_wd33c93.c - checks the LIBRARY: that retrochips_wd33c93.h's calls
 * reach the verilated WD33C93 and its SCSI target the way the header says
 * -- SASR/SCMD access, CLK ticks, /MR, the target host callbacks, DMA,
 * the cable's pulls. The chip's behaviour is tb/tb_wd33c93's and
 * tb/tb_wd33c93_scsi_bus's.
 *
 * The sequence is Linux wd33c93.c's for one command: Reset with EAF, then
 * Select-with-ATN-and-Transfer with the CDB in the CDB registers, its
 * size in Own ID, the count, and the data by DMA.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_wd33c93.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

enum { OWN = 0x00, CTRL = 0x01, TMO = 0x02, CDB1 = 0x03, TLUN = 0x0F, CPH = 0x10,
       TCH = 0x12, DEST = 0x15, SRC = 0x16, STAT = 0x17, CMD = 0x18, QTAG = 0x1A };

static uint8_t disk[16 * 512];
static uint8_t din_buf[8192];
static uint32_t din_len, din_pos, dout_lba, dout_pos, dout_len;
static int ncmds, last_id = -1;

static void command(void *op, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status) {
    (void)op; (void)lun; (void)cdb_len;
    ncmds++; last_id = id;
    *dir = 0; *len = 0; *status = 0;
    din_pos = 0; din_len = 0;
    if (cdb[0] == 0x12) {
        memset(din_buf, 0, 36);
        din_buf[2] = 2; din_buf[4] = 31;
        memcpy(din_buf + 8, "RETROCHP", 8);
        din_len = cdb[4] < 36 ? cdb[4] : 36;
        *dir = 1; *len = din_len;
    } else if (cdb[0] == 0x28) {
        uint32_t lba = cdb[5], n = cdb[8];
        memcpy(din_buf, disk + lba * 512, n * 512);
        din_len = n * 512;
        *dir = 1; *len = din_len;
    } else if (cdb[0] == 0x2a) {
        dout_lba = cdb[5]; dout_len = cdb[8] * 512; dout_pos = 0;
        *dir = 2; *len = dout_len;
    } else
        *status = 2;
}
static int data_in(void *op, uint8_t *b) {
    (void)op;
    if (din_pos >= din_len) return 0;
    *b = din_buf[din_pos++];
    return 1;
}
static void data_out(void *op, uint8_t b) {
    (void)op;
    if (dout_pos < dout_len) disk[dout_lba * 512 + dout_pos++] = b;
}
static const RetrochipsWd33c93Host host = { command, data_in, data_out };

static uint8_t rr(RetrochipsWd33c93 *w, uint8_t r) {
    retrochips_wd33c93_write(w, 0, r);
    return retrochips_wd33c93_read(w, 1);
}
static void wr(RetrochipsWd33c93 *w, uint8_t r, uint8_t v) {
    retrochips_wd33c93_write(w, 0, r);
    retrochips_wd33c93_write(w, 1, v);
}
static int wait_irq(RetrochipsWd33c93 *w) {
    for (int i = 0; i < 2000000; i++) {
        if (retrochips_wd33c93_irq(w)) return 1;
        retrochips_wd33c93_tick(w, 1);
    }
    return 0;
}

/* Linux's select-and-transfer with the data by DMA */
static uint8_t sat(RetrochipsWd33c93 *w, const uint8_t *cdb, int cl, uint8_t *buf, int n,
                   int rd, uint8_t mode) {
    wr(w, DEST, 3 | (rd ? 0x40 : 0));
    wr(w, SRC, 0x80);
    wr(w, TLUN, 0);
    retrochips_wd33c93_write(w, 0, CDB1);
    for (int i = 0; i < cl; i++) retrochips_wd33c93_write(w, 1, cdb[i]);
    wr(w, OWN, cl);
    retrochips_wd33c93_write(w, 0, TCH);
    retrochips_wd33c93_write(w, 1, n >> 16);
    retrochips_wd33c93_write(w, 1, n >> 8);
    retrochips_wd33c93_write(w, 1, n);
    wr(w, CTRL, 0x0C | mode);
    wr(w, CMD, 0x08);
    int moved = n ? retrochips_wd33c93_dma(w, rd, buf, n, 2000000) : 0;
    char s[80];
    snprintf(s, sizeof s, "  dma moved %d bytes", n);
    ck(s, moved, n);
    wait_irq(w);
    return rr(w, STAT);
}

static void run(int variant) {
    printf("%s\n", variant ? "WD33C93B" : "WD33C93A");
    RetrochipsWd33c93 *w = retrochips_wd33c93_new(variant);
    ck("INTRQ after power-on", retrochips_wd33c93_irq(w), 1);
    ck("SASR read: Auxiliary Status, INT", retrochips_wd33c93_read(w, 0), 0x80);
    ck("SCSI Status 00", rr(w, STAT), 0x00);
    ck("reading it clears INTRQ", retrochips_wd33c93_irq(w), 0);
    uint64_t c0 = retrochips_wd33c93_clks(w);
    retrochips_wd33c93_tick(w, 100);
    ck("tick(100) is 100 CLKs", (unsigned)(retrochips_wd33c93_clks(w) - c0), 100);
    c0 = retrochips_wd33c93_clks(w);
    retrochips_wd33c93_read(w, 0);
    ck("an access is one CLK", (unsigned)(retrochips_wd33c93_clks(w) - c0), 1);
    /* SCMD auto-increments */
    retrochips_wd33c93_write(w, 0, CDB1);
    retrochips_wd33c93_write(w, 1, 0x12);
    retrochips_wd33c93_write(w, 1, 0x34);
    ck("SCMD auto-increments", rr(w, CDB1 + 1), 0x34);
    /* Reset with EAF; the Queue Tag tells A from B */
    wr(w, OWN, 0x08 | 7);
    wr(w, CMD, 0x00);
    ck("Reset interrupts", wait_irq(w), 1);
    ck("... 01 with EAF", rr(w, STAT), 0x01);
    wr(w, QTAG, 0xA5);
    ck(variant ? "Queue Tag reads back on a B" : "no Queue Tag on an A",
       rr(w, QTAG), variant ? 0xA5 : 0xFF);
    wr(w, TMO, 0x20);
    /* /MR: Own ID zero, Timeout kept, INTRQ */
    retrochips_wd33c93_mr(w);
    retrochips_wd33c93_tick(w, 4);
    ck("/MR: INTRQ", retrochips_wd33c93_irq(w), 1);
    ck("/MR: Own ID zero", rr(w, OWN), 0x00);
    ck("/MR: Timeout kept", rr(w, TMO), 0x20);
    rr(w, STAT);
    wr(w, OWN, 0x08 | 7);
    wr(w, CMD, 0x00);
    wait_irq(w); rr(w, STAT);
    wr(w, TMO, 0x20);

    retrochips_wd33c93_set_target(w, 1 << 3, &host, NULL);
    ncmds = 0;
    uint8_t inq[36];
    const uint8_t c_inq[6] = {0x12, 0, 0, 0, 36, 0};
    ck("INQUIRY by single-byte DMA: 16", sat(w, c_inq, 6, inq, 36, 1, 0x80), 0x16);
    ck("the host's command callback ran once", ncmds, 1);
    ck("... for ID 3", last_id, 3);
    ck("the data_in callback's bytes", memcmp(inq + 8, "RETROCHP", 8), 0);

    for (int i = 0; i < 16 * 512; i++) disk[i] = (uint8_t)(i * 13);
    uint8_t wbuf[1024], rbuf[1024];
    for (int i = 0; i < 1024; i++) wbuf[i] = (uint8_t)(i ^ 0xC3);
    const uint8_t c_wr[10] = {0x2a, 0, 0, 0, 0, 6, 0, 0, 2, 0};
    ck("WRITE(10) by burst: 16", sat(w, c_wr, 10, wbuf, 1024, 0, 0x20), 0x16);
    ck("the data_out callback got the blocks", memcmp(disk + 6 * 512, wbuf, 1024), 0);
    const uint8_t c_rd[10] = {0x28, 0, 0, 0, 0, 6, 0, 0, 2, 0};
    struct timespec t0, t1;
    c0 = retrochips_wd33c93_clks(w);
    clock_gettime(CLOCK_MONOTONIC, &t0);
    ck("READ(10) by single-byte DMA: 16", sat(w, c_rd, 10, rbuf, 1024, 1, 0x80), 0x16);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    ck("read back", memcmp(rbuf, wbuf, 1024), 0);
    double ns = (t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec);
    uint64_t n = retrochips_wd33c93_clks(w) - c0;
    printf("  cost: %.0f ns per CLK (%llu CLKs for a 1 KiB read)\n", ns / n,
           (unsigned long long)n);

    /* the cable: a pull shows on the lines */
    retrochips_wd33c93_set_pull(w, 1);
    retrochips_wd33c93_tick(w, 2);
    ck("set_pull(RST) shows on the lines", retrochips_wd33c93_lines(w) & 1, 1);
    retrochips_wd33c93_set_pull(w, 0);
    retrochips_wd33c93_tick(w, 2);
    ck("and goes", retrochips_wd33c93_lines(w) & 1, 0);
    ck("DRQ idle", retrochips_wd33c93_drq(w), 0);
    retrochips_wd33c93_free(w);
}

int main(void) {
    run(RETROCHIPS_WD33C93A);
    run(RETROCHIPS_WD33C93B);
    printf("test_wd33c93: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
