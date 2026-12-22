/*
 * test_ncr5380.c - checks the LIBRARY: that retrochips_ncr5380.h's calls
 * reach the verilated 5380 / 53C80 and its SCSI target the way the header
 * says -- register access, ticks, the target host callbacks, DMA through
 * the chip's port, the cable. The chip's behaviour is tb/tb_ncr5380's and
 * tb/tb_ncr5380_scsi_bus's.
 *
 * The sequence is Linux NCR5380.c's for one command, both variants:
 * arbitration and selection with ATN, IDENTIFY and the CDB by PIO, the
 * data by DMA, status and message by PIO.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ncr5380.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static uint8_t disk[4 * 512], din_buf[2048];
static uint32_t din_len, din_pos, dout_lba, dout_pos;
static int ncmds, last_id = -1;

static void command(void *op, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status) {
    (void)op; (void)lun; (void)cdb_len;
    ncmds++; last_id = id;
    *dir = 0; *len = 0; *status = 0;
    din_pos = 0; din_len = 0;
    if (cdb[0] == 0x28) {
        memcpy(din_buf, disk + cdb[5] * 512, cdb[8] * 512);
        din_len = cdb[8] * 512;
        *dir = 1; *len = din_len;
    } else if (cdb[0] == 0x2a) {
        dout_lba = cdb[5]; dout_pos = 0;
        *dir = 2; *len = cdb[8] * 512;
    } else if (cdb[0] != 0) {
        *status = 2;
    }
}
static int data_in(void *op, uint8_t *b) {
    (void)op;
    if (din_pos >= din_len) return 0;
    *b = din_buf[din_pos++];
    return 1;
}
static void data_out(void *op, uint8_t b) {
    (void)op;
    disk[dout_lba * 512 + dout_pos++] = b;
}

static RetrochipsNcr5380 *c;
static uint8_t rd(int r) { return retrochips_ncr5380_read(c, r); }
static void wr(int r, uint8_t v) { retrochips_ncr5380_write(c, r, v); }
static int poll(int r, uint8_t m, uint8_t want) {
    for (int i = 0; i < 20000; i++) {
        if ((rd(r) & m) == want) return 1;
        retrochips_ncr5380_tick(c, 2);
    }
    return 0;
}

static int pio(uint8_t phase, uint8_t *buf, int len) {
    while (len) {
        if (!poll(4, 0x20, 0x20)) return len;
        uint8_t sr = rd(4);
        if ((sr & 0x1c) != phase) return len;
        wr(3, (sr & 0x1c) >> 2);
        uint8_t atn = (phase == 0x18 && len > 1) ? 0x02 : 0;
        if (!(phase & 0x04)) {
            wr(0, *buf); wr(1, 0x01 | atn); wr(1, 0x11 | atn);
        } else {
            *buf = rd(0); wr(1, 0x10);
        }
        if (!poll(4, 0x20, 0)) return len;
        wr(1, atn);
        buf++; len--;
    }
    return 0;
}

static int run_cmd(const uint8_t *cdb, uint8_t *data, int dlen, int in) {
    wr(3, 0); wr(0, 0x80); wr(2, 0x01);
    if (!poll(1, 0x40, 0x40)) return -1;
    retrochips_ncr5380_tick(c, 200);
    wr(1, 0x0c); retrochips_ncr5380_tick(c, 150);
    wr(0, 0x80 | 0x02); wr(1, 0x0f); wr(2, 0); wr(4, 0);
    retrochips_ncr5380_tick(c, 80);
    wr(1, 0x07);
    if (!poll(4, 0x40, 0x40)) return -2;
    retrochips_ncr5380_tick(c, 80);
    wr(1, 0x02);
    uint8_t id = 0x80, cb[10];
    memcpy(cb, cdb, 10);
    if (pio(0x18, &id, 1)) return -3;
    if (pio(0x08, cb, 10)) return -4;
    if (!poll(4, 0x20, 0x20)) return -5;
    wr(3, in ? 1 : 0);
    wr(2, 0x0e);
    if (in) { wr(1, 0); wr(7, 0); } else { wr(1, 0x01); wr(5, 0); }
    int n = retrochips_ncr5380_dma(c, in, data, dlen, 1, 100000);
    if (n != dlen) return -6;
    retrochips_ncr5380_tick(c, 60);
    for (int i = 0; i < 2000 && (rd(4) & 0x20) && (rd(4) & 0x1c) == (in ? 4 : 0); i++)
        retrochips_ncr5380_tick(c, 2);
    int irq = retrochips_ncr5380_irq(c);
    int lbs = rd(3) & 0x80;
    wr(2, 0); wr(1, 0); rd(7);
    uint8_t st = 0xff, msg = 0xff;
    if (pio(0x0c, &st, 1) || pio(0x1c, &msg, 1)) return -7;
    if (!poll(4, 0x40, 0)) return -8;
    return (st << 8) | msg | (irq ? 0x10000 : 0) | (lbs ? 0x20000 : 0);
}

int main(void) {
    static const RetrochipsNcr5380Host h = { command, data_in, data_out };
    for (int i = 0; i < (int)sizeof disk; i++) disk[i] = (uint8_t)(i * 13 + 1);
    for (int v = 0; v < 2; v++) {
        printf("%s\n", v ? "53C80" : "5380");
        c = retrochips_ncr5380_new(v);
        retrochips_ncr5380_set_target(c, 1 << 1, &h, NULL);
        ck("Mode register round trip", (wr(2, 0x30), rd(2)), 0x30);
        wr(2, 0);
        ck("idle bus: phase match only", rd(5), 0x08);
        retrochips_ncr5380_set_pull(c, 1 << 8);     /* someone asserts BSY */
        retrochips_ncr5380_tick(c, 4);
        ck("the cable: BSY seen in register 4", rd(4) & 0x40, 0x40);
        ck("and in the lines", retrochips_ncr5380_lines(c) & (1 << 8), 1 << 8);
        retrochips_ncr5380_set_pull(c, 0);
        retrochips_ncr5380_tick(c, 4);
        uint8_t buf[512], w[512];
        uint8_t r10[10] = {0x28, 0, 0, 0, 0, 2, 0, 0, 1, 0};
        int r = run_cmd(r10, buf, 512, 1);
        ck("READ(10): GOOD, COMMAND COMPLETE, EOP interrupt", r & 0x1ffff, 0x10000);
        ck("the block read", memcmp(buf, disk + 1024, 512), 0);
        ck("target saw its ID", last_id, 1);
        for (int i = 0; i < 512; i++) w[i] = (uint8_t)(i ^ 0x5a);
        uint8_t w10[10] = {0x2a, 0, 0, 0, 0, 3, 0, 0, 1, 0};
        r = run_cmd(w10, w, 512, 0);
        ck("WRITE(10): GOOD, COMMAND COMPLETE", r & 0xffff, 0);
        ck("Last Byte Sent only on the 53C80", (r >> 17) & 1, (unsigned)v);
        ck("the block written", memcmp(disk + 1536, w, 512), 0);
        wr(1, 0x80); retrochips_ncr5380_tick(c, 10); wr(1, 0);
        ck("ASSERT RST: interrupt", retrochips_ncr5380_irq(c), 1);
        rd(7);
        ck("read of 7 clears it", retrochips_ncr5380_irq(c), 0);
        retrochips_ncr5380_reset(c);
        ck("reset", rd(2), 0);
        if (v == 0) {
            struct timespec t0, t1;
            uint64_t k0 = retrochips_ncr5380_clks(c);
            clock_gettime(CLOCK_MONOTONIC, &t0);
            retrochips_ncr5380_tick(c, 2000000);
            clock_gettime(CLOCK_MONOTONIC, &t1);
            double ns = (t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec);
            ck("clks counts ticks", (unsigned)(retrochips_ncr5380_clks(c) - k0), 2000000);
            printf("  cost: %.0f ns per model clock\n", ns / 2e6);
        }
        retrochips_ncr5380_free(c);
    }
    ck("commands seen", ncmds, 4);
    printf("test_ncr5380: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
