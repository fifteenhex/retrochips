/*
 * test_esp.c - checks the LIBRARY: that retrochips_esp.h's calls reach the
 * verilated 53C96 and its SCSI target the way the header says -- register
 * access, CLK ticks, the target host callbacks, DMA through the bare port
 * and through the held-access window. The chip's behaviour is
 * tb/tb_esp53c96's and tb/tb_esp_scsi_bus's.
 *
 * The sequence is Linux esp_scsi's for one command: IDENTIFY and the CDB
 * by DMA with "select with ATN", the data by DMA "transfer information",
 * then "initiator command complete" and "message accepted". It is run on
 * all four variants; the 53C90 and 53C90A ones also read config 2 back
 * (what Linux's revision probe does) and watch RESETO.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_esp.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

enum { TCL = 0, TCM = 1, FIFO = 2, CMD = 3, STAT = 4, DEST = 4, INTR = 5,
       TMO = 5, SEQ = 6, FFLAGS = 7, CFG1 = 8, CCF = 9, CFG2 = 11, CFG3 = 12 };

/* a 16-block disk */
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
    } else {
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
    if (dout_pos < dout_len) disk[dout_lba * 512 + dout_pos++] = b;
}
static const RetrochipsEspHost host = { command, data_in, data_out };

static int wait_irq(RetrochipsEsp *e) {
    for (int i = 0; i < 2000000; i++) {
        if (retrochips_esp_irq(e)) return 1;
        retrochips_esp_tick(e, 1);
    }
    return 0;
}

/* move `n` bytes the variant's way; returns bytes moved */
static int move(RetrochipsEsp *e, int pdma, int to_mem, uint8_t *buf, int n) {
    int got = 0;
    for (int spins = 0; got < n && spins < 200000; spins++) {
        if (!pdma) {
            got += retrochips_esp_dma(e, to_mem, buf + got, n - got);
            if (got < n) retrochips_esp_tick(e, 1);
        } else {
            uint32_t d = 0;
            int siz = (n - got >= 2) ? 2 : 1;
            uint32_t w = siz == 2 ? (uint32_t)(buf[got] << 24 | buf[got + 1] << 16)
                                  : (uint32_t)buf[got] << 24;
            if (retrochips_esp_pdma(e, to_mem, siz, w, &d, 100000)) break;
            if (to_mem) { buf[got] = d >> 24; if (siz == 2) buf[got + 1] = d >> 16; }
            got += siz;
        }
    }
    return got;
}

static int command_run(RetrochipsEsp *e, int pdma, const uint8_t *cdb, int cdblen,
                       uint8_t *buf, int len, int to_mem, uint8_t *status) {
    uint8_t blk[16];
    blk[0] = 0xc0;
    memcpy(blk + 1, cdb, cdblen);
    retrochips_esp_write(e, DEST, 0);
    retrochips_esp_write(e, CMD, 0x01);
    retrochips_esp_write(e, TCL, 1 + cdblen);
    retrochips_esp_write(e, TCM, 0);
    retrochips_esp_write(e, CMD, 0xc2);
    move(e, pdma, 0, blk, 1 + cdblen);
    if (!wait_irq(e)) return -1;
    retrochips_esp_read(e, STAT); retrochips_esp_read(e, SEQ);
    if (retrochips_esp_read(e, INTR) & 0x20) return -2;
    int moved = 0;
    if (len) {
        if (to_mem) retrochips_esp_write(e, CMD, 0x01);
        retrochips_esp_write(e, TCL, len & 0xff);
        retrochips_esp_write(e, TCM, len >> 8);
        retrochips_esp_write(e, CMD, 0x90);
        moved = move(e, pdma, to_mem, buf, len);
        if (!wait_irq(e)) return -3;
        retrochips_esp_read(e, STAT); retrochips_esp_read(e, INTR);
    }
    retrochips_esp_write(e, CMD, 0x11);
    if (!wait_irq(e)) return -4;
    retrochips_esp_read(e, STAT);
    retrochips_esp_read(e, INTR);
    *status = retrochips_esp_read(e, FIFO);
    retrochips_esp_read(e, FIFO);
    retrochips_esp_write(e, CMD, 0x12);
    if (!wait_irq(e)) return -5;
    retrochips_esp_read(e, STAT);
    retrochips_esp_read(e, INTR);
    return moved;
}

static void init(RetrochipsEsp *e) {
    retrochips_esp_set_target(e, 0x01, &host, NULL);
    retrochips_esp_write(e, CMD, 0x02); retrochips_esp_write(e, CMD, 0x00);
    retrochips_esp_write(e, CMD, 0x01);
    retrochips_esp_write(e, CFG1, 0x17); retrochips_esp_write(e, CFG2, 0);
    retrochips_esp_write(e, CFG3, 0); retrochips_esp_write(e, CCF, 4);
    retrochips_esp_write(e, TMO, 0x93); retrochips_esp_write(e, 7, 0);
    retrochips_esp_read(e, INTR);
}

int main(void) {
    static const char *const name[4] = {
        "bare DMA port", "held-access window", "53C90, eight-bit DMA port", "53C90A, eight-bit DMA port" };
    for (int v = 0; v < 4; v++) {
        int pdma = v == RETROCHIPS_ESP_PDMA;
        int c90 = v == RETROCHIPS_ESP_53C90 || v == RETROCHIPS_ESP_53C90A;
        printf("%s\n", name[v]);
        RetrochipsEsp *e = retrochips_esp_new(v);
        uint64_t c0 = retrochips_esp_clks(e);
        retrochips_esp_tick(e, 10);
        ck("tick counts CLKs", (unsigned)(retrochips_esp_clks(e) - c0), 10);
        init(e);
        ck("config 1 reads back", retrochips_esp_read(e, CFG1), 0x17);
        /* Linux esp_get_revision: config 2 = $0A read back; the 53C90 has
         * no config 2 (doc/esp53c90.md) */
        retrochips_esp_write(e, CFG2, 0x0a);
        ck("config 2 = $0A reads back but on a 53C90", retrochips_esp_read(e, CFG2),
           v == RETROCHIPS_ESP_53C90 ? 0x00 : 0x0a);
        retrochips_esp_write(e, CFG2, 0x00);
        ncmds = 0;
        uint8_t inq[36], st = 0xff;
        uint8_t cdb_inq[6] = {0x12, 0, 0, 0, 36, 0};
        int n = command_run(e, pdma, cdb_inq, 6, inq, 36, 1, &st);
        ck("INQUIRY: 36 bytes moved", (unsigned)n, 36);
        ck("the host's command() saw one command", (unsigned)ncmds, 1);
        ck("for ID 0", (unsigned)last_id, 0);
        ck("vendor field arrived", !memcmp(inq + 8, "RETROCHP", 8), 1);
        ck("status GOOD", st, 0);
        uint8_t wbuf[512], rbuf[512];
        for (int i = 0; i < 512; i++) wbuf[i] = (uint8_t)(i * 7 + pdma);
        uint8_t cdb_w[10] = {0x2a, 0, 0, 0, 0, 3, 0, 0, 1, 0};
        n = command_run(e, pdma, cdb_w, 10, wbuf, 512, 0, &st);
        ck("WRITE(10): 512 bytes moved", (unsigned)n, 512);
        ck("the host's disk has them", !memcmp(disk + 3 * 512, wbuf, 512), 1);
        uint8_t cdb_r[10] = {0x28, 0, 0, 0, 0, 3, 0, 0, 1, 0};
        memset(rbuf, 0, sizeof rbuf);
        n = command_run(e, pdma, cdb_r, 10, rbuf, 512, 1, &st);
        ck("READ(10): 512 bytes back", !memcmp(rbuf, wbuf, 512), 1);
        ck("lines idle afterwards (no BSY)", (retrochips_esp_lines(e) >> 8) & 1, 0);

        /* a SCSI reset left unserviced: RESETO after T1 = 2 (3841 CCF - 1)
         * CLKs, CCF 4 (doc/esp53c90.md); only the 53C90 and 53C90A have it */
        retrochips_esp_write(e, CFG1, 0x07);
        retrochips_esp_set_pull(e, 1);
        retrochips_esp_tick(e, 10);
        retrochips_esp_set_pull(e, 0);
        ck("SCSI reset: interrupt", (unsigned)retrochips_esp_irq(e), 1);
        retrochips_esp_tick(e, 2 * (3841 * 4 - 1) - 20);
        ck("RESETO not yet", (unsigned)retrochips_esp_reseto(e), 0);
        retrochips_esp_tick(e, 40);
        ck("RESETO after T1 (53C90 and 53C90A only)", (unsigned)retrochips_esp_reseto(e), (unsigned)c90);
        ck("interrupt register: SCSI reset", retrochips_esp_read(e, INTR), 0x80);
        ck("RESETO released by the interrupt read", (unsigned)retrochips_esp_reseto(e), 0);

        if (!pdma) {
            init(e);
            struct timespec a, b;
            uint64_t k0 = retrochips_esp_clks(e);
            clock_gettime(CLOCK_MONOTONIC, &a);
            for (int i = 0; i < 4; i++)
                command_run(e, 0, cdb_r, 10, rbuf, 512, 1, &st);
            clock_gettime(CLOCK_MONOTONIC, &b);
            double ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
            printf("  cost (%s): %.0f ns per CLK during READ(10)s\n", name[v],
                   ns / (double)(retrochips_esp_clks(e) - k0));
        }
        retrochips_esp_free(e);
    }
    printf("test_esp: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
