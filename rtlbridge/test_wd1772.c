/*
 * test_wd1772.c - checks the LIBRARY: that retrochips_wd1772.h's calls
 * reach the verilated WD1772 and WD1770 the way the header says
 * (registers, ticks, DRQ/INTRQ, drives serving an image through the pins,
 * writes reaching the image, raw pins), and measures the cost of a tick.
 * The chip's behaviour is tb/tb_wd1772's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_wd1772.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

enum { CYLS = 4, HEADS = 2, SPT = 9, SS = 512 };
static uint8_t img[CYLS * HEADS * SPT * SS];
#define SEC(c, h, s) (img + ((((c) * HEADS + (h)) * SPT) + (s)) * SS)

/* run a command to INTRQ, moving DRQ bytes to/from buf; returns status */
static int command(RetrochipsWd1772 *r, uint8_t cmd, uint8_t *buf, int *n, int write) {
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_COMMAND, cmd);
    int k = 0;
    for (int guard = 0; guard < 20000000; guard++) {
        retrochips_wd1772_tick_until(r, 4000000);
        if (retrochips_wd1772_drq(r)) {
            if (write) retrochips_wd1772_write(r, RETROCHIPS_WD1772_DATA, buf ? buf[k] : 0);
            else { uint8_t v = retrochips_wd1772_read(r, RETROCHIPS_WD1772_DATA); if (buf) buf[k] = v; }
            k++;
        }
        if (retrochips_wd1772_intrq(r)) break;
    }
    /* let a write finish (WG falls after INTRQ) */
    for (int i = 0; i < 100 && (retrochips_wd1772_drive_pins(r) & RETROCHIPS_WD1772_WG); i++)
        retrochips_wd1772_tick(r, 64);
    if (n) *n = k;
    return retrochips_wd1772_read(r, RETROCHIPS_WD1772_STATUS);
}

int main(void) {
    for (size_t i = 0; i < sizeof img; i++) img[i] = (uint8_t)(i * 13 + (i >> 9));
    RetrochipsWd1772 *r = retrochips_wd1772_new(RETROCHIPS_WD1772);

    retrochips_wd1772_write(r, RETROCHIPS_WD1772_TRACK, 0x5a);
    ck("write then read the track register", retrochips_wd1772_read(r, RETROCHIPS_WD1772_TRACK), 0x5a);
    uint64_t t0 = retrochips_wd1772_ticks(r);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_SECTOR, 3);
    retrochips_wd1772_read(r, RETROCHIPS_WD1772_SECTOR);
    ck("register accesses take no tick", retrochips_wd1772_ticks(r) - t0, 0);
    retrochips_wd1772_tick(r, 1000);
    ck("ticks() counts", retrochips_wd1772_ticks(r) - t0, 1000);

    ck("insert rejects 12 x 512 MFM (no room on a track)",
       (unsigned long)retrochips_wd1772_insert(r, 0, img, CYLS, HEADS, 12, 2, 1, 1, 0), (unsigned long)-1);
    ck("insert 9 x 512 MFM", retrochips_wd1772_insert(r, 0, img, CYLS, HEADS, SPT, 2, 1, 1, 0), 0);
    retrochips_wd1772_select(r, 0, 0);

    int s = command(r, 0x00, NULL, NULL, 0);      /* restore, spin-up */
    ck("restore: no error", s & 0x18, 0);
    ck("restore: TR = 0", retrochips_wd1772_read(r, RETROCHIPS_WD1772_TRACK), 0);
    ck("drive 0 at cylinder 0", retrochips_wd1772_cylinder(r, 0), 0);
    ck("MO through _drive_pins()", !!(retrochips_wd1772_drive_pins(r) & RETROCHIPS_WD1772_MO), 1);
    ck("INTRQ cleared by the status read", retrochips_wd1772_intrq(r), 0);

    retrochips_wd1772_write(r, RETROCHIPS_WD1772_DATA, 2);
    s = command(r, 0x1c, NULL, NULL, 0);          /* seek 2, verify */
    ck("seek 2 with verify: the image's IDs verify", s & 0x18, 0);
    ck("drive at cylinder 2", retrochips_wd1772_cylinder(r, 0), 2);

    uint8_t buf[SS];
    int n;
    retrochips_wd1772_select(r, 0, 1);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_SECTOR, 5);
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    uint64_t tk = retrochips_wd1772_ticks(r);
    s = command(r, 0x88, buf, &n, 0);             /* read sector */
    clock_gettime(CLOCK_MONOTONIC, &b);
    tk = retrochips_wd1772_ticks(r) - tk;
    ck("read cylinder 2 side 1 sector 5: 512 DRQs", n, SS);
    ck("... the image's bytes", memcmp(buf, SEC(2, 1, 4), SS) == 0, 1);
    ck("... status clean", s & 0x7e, 0);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / (double)tk;
    printf("  cost: %.0f ns per CLK tick reading a sector (%.2f s of CPU per emulated second)\n",
           ns, ns * 8e6 / 1e9);

    for (int i = 0; i < SS; i++) buf[i] = (uint8_t)(0xa5 ^ i);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_SECTOR, 3);
    s = command(r, 0xa8, buf, &n, 1);             /* write sector */
    ck("write sector: 512 DRQs", n, SS);
    ck("... status clean", s & 0x7e, 0);
    ck("... reached the image (cylinder 2, side 1, sector 3)", memcmp(SEC(2, 1, 2), buf, SS) == 0, 1);
    ck("... one sector written back", retrochips_wd1772_sectors_written(r, 0), 1);
    memset(buf, 0, SS);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_SECTOR, 3);
    s = command(r, 0x88, buf, &n, 0);
    ck("... and reads back", buf[7] == (uint8_t)(0xa5 ^ 7) && !(s & 0x1c), 1);

    retrochips_wd1772_insert(r, 1, img, CYLS, HEADS, SPT, 2, 1, 1, 1);
    retrochips_wd1772_select(r, 1, 0);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_TRACK, 0);
    s = command(r, 0x08, NULL, NULL, 0);
    s = command(r, 0xa8, buf, &n, 1);
    ck("drive 1 write-protected: S6", !!(s & 0x40), 1);
    ck("... nothing written", retrochips_wd1772_sectors_written(r, 1), 0);

    retrochips_wd1772_select(r, -1, 0);
    retrochips_wd1772_set_drive_pins(r, 1, 1, 0, 1);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_COMMAND, 0xd0);   /* Type I status */
    retrochips_wd1772_tick(r, 8);
    ck("no drive: TR00 from _set_drive_pins() (Type I S2)",
       !!(retrochips_wd1772_peek(r, RETROCHIPS_WD1772_STATUS) & 4), 1);
    retrochips_wd1772_set_drive_pins(r, 1, 1, 1, 1);
    retrochips_wd1772_tick(r, 8);
    ck("... and its release", !!(retrochips_wd1772_peek(r, RETROCHIPS_WD1772_STATUS) & 4), 0);
    ck("peek leaves INTRQ alone", retrochips_wd1772_intrq(r), 0);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_COMMAND, 0x58);   /* step in */
    int seen = 0;
    for (int i = 0; i < 20000; i++) {
        retrochips_wd1772_tick(r, 1);
        if (retrochips_wd1772_drive_pins(r) & RETROCHIPS_WD1772_STEP) seen = 1;
    }
    ck("no drive: STEP seen on _drive_pins()", seen, 1);
    retrochips_wd1772_free(r);

    /* the WD1770: 6 ms for r1r0 = 00 where the WD1772 has 2 ms */
    r = retrochips_wd1772_new(RETROCHIPS_WD1770);
    retrochips_wd1772_set_drive_pins(r, 1, 1, 1, 1);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_TRACK, 0);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_DATA, 2);
    retrochips_wd1772_write(r, RETROCHIPS_WD1772_COMMAND, 0x18);
    long first = -1, second = -1, last = 0;
    for (long i = 0; i < 200000 && second < 0; i++) {
        retrochips_wd1772_tick(r, 1);
        int st = retrochips_wd1772_drive_pins(r) & RETROCHIPS_WD1772_STEP;
        if (st && !last) { if (first < 0) first = i; else second = i; }
        last = st;
    }
    ck("WD1770: rate 00 is 6 ms = 48000 ticks", second - first >= 48000 && second - first <= 48004, 1);
    retrochips_wd1772_free(r);

    printf("test_wd1772: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
