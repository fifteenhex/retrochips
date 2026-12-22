/*
 * test_mk48t02.c - checks the LIBRARY: that retrochips_mk48t02.h's calls
 * reach the verilated MK48T02 and MK48T08 the way the header says
 * (sizes and address masking, ticks, set/get time through the registers,
 * the NVRAM copy, power), and measures the cost of a tick. The chip's
 * behaviour is tb/tb_mk48t02's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mk48t02.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}
static unsigned long pack(const RetrochipsMk48t02Time *t) {
    return ((unsigned long)t->year << 48) | ((unsigned long)t->month << 40) |
           ((unsigned long)t->date << 32) | ((unsigned long)t->day << 24) |
           (t->hour << 16) | (t->min << 8) | t->sec;
}

int main(void) {
    RetrochipsMk48t02 *r = retrochips_mk48t02_new(RETROCHIPS_MK48T02);
    RetrochipsMk48t02 *e = retrochips_mk48t02_new(RETROCHIPS_MK48T08);
    RetrochipsMk48t02Time t, u;

    ck("MK48T02 size", retrochips_mk48t02_size(r), 2048);
    ck("MK48T08 size", retrochips_mk48t02_size(e), 8192);
    retrochips_mk48t02_write(r, 0x123, 0x5a);
    ck("write then read", retrochips_mk48t02_read(r, 0x123), 0x5a);
    ck("the address is masked to the part", retrochips_mk48t02_read(r, 0x923), 0x5a);
    ck("instances are separate", retrochips_mk48t02_read(e, 0x123), 0x00);

    t = (RetrochipsMk48t02Time){ 58, 59, 23, 7, 31, 12, 99 };
    uint64_t t0 = retrochips_mk48t02_ticks(r);
    retrochips_mk48t02_set_time(r, &t);
    retrochips_mk48t02_get_time(r, &u);
    ck("set_time then get_time", pack(&u), pack(&t));
    ck("register accesses take no tick", retrochips_mk48t02_ticks(r) - t0, 0);
    ck("the seconds register holds BCD", retrochips_mk48t02_read(r, 0x7f9), 0x58);
    ck("get_time left the control register as it was",
       retrochips_mk48t02_read(r, 0x7f8), 0x00);
    retrochips_mk48t02_tick(r, 2 * 32768);
    ck("ticks() counts", retrochips_mk48t02_ticks(r) - t0, 65536);
    retrochips_mk48t02_get_time(r, &u);
    t = (RetrochipsMk48t02Time){ 0, 0, 0, 1, 1, 1, 0 };
    ck("two seconds of ticks: the new year", pack(&u), pack(&t));

    retrochips_mk48t02_write(r, 0x7f8, 0x80 | 0x25);
    retrochips_mk48t02_write(r, 0x7f8, 0x25);
    t = (RetrochipsMk48t02Time){ 30, 15, 12, 3, 14, 6, 89 };
    retrochips_mk48t02_set_time(r, &t);
    ck("set_time keeps the calibration bits", retrochips_mk48t02_read(r, 0x7f8), 0x25);
    retrochips_mk48t02_write(r, 0x7f8, 0x80);
    retrochips_mk48t02_write(r, 0x7f8, 0x00);

    uint8_t img[2048], back[2048];
    for (unsigned i = 0; i < sizeof img; i++) img[i] = (uint8_t)(i * 7 + 3);
    retrochips_mk48t02_load(r, img, sizeof img);
    retrochips_mk48t02_get_time(r, &u);
    ck("load stops below the clock", pack(&u), pack(&t));
    memset(back, 0, sizeof back);
    retrochips_mk48t02_save(r, back, sizeof back);
    ck("save returns what load put in", memcmp(img, back, 2040), 0);
    ck("save stops below the clock", back[2040], 0);

    retrochips_mk48t02_set_power(r, 0, 1);
    ck("below VPFD a read is 0xFF", retrochips_mk48t02_read(r, 0x123), 0xff);
    retrochips_mk48t02_write(r, 0x123, 0x00);
    retrochips_mk48t02_tick(r, 5 * 32768);
    retrochips_mk48t02_set_power(r, 1, 1);
    ck("below VPFD a write is lost", retrochips_mk48t02_read(r, 0x123), img[0x123]);
    retrochips_mk48t02_get_time(r, &u);
    ck("the clock ran on the battery", u.sec, 35);
    retrochips_mk48t02_set_power(r, 0, 0);
    retrochips_mk48t02_set_power(r, 1, 0);
    retrochips_mk48t02_write(r, 0x10, 0x99);
    ck("battery low: the first write after power-up is blocked",
       retrochips_mk48t02_read(r, 0x10), img[0x10]);
    retrochips_mk48t02_write(r, 0x10, 0x99);
    ck("the second lands", retrochips_mk48t02_read(r, 0x10), 0x99);
    retrochips_mk48t02_set_power(r, 1, 1);

    t = (RetrochipsMk48t02Time){ 7, 8, 9, 2, 10, 11, 12 };
    retrochips_mk48t02_set_time(e, &t);
    ck("MK48T08: the clock at $1FF8 (seconds at $1FF9)",
       retrochips_mk48t02_read(e, 0x1ff9), 0x07);
    ck("MK48T08: $7F9 is RAM", retrochips_mk48t02_read(e, 0x7f9), 0x00);
    retrochips_mk48t02_tick(e, 32768);
    retrochips_mk48t02_get_time(e, &u);
    ck("MK48T08: one second", u.sec, 8);

    /* cost */
    struct timespec a, b;
    const uint64_t N = 30 * 32768;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &a);
    retrochips_mk48t02_tick(r, N);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / N;
    printf("  cost: %.1f ns of CPU time per tick (one emulated second = %.2f ms)\n",
           ns, ns * 32768 / 1e6);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &a);
    for (int i = 0; i < 100000; i++) retrochips_mk48t02_read(r, i & 2047);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
    printf("  cost: %.1f ns of CPU time per read\n",
           ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / 100000);

    retrochips_mk48t02_free(r);
    retrochips_mk48t02_free(e);
    printf("test_mk48t02: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
