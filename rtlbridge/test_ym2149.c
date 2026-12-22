/*
 * test_ym2149.c - checks the LIBRARY: that retrochips_ym2149.h's calls
 * reach the verilated YM2149 and AY-3-8910 the way the header says
 * (ticks, the bus modes, select, levels per tick, render, ports, /SEL,
 * reset), and measures the cost of a tick. The chip's behaviour is
 * tb/tb_ym2149's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ym2149.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned long got, unsigned long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

enum { MIX = RETROCHIPS_YM2149_MIXER, AL = RETROCHIPS_YM2149_A_LEVEL };

int main(void) {
    RetrochipsYm2149 *r = retrochips_ym2149_new(RETROCHIPS_YM2149);

    retrochips_ym2149_write(r, RETROCHIPS_YM2149_B_FINE, 0x5a);
    ck("write then read by register number", retrochips_ym2149_read(r, 2), 0x5a);
    retrochips_ym2149_address(r, 3);
    retrochips_ym2149_write_data(r, 0x0c);
    ck("address mode then write mode", retrochips_ym2149_read(r, 3), 0x0c);
    retrochips_ym2149_address(r, 2);
    ck("read mode uses the latched address", retrochips_ym2149_read_data(r), 0x5a);
    ck("selected", retrochips_ym2149_selected(r), 1);
    retrochips_ym2149_address(r, 0x12);   /* DA4 set: another chip's */
    ck("DA7..DA4 not 0000 deselects", retrochips_ym2149_selected(r), 0);
    ck("a deselected read floats high", retrochips_ym2149_read_data(r), 0xff);

    uint64_t t0 = retrochips_ym2149_ticks(r);
    retrochips_ym2149_write(r, AL, 15);
    retrochips_ym2149_write(r, MIX, 0x3e);     /* tone A only */
    retrochips_ym2149_write(r, 0, 4);          /* half period 32 ticks */
    ck("register accesses take no tick", retrochips_ym2149_ticks(r) - t0, 0);

    uint8_t lv[3 * 256];
    retrochips_ym2149_tick_levels(r, 256, lv);
    int edges = 0, b_on = 1;
    for (int i = 1; i < 256; i++) edges += lv[3 * i] != lv[3 * i - 3];
    for (int i = 0; i < 256; i++) b_on &= lv[3 * i + 1] == 1;   /* B: L = 0, constant */
    ck("tick_levels: tone A changes every 32 ticks (7 or 8 edges in 256)", edges == 7 || edges == 8, 1);
    ck("tick_levels: channel B constant at level 1 (L = 0)", b_on, 1);
    ck("ticks() counts them", retrochips_ym2149_ticks(r) - t0, 256);
    retrochips_ym2149_set_sel(r, 0);
    retrochips_ym2149_tick_levels(r, 256, lv);
    edges = 0;
    for (int i = 1; i < 256; i++) edges += lv[3 * i] != lv[3 * i - 3];
    ck("/SEL low halves the rate (3 or 4 edges)", edges == 3 || edges == 4, 1);
    retrochips_ym2149_set_sel(r, 1);

    /* render: tone A at 2 MHz / (16 x 4) = 31250 Hz is far above a 1 kHz
     * host rate, so each sample is the mean of a square of 0 and 1 V */
    float out[3 * 100];
    uint64_t n = retrochips_ym2149_render(r, 2e6, 1000, out, 100);
    ck("render: 100 samples at 1 kHz from 2 MHz are 200000 ticks", n, 200000);
    ck("render: tone A averages to half of full scale",
       fabsf(out[3 * 50] - 0.5f) < 0.01f, 1);
    ck("render: channel B (L = 0) is dac[1]", fabsf(out[3 * 50 + 1] - retrochips_ym2149_dac[1]) < 1e-6f, 1);
    n = retrochips_ym2149_render(r, 2e6, 44100, out, 100);
    ck("render: fractional ticks carry (100 samples of 45.35 ticks)", n == 4535 || n == 4536, 1);
    retrochips_ym2149_write(r, MIX, 0x3f);
    retrochips_ym2149_render(r, 2e6, 44100, out, 2);
    ck("render: a constant L = 15 is 1.0", fabsf(out[3] - 1.0f) < 1e-5f, 1);
    ck("dac[31] is 1 and dac[0] is 0",
       retrochips_ym2149_dac[31] == 1.0f && retrochips_ym2149_dac[0] == 0.0f, 1);
    ck("dac[29] is the square root of a half (Fig. 1's .707)",
       fabsf(retrochips_ym2149_dac[29] - 0.7071f) < 0.0001f, 1);

    /* ports */
    uint8_t ao, aoe, bo, boe;
    retrochips_ym2149_set_ports(r, 0x12, 0x34);
    retrochips_ym2149_write(r, MIX, 0x3f);
    ck("port A as input reads the pins", retrochips_ym2149_read(r, 14), 0x12);
    retrochips_ym2149_write(r, MIX, 0x7f);
    retrochips_ym2149_write(r, 14, 0xa5);
    retrochips_ym2149_ports(r, &ao, &aoe, &bo, &boe);
    ck("port A as output drives RE", ao | aoe << 8, 0xffa5);
    ck("port B still an input", boe, 0);
    ck("port B reads its pins", retrochips_ym2149_read(r, 15), 0x34);

    retrochips_ym2149_reset(r);
    ck("reset clears the registers", retrochips_ym2149_read(r, 2), 0);
    retrochips_ym2149_ports(r, &ao, &aoe, &bo, &boe);
    ck("reset makes the ports inputs", aoe | boe, 0);

    /* cost: all three tones, noise and the envelope running */
    retrochips_ym2149_write(r, 0, 1); retrochips_ym2149_write(r, 2, 3);
    retrochips_ym2149_write(r, 4, 7); retrochips_ym2149_write(r, 6, 1);
    retrochips_ym2149_write(r, 11, 1); retrochips_ym2149_write(r, 13, 0x0e);
    retrochips_ym2149_write(r, AL, 0x10); retrochips_ym2149_write(r, MIX, 0x00);
    struct timespec a, b;
    const uint64_t N = 2000000;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &a);
    retrochips_ym2149_tick(r, N);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / N;
    float *buf = malloc(sizeof(float) * 3 * 44100);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &a);
    retrochips_ym2149_render(r, 2e6, 44100, buf, 44100);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
    double rs = (b.tv_sec - a.tv_sec) + (b.tv_nsec - a.tv_nsec) / 1e9;
    free(buf);
    printf("  cost: %.1f ns of CPU time per CLOCK tick (1 s at 2 MHz = %.0f ms); "
           "render of 1 s at 44.1 kHz = %.0f ms\n", ns, ns * 2e6 / 1e6, rs * 1e3);
    retrochips_ym2149_free(r);

    /* the AY build */
    r = retrochips_ym2149_new(RETROCHIPS_AY8910);
    retrochips_ym2149_write(r, MIX, 0x3f);
    retrochips_ym2149_write(r, AL, 7);
    uint8_t l3[3];
    retrochips_ym2149_levels(r, l3);
    ck("AY: a fixed level 7 is 14 on the 5-bit port", l3[0], 14);
    retrochips_ym2149_render(r, 1e6, 1000, out, 1);
    ck("AY: render reads level 14 as the YM's fixed 7 (dac[15])", fabsf(out[0] - retrochips_ym2149_dac[15]) < 1e-6f, 1);
    retrochips_ym2149_write(r, AL, 0);
    retrochips_ym2149_render(r, 1e6, 1000, out, 1);
    ck("AY: level 0 is 0 V", out[0] == 0.0f, 1);
    retrochips_ym2149_write(r, 13, 0x0f);
    ck("AY: registers read back", retrochips_ym2149_read(r, 13), 0x0f);
    retrochips_ym2149_free(r);

    printf("test_ym2149: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
