/*
 * test_gd5446.c - checks the LIBRARY: that retrochips_gd5446.h's calls
 * reach the verilated CL-GD5446 the way the header says (lanes, spaces,
 * ticks, the frame buffer, the two ways to a picture agreeing, the poll
 * boost), and measures the cost of a tick, a frame and a fill. The
 * chip's behaviour is tb/tb_gd5446's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_gd5446.h"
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

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static RetrochipsGd5446 *g;

static void wsr(int i, int v) { retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c4, 2, (unsigned)(i | v << 8)); }
static void wcr(int i, int v) { retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3d4, 2, (unsigned)(i | v << 8)); }
static void wgr(int i, int v) { retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3ce, 2, (unsigned)(i | v << 8)); }
static unsigned rgr(int i) {
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3ce, 1, (unsigned)i);
    return retrochips_gd5446_read(g, RETROCHIPS_GD5446_IO, 0x3cf, 1);
}

/* a w x h packed mode, as in tb_gd5446 */
static void set_mode(int w, int h, int pitch, int bpp, int hdr) {
    int chars = w / 8, htot = chars + 8, hbe = chars + 7;
    int vtot = h + 8, vde = h - 1, vbs = h, vbe = h + 7, vss = h + 2, vse = h + 5;
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c2, 1, 0x0f);
    wcr(0x11, 0x00);
    wcr(0x00, htot - 5); wcr(0x01, chars - 1); wcr(0x02, chars); wcr(0x03, hbe & 0x1f);
    wcr(0x04, chars + 2); wcr(0x05, ((chars + 5) & 0x1f) | ((hbe & 0x20) ? 0x80 : 0));
    wcr(0x06, (vtot - 2) & 0xff);
    wcr(0x07, (((vtot - 2) >> 8) & 1) | (((vde >> 8) & 1) << 1) | (((vss >> 8) & 1) << 2) |
              (((vbs >> 8) & 1) << 3) | 0x10 | ((((vtot - 2) >> 9) & 1) << 5) | (((vde >> 9) & 1) << 6) | (((vss >> 9) & 1) << 7));
    wcr(0x09, 0x40); wcr(0x10, vss & 0xff); wcr(0x11, vse & 0x0f); wcr(0x12, vde & 0xff);
    wcr(0x13, (pitch / 8) & 0xff); wcr(0x14, 0); wcr(0x15, vbs & 0xff); wcr(0x16, vbe & 0xff); wcr(0x18, 0xff);
    wcr(0x0c, 0); wcr(0x0d, 0); wcr(0x1b, 0x02 | (((pitch / 8) >> 8) & 1) << 4); wcr(0x1d, 0); wcr(0x1a, 0);
    wsr(0x07, 0xa0 | ((bpp == 8 ? 0 : bpp == 16 ? 3 : bpp == 24 ? 2 : 4) << 1) | 1);
    wsr(0x01, 0x01);
    for (int i = 0; i < 4; i++) retrochips_gd5446_read(g, RETROCHIPS_GD5446_IO, 0x3c6, 1);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c6, 1, (unsigned)hdr);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c6, 1, 0xff);
    wcr(0x17, 0xc3);
}

int main(void) {
    g = retrochips_gd5446_new();
    size_t vsz;
    uint8_t *vram = retrochips_gd5446_vram(g, &vsz);
    ck("the frame buffer is 4 Mbytes", vsz, 4u << 20);

    /* lanes and spaces */
    ck("PCI00 through the configuration space", retrochips_gd5446_read(g, RETROCHIPS_GD5446_CFG, 0, 4), 0x00b81013u);
    ck("a byte of it at offset 1", retrochips_gd5446_read(g, RETROCHIPS_GD5446_CFG, 1, 1), 0x10);
    ck("a word of it at offset 2", retrochips_gd5446_read(g, RETROCHIPS_GD5446_CFG, 2, 2), 0x00b8);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c2, 1, 0x01);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c4, 2, 0x1206);
    ck("a 16-bit I/O write is index then data: SR6 = 12h", (retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c4, 1, 6),
        retrochips_gd5446_read(g, RETROCHIPS_GD5446_IO, 0x3c5, 1)), 0x12);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_REGS, 0x14, 2, 0x5519);
    ck("BAR1 +14/+15: CR19 through the register window", (retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3d4, 1, 0x19),
        retrochips_gd5446_read(g, RETROCHIPS_GD5446_IO, 0x3d5, 1)), 0x55);
    uint64_t t0 = retrochips_gd5446_ticks(g);
    retrochips_gd5446_read(g, RETROCHIPS_GD5446_IO, 0x3cc, 1);
    ck("an access costs ticks (a lane a tick)", retrochips_gd5446_ticks(g) - t0 >= 5, 1);
    t0 = retrochips_gd5446_ticks(g);
    retrochips_gd5446_run(g, 1000);
    ck("run(1000) is 1000 ticks", (unsigned long)(retrochips_gd5446_ticks(g) - t0), 1000);

    /* the frame buffer through the apertures */
    wsr(0x02, 0x0f);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_MEM, 0x1000, 4, 0x11223344u);
    ck("aperture 0: the low byte at the low address", vram[0x1000] | vram[0x1003] << 8, 0x1144);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_MEM, 0x401000, 2, 0xaabbu);
    ck("aperture 1 swaps within the word", vram[0x1000] | vram[0x1001] << 8, 0xbbaa);
    ck("a byte read through aperture 0", retrochips_gd5446_read(g, RETROCHIPS_GD5446_MEM, 0x1001, 1), 0xbb);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_LEGACY, 0x20, 4, 0xcafef00du);
    ck("the legacy window at A0000h", retrochips_gd5446_read(g, RETROCHIPS_GD5446_MEM, 0x20, 4), 0xcafef00du);

    /* a fill through the engine, and the poll boost */
    wgr(0x0e, 0x20);
    wgr(0x01, 0x5a); wgr(0x20, 0xff); wgr(0x21, 0x01); wgr(0x22, 0xff); wgr(0x23, 0x00);
    wgr(0x24, 0x00); wgr(0x25, 0x02); wgr(0x30, 0xc0); wgr(0x32, 0x0d); wgr(0x33, 0x04);
    wgr(0x28, 0x00); wgr(0x29, 0x00); wgr(0x2a, 0x08);          /* 512 x 256 at 80000h */
    double a = now();
    t0 = retrochips_gd5446_ticks(g);
    wgr(0x31, 0x02);
    ck("the engine is busy", retrochips_gd5446_blt_busy(g), 1);
    int polls = 0;
    while (rgr(0x31) & 1) polls++;
    uint64_t fill_ticks = retrochips_gd5446_ticks(g) - t0;
    double fill_s = now() - a;
    ck("512 x 256 fill landed", vram[0x80000] | vram[0x80000 + 255 * 512 + 511] << 8, 0x5a5a);
    ck("...and polling GR31 made progress each read", polls < 100000, 1);
    retrochips_gd5446_set_poll_boost(g, 0);

    /* a picture both ways */
    for (int i = 0; i < 256; i++) {
        retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c8, 1, (unsigned)i);
        retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c9, 1, (unsigned)(i >> 2));
        retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c9, 1, (unsigned)((255 - i) >> 2));
        retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c9, 1, (unsigned)((i * 3) >> 2) & 0x3f);
    }
    enum { W = 128, H = 32 };
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 256 + x] = (uint8_t)(x * 2 + y * 3);
    set_mode(W, H, 256, 8, 0x00);
    int w, h, bpp;
    uint32_t hz, ft;
    ck("mode() reports the geometry", retrochips_gd5446_mode(g, &w, &h, &bpp, &hz, &ft) && w == W && h == H && bpp == 8, 1);
    ck("mode() reports the frame in ticks", ft, (unsigned long)((W / 8 + 8) * 8 * (H + 8)));
    ck("mode() reports VCLK3's reset frequency, 36.08 MHz", hz / 100000, 360);
    const uint32_t *pix;
    int fw, fh;
    retrochips_gd5446_run_frame(g, 10000000, &pix, &fw, &fh);   /* the part frame after the mode change */
    a = now();
    ck("run_frame gives a frame", retrochips_gd5446_run_frame(g, 10000000, &pix, &fw, &fh), 1);
    double frame_s = now() - a;
    ck("...of the mode's size", (unsigned long)(fw | fh << 16), (unsigned long)(W | H << 16));
    static uint32_t rendered[W * H];
    a = now();
    int n = retrochips_gd5446_render(g, rendered, W * H);
    double render_s = now() - a;
    ck("render() gives the same number of pixels", (unsigned long)n, W * H);
    int diff = 0;
    for (int i = 0; i < W * H; i++) if ((pix[i] & 0xffffff) != (rendered[i] & 0xffffff)) diff++;
    ck("the RTL frame and the rendered frame agree: pixels differing", (unsigned long)diff, 0);
    uint8_t i0 = vram[5 * 256 + 7];
    uint32_t want = ((uint32_t)(i0 >> 2) << 2 | (i0 >> 2) >> 4) << 16;
    ck("...and pixel (7,5) is palette[x*2+y*3]'s red", (pix[5 * W + 7] >> 16) & 0xff, want >> 16);

    /* 16 bpp both ways, with the cursor on */
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint16_t p = (uint16_t)(((x >> 2) << 11) | ((y << 1) << 5) | (31 - (x >> 2)));
            vram[y * 512 + 2 * x] = (uint8_t)p; vram[y * 512 + 2 * x + 1] = (uint8_t)(p >> 8);
        }
    uint32_t cb = (4u << 20) - 16384;
    for (int r = 0; r < 32; r++) { vram[cb + r * 4] = 0xff; vram[cb + r * 4 + 1] = 0x0f; vram[cb + 128 + r * 4 + 1] = 0xff; vram[cb + 128 + r * 4 + 2] = 0xff; }
    wsr(0x12, 0x02);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c8, 1, 0x00);
    for (int k = 0; k < 3; k++) retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c9, 1, 0x3f);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c8, 1, 0x0f);
    for (int k = 0; k < 3; k++) retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c9, 1, k == 1 ? 0x3f : 0);
    wsr(0x12, 0x01); wsr(0x13, 0x00);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c4, 2, (10 << 5) | 0x10);
    retrochips_gd5446_write(g, RETROCHIPS_GD5446_IO, 0x3c4, 2, (3 << 5) | 0x11);
    set_mode(W, H, 512, 16, 0xc1);
    retrochips_gd5446_run_frame(g, 10000000, &pix, &fw, &fh);
    ck("16-bpp frame", retrochips_gd5446_run_frame(g, 10000000, &pix, &fw, &fh) && fw == W && fh == H, 1);
    n = retrochips_gd5446_render(g, rendered, W * H);
    diff = 0;
    for (int i = 0; i < W * H; i++) if ((pix[i] & 0xffffff) != (rendered[i] & 0xffffff)) diff++;
    ck("16 bpp with the cursor: RTL and render agree: pixels differing", (unsigned long)diff, 0);
    ck("...the cursor's background is white (both planes' byte 1 bits 7:4)", pix[(3 + 4) * W + 10 + 8] & 0xffffff, 0xffffffu);
    ck("...the cursor's foreground is green (bits 3:0)", pix[(3 + 4) * W + 10 + 12] & 0xffffff, 0x00ff00u);
    unsigned u0 = retrochips_gd5446_underruns(g);
    retrochips_gd5446_run_frame(g, 10000000, &pix, &fw, &fh);
    ck("...no underruns in a steady frame", (retrochips_gd5446_underruns(g) - u0) & 0xffff, 0);

    /* cost */
    a = now();
    retrochips_gd5446_run(g, 2000000);
    double idle_ns = (now() - a) * 1e9 / 2000000;
    printf("  cost: %.0f ns per tick displaying %dx%d at 16 bpp (%.1f ms a frame of %u ticks); "
           "a 512x256 8-bpp fill %llu ticks, %.1f ms; render() %.2f ms a %dx%d frame\n",
           idle_ns, W, H, frame_s * 1e3, ft, (unsigned long long)fill_ticks, fill_s * 1e3, render_s * 1e3, W, H);

    retrochips_gd5446_free(g);
    printf("test_gd5446: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
