// tb_gd5446.cpp - testbench for the CL-GD5446 core (rtl/gd5446/gd5446.sv).
//
// Every expectation is from the CL-GD5446 Technical Reference Manual
// (November 1996) or is an image worked out on paper from the bytes the
// test itself put in display memory: a gradient, a pattern, a cursor.
// The TRM page is given where a check depends on a number from it.
// Nothing is copied from a run of the core.
//
// The board: a 4-Mbyte display memory answered in the same clock, the
// host port driven as PCI lanes, pclk_en held high so a pixel is a
// clock. Frames are captured from pix_de/pix_rgb and written as PPMs in
// obj/ so they can be looked at.
//
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Vgd5446.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

static Vgd5446 *m;
static int checks, fails;
static uint8_t vram[4 * 1024 * 1024];
static uint64_t cycles;

static void ck(const char *what, uint64_t got, uint64_t want) {
    checks++;
    if (got == want) printf("  ok   %s\n", what);
    else { printf("  FAIL %s: got %llx want %llx\n", what, (unsigned long long)got, (unsigned long long)want); fails++; }
}
static void ckf(const char *what, bool ok) { ck(what, ok ? 1 : 0, 1); }

// ---- frame capture --------------------------------------------------------------

static std::vector<uint32_t> frame;          // the last complete frame
static std::vector<uint32_t> frame_cur;      // the frame being captured
static int frame_w, frame_h, cap_x, cap_y, cap_w, cap_w_cur;
static bool cap_on, last_de;
static int frames_seen;
static uint16_t underruns_at_start, underruns_frame;   // during the last complete frame

static void tick() {
    m->clk = 0;
    m->eval();
    // the display memory: one qword a clock
    m->m_ack = m->m_req;
    if (m->m_req) {
        uint32_t a = (uint32_t)m->m_addr * 8;
        if (m->m_we) {
            for (int i = 0; i < 8; i++)
                if (m->m_be & (1 << i)) vram[a + i] = (uint8_t)(m->m_wdata >> (8 * i));
        } else {
            uint64_t q = 0;
            for (int i = 0; i < 8; i++) q |= (uint64_t)vram[a + i] << (8 * i);
            m->m_rdata = q;
        }
    }
    m->eval();
    m->clk = 1;
    m->eval();
    cycles++;
    // capture
    if (m->frame) {
        // the frame just finished is the one the tests look at
        frame = frame_cur;
        cap_w = cap_w_cur;
        underruns_frame = (uint16_t)(m->fifo_underruns - underruns_at_start);
        underruns_at_start = m->fifo_underruns;
        frames_seen++;
        cap_on = true;
        cap_x = cap_y = 0;
        cap_w_cur = 0;
        frame_cur.assign((size_t)frame_w * frame_h, 0xff000000u);
    }
    if (cap_on && m->pclk_en) {
        if (m->pix_de) {
            size_t idx = (size_t)cap_y * frame_w + cap_x;
            if (cap_x < frame_w && cap_y < frame_h && idx < frame_cur.size()) frame_cur[idx] = m->pix_rgb;
            cap_x++;
        } else if (last_de) {
            cap_w_cur = cap_x;
            cap_x = 0;
            cap_y++;
        }
        last_de = m->pix_de;
    }
}

static void ticks(int n) { while (n-- > 0) tick(); }

// ---- the host port --------------------------------------------------------------

enum { SP_IO = 0, SP_BAR0 = 1, SP_BAR1 = 2, SP_CFG = 3, SP_LEGACY = 4 };

static uint32_t host(int space, uint32_t addr, bool we, unsigned be, uint32_t wdata) {
    m->h_space = space;
    m->h_addr = addr;
    m->h_we = we;
    m->h_be = be;
    m->h_wdata = wdata;
    m->h_req = 1;
    int n = 0;
    do {
        tick();
        if (++n > 200000) { printf("  host access timed out (space %d addr %x)\n", space, addr); fails++; break; }
    } while (!m->h_ack);
    uint32_t v = m->h_rdata;
    m->h_req = 0;
    tick();
    return v;
}

static void out8(uint32_t port, uint8_t v) {
    int l = port & 3;
    host(SP_IO, port & ~3u, true, 1u << l, (uint32_t)v << (8 * l));
}
static uint8_t in8(uint32_t port) {
    int l = port & 3;
    return (uint8_t)(host(SP_IO, port & ~3u, false, 1u << l, 0) >> (8 * l));
}
// a 16-bit I/O write: lane 0 = low byte (the index), lane 1 = high (the data)
static void out16(uint32_t port, uint16_t v) {
    int l = port & 3;
    host(SP_IO, port & ~3u, true, 3u << l, (uint32_t)v << (8 * l));
}
static void wsr(uint8_t i, uint8_t v) { out8(0x3c4, i); out8(0x3c5, v); }
static uint8_t rsr(uint8_t i) { out8(0x3c4, i); return in8(0x3c5); }
static void wgr(uint8_t i, uint8_t v) { out8(0x3ce, i); out8(0x3cf, v); }
static uint8_t rgr(uint8_t i) { out8(0x3ce, i); return in8(0x3cf); }
static void wcr(uint8_t i, uint8_t v) { out8(0x3d4, i); out8(0x3d5, v); }
static uint8_t rcr(uint8_t i) { out8(0x3d4, i); return in8(0x3d5); }

static uint32_t mem_rd32(uint32_t a) { return host(SP_BAR0, a & ~3u, false, 0xf, 0); }
static void mem_wr32(uint32_t a, uint32_t v) { host(SP_BAR0, a & ~3u, true, 0xf, v); }
static void mem_wr8(uint32_t a, uint8_t v) { host(SP_BAR0, a & ~3u, true, 1u << (a & 3), (uint32_t)v << (8 * (a & 3))); }
static uint8_t mem_rd8(uint32_t a) { return (uint8_t)(mem_rd32(a) >> (8 * (a & 3))); }

static uint32_t cfg_rd(uint32_t off) { return host(SP_CFG, off, false, 0xf, 0); }
static void cfg_wr(uint32_t off, uint32_t v) { host(SP_CFG, off, true, 0xf, v); }

static void set_pal(uint8_t i, uint8_t r, uint8_t g, uint8_t b) {
    out8(0x3c8, i); out8(0x3c9, r); out8(0x3c9, g); out8(0x3c9, b);
}

static void reset() {
    m->rst = 1;
    m->h_req = 0;
    m->pclk_en = 1;
    m->ddc_scl_in = 1;
    m->ddc_sda_in = 1;
    ticks(4);
    m->rst = 0;
    ticks(2);
    out8(0x3c2, 0x01);              // MISC[0]: the CRTC at 3D4/3D5 (it resets to 3B4)
}

// 6-bit palette component to 8 bits, as the core's DAC output is defined
static inline uint32_t c6(uint8_t c) { c &= 0x3f; return ((uint32_t)c << 2) | (c >> 4); }
static inline uint32_t c5(uint32_t c) { c &= 0x1f; return (c << 3) | (c >> 2); }
static inline uint32_t c6x(uint32_t c) { c &= 0x3f; return (c << 2) | (c >> 4); }

// ---- the blitter from the host's side -------------------------------------------

static void wait_blt() {
    int n = 0;
    while (rgr(0x31) & 1) {
        if (++n > 100000) { printf("  blitter did not finish\n"); fails++; break; }
    }
}

struct Blt {
    uint32_t fg = 0, bg = 0;
    uint16_t width = 0, height = 0, dpitch = 0, spitch = 0;
    uint32_t dst = 0, src = 0;
    uint8_t clip = 0, mode = 0, rop = 0x0d, ext = 0;
    uint16_t transp = 0;
};

static void blt_program(const Blt &b) {
    wgr(0x00, b.bg & 0xff); wgr(0x10, (b.bg >> 8) & 0xff); wgr(0x12, (b.bg >> 16) & 0xff); wgr(0x14, b.bg >> 24);
    wgr(0x01, b.fg & 0xff); wgr(0x11, (b.fg >> 8) & 0xff); wgr(0x13, (b.fg >> 16) & 0xff); wgr(0x15, b.fg >> 24);
    wgr(0x20, b.width & 0xff); wgr(0x21, b.width >> 8);
    wgr(0x22, b.height & 0xff); wgr(0x23, b.height >> 8);
    wgr(0x24, b.dpitch & 0xff); wgr(0x25, b.dpitch >> 8);
    wgr(0x26, b.spitch & 0xff); wgr(0x27, b.spitch >> 8);
    wgr(0x2c, b.src & 0xff); wgr(0x2d, (b.src >> 8) & 0xff); wgr(0x2e, (b.src >> 16) & 0xff);
    wgr(0x2f, b.clip);
    wgr(0x30, b.mode);
    wgr(0x32, b.rop);
    wgr(0x33, b.ext);
    wgr(0x34, b.transp & 0xff); wgr(0x35, b.transp >> 8);
    // the destination address last: with autostart it completes the set (9.4.3.3)
    wgr(0x28, b.dst & 0xff); wgr(0x29, (b.dst >> 8) & 0xff); wgr(0x2a, (b.dst >> 16) & 0xff);
}

static void blt_run(const Blt &b) {
    blt_program(b);
    wgr(0x31, 0x02);
    wait_blt();
}

static bool vram_is(uint32_t a, const uint8_t *want, size_t n) {
    return memcmp(&vram[a], want, n) == 0;
}

// ---- the display -------------------------------------------------------------------

// Program a packed-pixel mode of w x h with the given pitch (bytes), as
// Linux cirrusfb and Picasso96 program the chip: the CRTC in characters
// of eight pixels (Table 4-2), SR7 for the data path (8.2), the start
// address in dwords (Table 4-3), the offset in units of eight bytes.
static void set_mode(int w, int h, int pitch, int bpp, uint8_t hdr_val, uint32_t start = 0) {
    int chars = w / 8;
    int htot = chars + 8;           // 8 characters of blanking
    wcr(0x11, 0x00);                // unprotect CR0-7
    wcr(0x00, (uint8_t)(htot - 5));
    wcr(0x01, (uint8_t)(chars - 1));
    wcr(0x02, (uint8_t)chars);      // blank start
    int hbe = chars + 7;            // blank end
    wcr(0x03, (uint8_t)(hbe & 0x1f));
    wcr(0x04, (uint8_t)(chars + 2));
    wcr(0x05, (uint8_t)(((chars + 5) & 0x1f) | ((hbe & 0x20) ? 0x80 : 0)));
    int vtot = h + 8;
    int vde = h - 1, vbs = h, vbe = h + 7, vss = h + 2, vse = h + 5;
    wcr(0x06, (uint8_t)((vtot - 2) & 0xff));
    uint8_t cr7 = (uint8_t)((((vtot - 2) >> 8) & 1) | (((vde >> 8) & 1) << 1) | (((vss >> 8) & 1) << 2) |
                            (((vbs >> 8) & 1) << 3) | (1 << 4) |
                            (((vtot - 2) >> 9 & 1) << 5) | (((vde >> 9) & 1) << 6) | (((vss >> 9) & 1) << 7));
    wcr(0x07, cr7);
    wcr(0x09, (uint8_t)(((vbs >> 9) & 1) << 5 | 1 << 6));   // line compare bit 9 = 1: never
    wcr(0x10, (uint8_t)(vss & 0xff));
    wcr(0x11, (uint8_t)(vse & 0x0f));                          // interrupt held clear (CR11[4] = 0)
    wcr(0x12, (uint8_t)(vde & 0xff));
    wcr(0x13, (uint8_t)((pitch / 8) & 0xff));
    wcr(0x14, 0x00);
    wcr(0x15, (uint8_t)(vbs & 0xff));
    wcr(0x16, (uint8_t)(vbe & 0xff));
    wcr(0x18, 0xff);
    uint32_t sa = start / 4;
    wcr(0x0c, (uint8_t)(sa >> 8));
    wcr(0x0d, (uint8_t)sa);
    wcr(0x1b, (uint8_t)(((sa >> 16) & 1) | (((sa >> 17) & 3) << 2) | (((pitch / 8) >> 8) & 1) << 4 | 0x02));
    wcr(0x1d, (uint8_t)(((sa >> 19) & 1) << 7));
    wcr(0x1a, 0x00);
    uint8_t path = bpp == 8 ? 0 : bpp == 16 ? 3 : bpp == 24 ? 2 : 4;
    wsr(0x07, (uint8_t)(0xa0 | (path << 1) | 1));
    wsr(0x01, 0x01);                // screen on
    // HDR: four reads of 3C6 then the write (8.37)
    in8(0x3c6); in8(0x3c6); in8(0x3c6); in8(0x3c6);
    out8(0x3c6, hdr_val);
    out8(0x3c6, 0xff);              // pixel mask
    out8(0x3c2, 0x0f);              // VCLK3, colour, sync polarity positive
    wcr(0x17, 0xc3);                // timing enable, byte mode
    frame_w = w;
    frame_h = h;
}

// run until a whole frame has been captured: the one between the second
// and third vertical syncs from now, so the first (part) frame after a
// mode change is skipped
static void grab_frame() {
    int target = frames_seen + 3;
    uint64_t t0 = cycles;
    while (frames_seen < target) {
        tick();
        if (cycles - t0 > 50000000ull) { printf("  no frame\n"); fails++; return; }
    }
}

static void write_ppm(const char *name, const std::vector<uint32_t> &f, int w, int h) {
    FILE *fp = fopen(name, "wb");
    if (!fp) return;
    fprintf(fp, "P6\n%d %d\n255\n", w, h);
    for (int i = 0; i < w * h; i++) {
        uint8_t px[3] = { (uint8_t)(f[i] >> 16), (uint8_t)(f[i] >> 8), (uint8_t)f[i] };
        fwrite(px, 1, 3, fp);
    }
    fclose(fp);
}

static int frame_mismatches(const std::vector<uint32_t> &want, int *first) {
    int bad = 0;
    *first = -1;
    if (frame.size() < want.size()) return (int)want.size();
    for (size_t i = 0; i < want.size(); i++)
        if ((frame[i] & 0xffffff) != (want[i] & 0xffffff)) { if (*first < 0) *first = (int)i; bad++; }
    if (bad)
        printf("  first mismatch at %d (x %d y %d): got %06x want %06x\n", *first, *first % frame_w, *first / frame_w,
               frame[*first] & 0xffffff, want[*first] & 0xffffff);
    return bad;
}

// ---- tests -----------------------------------------------------------------------------

static void test_reset_and_ids() {
    printf("-- reset values, identification\n");
    ck("CR27 reads B8h (101110b in 7:2, TRM 8.36)", rcr(0x27), 0xb8);
    ck("PCI00 is 00B81013h (TRM 7.1)", cfg_rd(0x00), 0x00b81013u);
    ck("PCI08 class code 030000h (TRM 7.3)", cfg_rd(0x08) >> 8, 0x030000u);
    ck("PCI04 DEVSEL timing medium, nothing enabled (TRM 7.2)", cfg_rd(0x04), 0x02000000u);
    ck("PCI3C interrupt pin 01h when claimed (TRM 7.10)", (cfg_rd(0x3c) >> 8) & 0xff, 0x01);
    // VCLK reset values, TRM 8.5
    ck("SRB VCLK0 numerator 66h", rsr(0x0b), 0x66);
    ck("SR1B VCLK0 denominator 3Bh", rsr(0x1b), 0x3b);
    ck("SRC VCLK1 numerator 5Bh", rsr(0x0c), 0x5b);
    ck("SR1C VCLK1 denominator 2Fh", rsr(0x1c), 0x2f);
    ck("SRD VCLK2 numerator 45h", rsr(0x0d), 0x45);
    ck("SR1D VCLK2 denominator 30h", rsr(0x1d), 0x30);
    ck("SRE VCLK3 numerator 7Eh", rsr(0x0e), 0x7e);
    ck("SR1E VCLK3 denominator 33h", rsr(0x1e), 0x33);
    // the synthesiser outputs follow MISC[3:2] (TRM 9.9.1.2, Table 9-39)
    out8(0x3c2, 0x01);
    ck("MISC[3:2]=00: VCLK0 N=102 D=29 P=1", ((uint32_t)m->vclk_num << 16) | ((uint32_t)m->vclk_den << 8) | m->vclk_ps, (102u << 16) | (29u << 8) | 1);
    out8(0x3c2, 0x05);
    ck("MISC[3:2]=01: VCLK1 N=91 D=23 P=1", ((uint32_t)m->vclk_num << 16) | ((uint32_t)m->vclk_den << 8) | m->vclk_ps, (91u << 16) | (23u << 8) | 1);
    out8(0x3c2, 0x09);
    ck("MISC[3:2]=10: VCLK2 N=69 D=24 P=0", ((uint32_t)m->vclk_num << 16) | ((uint32_t)m->vclk_den << 8) | m->vclk_ps, (69u << 16) | (24u << 8) | 0);
    out8(0x3c2, 0x0d);
    ck("MISC[3:2]=11: VCLK3 N=126 D=25 P=1", ((uint32_t)m->vclk_num << 16) | ((uint32_t)m->vclk_den << 8) | m->vclk_ps, (126u << 16) | (25u << 8) | 1);
    wsr(0x0e, 0x65); wsr(0x1e, 0x3b);          // Picasso96 programs VCLK3 = 65h/3Bh
    ck("VCLK3 reprogrammed: N=65h D=1Dh P=1", ((uint32_t)m->vclk_num << 16) | ((uint32_t)m->vclk_den << 8) | m->vclk_ps, (0x65u << 16) | (0x1du << 8) | 1);
    wsr(0x1f, 0x6d);
    ck("SR1F: MCLK divisor and MCLK-as-VCLK", ((uint32_t)m->vclk_mclk << 8) | m->mclk_div, 0x100 | 0x2d);
    wsr(0x1f, 0x2d);
    ck("HDR resets to 0 (TRM 8.37)", (in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6)), 0x00);
    ck("pixel mask reads FFh after the HDR access", in8(0x3c6), 0xff);
    ck("GRC colour key compare resets to FFh (TRM 8.22)", rgr(0x0c), 0xff);
    ck("SR6 reads FFh until the key is written (TRM 8.1)", rsr(0x06), 0xff);
    wsr(0x06, 0x12);
    ck("SR6 reads 12h after 12h", rsr(0x06), 0x12);
    wsr(0x06, 0x34);
    ck("SR6 reads FFh after any other value", rsr(0x06), 0xff);
}

static void test_io_mechanics() {
    printf("-- I/O mechanics\n");
    // index and data in one 16-bit write (TRM 9-4): AL = index, AH = data
    out16(0x3c4, 0x1206);
    ck("16-bit write to 3C4: index 06, data 12 (SR6 key)", rsr(0x06), 0x12);
    out16(0x3c4, 0x5a14);
    ck("16-bit write: SR14 scratch = 5Ah", rsr(0x14), 0x5a);
    out16(0x3ce, 0x7709);
    ck("16-bit write to 3CE: GR9 = 77h", rgr(0x09), 0x77);
    out16(0x3d4, 0x3319);
    ck("16-bit write to 3D4: CR19 = 33h", rcr(0x19), 0x33);
    // SRX index is 5 bits
    out8(0x3c4, 0xf4);
    ck("SRX keeps 5 bits of index", in8(0x3c4) & 0x1f, 0x14);
    // attribute controller: the flip-flop (TRM 9-4, CR24)
    in8(0x3da);
    out8(0x3c0, 0x11);
    ck("CR24[7]: toggle points at data after the index write", rcr(0x24) >> 7, 1);
    out8(0x3c0, 0x2a);
    ck("CR24[7]: back to index after the data write", rcr(0x24) >> 7, 0);
    ck("CR26: the attribute index written", rcr(0x26), 0x11);
    in8(0x3da); out8(0x3c0, 0x11);
    ck("AR11 reads back through 3C1", in8(0x3c1), 0x2a);
    out8(0x3c0, 0x00); in8(0x3da);
    out8(0x3c0, 0x20);
    ck("ARX bit 5 (display enable) reads back at 3C0", in8(0x3c0) & 0x20, 0x20);
    // MISC readback at 3CC, FC at 3CA (Table 9-1)
    out8(0x3c2, 0xe3);
    ck("MISC written at 3C2 reads at 3CC", in8(0x3cc), 0xe3);
    out8(0x3da, 0x0a);
    ck("FC written at 3DA reads at 3CA", in8(0x3ca), 0x0a);
    // monochrome addressing: MISC[0] = 0 puts the CRTC at 3B4/3B5
    out8(0x3c2, 0xe2);
    out8(0x3b4, 0x19); out8(0x3b5, 0x44);
    ck("MISC[0]=0: CRTC at 3B5, nothing at 3D5", (in8(0x3b5) << 8) | in8(0x3d5), 0x44ff);
    out8(0x3c2, 0xe3);
    ck("...and at 3D5 again with MISC[0]=1", rcr(0x19), 0x44);
    // CR11[7] protects CR0-CR7 except CR7[4]
    wcr(0x00, 0x5f); wcr(0x07, 0x00);
    wcr(0x11, 0x80);
    wcr(0x00, 0x11); wcr(0x07, 0xff);
    ck("CR11[7]: CR0 write refused", rcr(0x00), 0x5f);
    ck("CR11[7]: only CR7[4] taken", rcr(0x07), 0x10);
    wcr(0x11, 0x00);
    wcr(0x00, 0x11);
    ck("CR0 writable again", rcr(0x00), 0x11);
    // CR50-CR5E (video capture, chapter 6) are their own registers: with a
    // six-bit index CR57 lands on CR17 and the CRTC stops (Picasso96 writes
    // all of them to turn capture off)
    {
        uint8_t cr17 = rcr(0x17), cr11 = rcr(0x11);
        wcr(0x57, 0x38); wcr(0x51, 0x5a);
        ck("CR57 does not land on CR17", rcr(0x17), cr17);
        ck("CR51 does not land on CR11", rcr(0x11), cr11);
        ck("CR57 reads back", rcr(0x57), 0x38);
        ck("CR51 reads back", rcr(0x51), 0x5a);
        out8(0x3d4, 0x57);
        ck("CRX holds index 57h", in8(0x3d4), 0x57);
        wcr(0x57, 0x00); wcr(0x51, 0x00);
    }
    // HDR access: four reads of 3C6 (TRM 8.37, 9.2.9)
    out8(0x3c6, 0x55);
    in8(0x3c6); in8(0x3c6); in8(0x3c6);
    out8(0x3c6, 0xaa);
    ck("three reads then a write: pixel mask, not HDR", (in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6)), 0x00);
    in8(0x3c6); in8(0x3c6); in8(0x3c6); in8(0x3c6);
    out8(0x3c6, 0xc1);
    ck("four reads then a write: HDR = C1h", (in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6), in8(0x3c6)), 0xc1);
    in8(0x3c6); in8(0x3c6); in8(0x3c6);
    out8(0x3c8, 0x00);                        // another DAC access resets the count
    in8(0x3c6);
    ck("a 3C8 access resets the HDR count", in8(0x3c6), 0xaa);
    // the DAC (TRM 4.10-4.13)
    set_pal(5, 1, 2, 3);
    set_pal(6, 4, 5, 6);
    ck("3C8 increments after three data writes", in8(0x3c8), 7);
    out8(0x3c7, 5);
    ck("3C7 read: DAC state 11b (read)", in8(0x3c7), 0x03);
    ck("palette 5 reads back R", in8(0x3c9), 1);
    ck("palette 5 reads back G", in8(0x3c9), 2);
    ck("palette 5 reads back B", in8(0x3c9), 3);
    ck("the read address incremented to 6: R", in8(0x3c9), 4);
    out8(0x3c8, 9);
    ck("3C7 read: DAC state 00b after a write address", in8(0x3c7), 0x00);
    // cursor position by 16-bit writes (TRM 8.7, 9.14.2: AX = x << 5 | 10h)
    out16(0x3c4, (uint16_t)((0x2ab << 5) | 0x10));
    out16(0x3c4, (uint16_t)((0x155 << 5) | 0x11));
    ck("SR10 holds cursor X bits 10:3", rsr(0x10), 0x2ab >> 3);
    out8(0x3c4, 0x10);
    ck("3C4 read returns cursor X bits 2:0 in 7:5", in8(0x3c4) >> 5, 0x2ab & 7);
    out8(0x3c4, 0x11);
    ck("3C4 read returns cursor Y bits 2:0 in 7:5", in8(0x3c4) >> 5, 0x155 & 7);
    ck("SR11 holds cursor Y bits 10:3", rsr(0x11), 0x155 >> 3);
    // GR0/GR1 are 4 bits unless GRB[2] (TRM 8.21)
    wgr(0x0b, 0x00); wgr(0x00, 0xff); wgr(0x01, 0xa5);
    ck("GR0/GR1 keep eight bits (the BitBLT colours, TRM 5.1)", (rgr(0x00) << 8) | rgr(0x01), 0xffa5);
    // GR33 write protect (TRM 5.12, 8.24)
    wgr(0x0e, 0x00); wgr(0x31, 0x00); wgr(0x33, 0x07);
    ck("GR33 refused without GR31[7] or GRE[5]", rgr(0x33), 0x00);
    wgr(0x0e, 0x20); wgr(0x33, 0x07);
    ck("GR33 taken with GRE[5]", rgr(0x33), 0x07);
    wgr(0x33, 0x00); wgr(0x0e, 0x00);
    // GR17 bits 1:0 are the line counter, read only
    wgr(0x17, 0xff);
    ck("GR17[7:2] writable, 1:0 the line counter", rgr(0x17) & 0xfc, 0xfc);
    wgr(0x17, 0x00);
    // BAR1 register window (Table 9-3): offsets 04/05 = 3C4/3C5, 14/15 = 3D4/3D5
    host(SP_BAR1, 0x04, true, 0x3, 0x0066 | (0x6a << 8));
    ck("BAR1 +04/+05: SR6 key written through the window", rsr(0x06), 0xff);
    host(SP_BAR1, 0x04, true, 0x3, 0x0006 | (0x12 << 8));
    ck("BAR1 +04/+05: SR6 = 12h", rsr(0x06), 0x12);
    host(SP_BAR1, 0x14, true, 0x3, 0x0019 | (0x99 << 8));
    ck("BAR1 +14/+15: CR19 = 99h", rcr(0x19), 0x99);
    ck("BAR1 +15 reads the CRTC data", (host(SP_BAR1, 0x14, false, 0x2, 0) >> 8) & 0xff, 0x99);
    // DDC (TRM 8.3): with SR8[6] the pin states read back in bits 7 and 2
    wsr(0x08, 0x43);
    m->ddc_sda_in = 0; m->ddc_scl_in = 1; m->eval();
    ck("SR8[7] is DDCDAT, SR8[2] DDCCLK", rsr(0x08) & 0x84, 0x04);
    ck("SR8[1:0] = 11: both lines released", (m->ddc_sda_pull << 1) | m->ddc_scl_pull, 0);
    wsr(0x08, 0x40);
    ck("SR8[1:0] = 00: both lines pulled low", (m->ddc_sda_pull << 1) | m->ddc_scl_pull, 3);
    wsr(0x08, 0x00);
    m->ddc_sda_in = 1;
}

static void test_pci_config() {
    printf("-- PCI configuration\n");
    cfg_wr(0x10, 0xffffffffu);
    ck("PCI10 (BAR0) keeps bits 31:25, 32 Mbytes (TRM 7.4 Rev B)", cfg_rd(0x10), 0xfe000000u);
    cfg_wr(0x10, 0x40000000u);
    ck("PCI10 = 40000000h", cfg_rd(0x10), 0x40000000u);
    cfg_wr(0x14, 0xffffffffu);
    ck("PCI14 (BAR1) keeps bits 31:12, 4 Kbytes memory (TRM 7.6)", cfg_rd(0x14), 0xfffff000u);
    cfg_wr(0x18, 0xffffffffu);
    ck("PCI18 (GPIO) reads 0: disabled by the straps (TRM 7.7)", cfg_rd(0x18), 0);
    cfg_wr(0x30, 0xffffffffu);
    ck("PCI30 keeps bits 31:14 and the enable (TRM 7.9)", cfg_rd(0x30), 0xffffc001u);
    cfg_wr(0x30, 0);
    cfg_wr(0x04, 0x27);
    ck("PCI04 bits 0, 1 and 5 writable", cfg_rd(0x04) & 0xff, 0x23);
    cfg_wr(0x3c, 0x0000ff0bu);
    ck("PCI3C interrupt line byte writable, pin stays 01", cfg_rd(0x3c) & 0xffff, 0x010b);
    ck("PCI2C subsystem IDs read 0 (no ROM to load them from)", cfg_rd(0x2c), 0);
}

static void test_memory_apertures() {
    printf("-- display memory apertures\n");
    memset(vram, 0, sizeof vram);
    wsr(0x02, 0x0f);
    mem_wr32(0x001000, 0x11223344u);
    const uint8_t ap0[4] = {0x44, 0x33, 0x22, 0x11};
    ckf("aperture 0: no swap, byte 0 is the low byte (Table 9-6)", vram_is(0x1000, ap0, 4));
    ck("aperture 0 reads it back", mem_rd32(0x001000), 0x11223344u);
    mem_wr32(0x401000, 0x11223344u);
    const uint8_t ap1[4] = {0x33, 0x44, 0x11, 0x22};
    ckf("aperture 1: bytes swapped within words", vram_is(0x1000, ap1, 4));
    ck("aperture 1 reads back what it wrote", mem_rd32(0x401000), 0x11223344u);
    ck("...which aperture 0 sees word-swapped", mem_rd32(0x001000), 0x22114433u);
    mem_wr32(0x801000, 0x11223344u);
    const uint8_t ap2[4] = {0x11, 0x22, 0x33, 0x44};
    ckf("aperture 2: bytes swapped within dwords", vram_is(0x1000, ap2, 4));
    ck("aperture 2 reads back what it wrote", mem_rd32(0x801000), 0x11223344u);
    ck("...which aperture 0 sees reversed", mem_rd32(0x001000), 0x44332211u);
    mem_wr8(0x801001, 0x99);
    ck("aperture 2: a byte at +1 lands at +2", vram[0x1002], 0x99);
    // the odd qword half
    mem_wr32(0x001004, 0xdeadbeefu);
    ck("the upper dword of a qword", mem_rd32(0x001004), 0xdeadbeefu);
    ck("the lower dword untouched but for that byte", mem_rd32(0x001000), 0x44992211u);
    // SR2 as a byte write protect (TRM 4.17, 9.4.11.3)
    memset(&vram[0x2000], 0xee, 16);
    wsr(0x02, 0x05);
    mem_wr32(0x002000, 0x11223344u);
    mem_wr32(0x002004, 0x55667788u);
    const uint8_t sr2a[8] = {0x44, 0xee, 0x22, 0xee, 0x88, 0xee, 0x66, 0xee};
    ckf("SR2[3:0] = 0101: lanes 0 and 2 of each dword written", vram_is(0x2000, sr2a, 8));
    wgr(0x0b, 0x04);
    wsr(0x02, 0xf0);
    memset(&vram[0x2000], 0xee, 16);
    mem_wr32(0x002000, 0x11223344u);
    mem_wr32(0x002004, 0x55667788u);
    const uint8_t sr2b[8] = {0xee, 0xee, 0xee, 0xee, 0x88, 0x77, 0x66, 0x55};
    ckf("GRB[2]: SR2 is eight lanes of the qword", vram_is(0x2000, sr2b, 8));
    wgr(0x0b, 0x00);
    wsr(0x02, 0x0f);
    // the top of memory: MMIO when SR17[2] and SR17[6]
    wsr(0x17, 0x44);
    host(SP_BAR0, 0x3fff08, true, 0xf, 0x00050021u);     // width 21h, height 5
    ck("MMIO in the top 256 bytes: GR20/GR21 width", (rgr(0x21) << 8) | rgr(0x20), 0x0021);
    ck("MMIO in the top 256 bytes: GR22 height", rgr(0x22), 0x05);
    uint8_t save = vram[0x3fff08];
    ckf("...and the frame buffer bytes there are not written", save == 0);
    host(SP_BAR0, 0x3ffe08, true, 0xf, 0x0badcafeu);
    ck("...and 512 bytes below the top is still memory", mem_rd32(0x3ffe08), 0x0badcafeu);
    wsr(0x17, 0x00);
    host(SP_BAR0, 0x3fff08, true, 0xf, 0x12345678u);
    ck("without SR17[2] the same address is memory", mem_rd32(0x3fff08), 0x12345678u);
    // legacy window (TRM 8.19-8.21): A0000 64K with GR9 offset, 4K granularity
    wgr(0x06, 0x05);                                      // 64K at A0000, graphics
    wgr(0x0b, 0x00);
    wgr(0x09, 0x03);                                      // offset 3 x 4K
    host(SP_LEGACY, 0x0010, true, 0xf, 0xcafef00du);
    ck("A0000 window + GR9 (4K granularity): byte at 3010h", mem_rd32(0x3010), 0xcafef00du);
    wgr(0x0b, 0x20);                                      // 16K granularity
    host(SP_LEGACY, 0x0020, true, 0xf, 0x0badf00du);
    ck("GRB[5]: GR9 in 16K units: byte at C020h", mem_rd32(0xc020), 0x0badf00du);
    wgr(0x0b, 0x01);                                      // offset register 1 for the upper 32K
    wgr(0x0a, 0x05);
    host(SP_LEGACY, 0x8040, true, 0xf, 0x600df00du);
    ck("GRB[0]: SA15 selects GRA: 5000h + 40h", mem_rd32(0x5040), 0x600df00du);
    wgr(0x0b, 0x00); wgr(0x09, 0); wgr(0x0a, 0);
    // MMIO at B8000 (SR17[2], SR17[6] = 0), aliased every 256 bytes
    wsr(0x17, 0x04);
    host(SP_LEGACY, 0x18300 + 0x0c, true, 0xf, 0x02000100u);   // dest pitch 100h, source pitch 200h
    ck("MMIO at B8000: GR24/25 dest pitch", (rgr(0x25) << 8) | rgr(0x24), 0x0100);
    ck("MMIO at B8000: GR26/27 source pitch", (rgr(0x27) << 8) | rgr(0x26), 0x0200);
    host(SP_LEGACY, 0x18040, false, 0xf, 0);
    ck("MMIO +40: GR31 reads idle", host(SP_LEGACY, 0x18040, false, 0xf, 0) & 0xff, 0x00);
    wsr(0x17, 0x00);
    // BAR1 + 100h is the same block (TRM 7.6, 9.2.3)
    host(SP_BAR1, 0x110, true, 0xf, 0x00123456u);
    ck("BAR1 +110: destination start 123456h", (rgr(0x2a) << 16) | (rgr(0x29) << 8) | rgr(0x28), 0x123456u);
    host(SP_BAR1, 0x118, true, 0x5, 0x00c000a0u);
    ck("BAR1 +118: GR30 mode, +11A skipped (reserved), ", rgr(0x30), 0xa0);
    // out-of-range reads of write-only MMIO are indeterminate: this core returns 0
    ck("BAR1 +108 reads 0 (write-only block)", host(SP_BAR1, 0x108, false, 0xf, 0), 0);
}

// a reference colour-expand into bytes
static void ref_expand(uint8_t *dst, const uint8_t *bits, int pixels, int bpp, uint32_t fg, uint32_t bg) {
    for (int p = 0; p < pixels; p++) {
        int bit = (bits[p >> 3] >> (7 - (p & 7))) & 1;
        uint32_t c = bit ? fg : bg;
        for (int b = 0; b < bpp; b++) dst[p * bpp + b] = (uint8_t)(c >> (8 * b));
    }
}

static void test_blitter_basic() {
    printf("-- BitBLT: copies and fills\n");
    memset(vram, 0, sizeof vram);
    wsr(0x02, 0x0f);
    wgr(0x0b, 0x00);
    // a 64 x 64 screen-to-screen copy, the TRM's basic example scaled to
    // 8 bpp (Table 9-9): source at line 10 pixel 75 of a 1024-wide screen,
    // destination compact at 200000h
    for (int y = 0; y < 80; y++)
        for (int x = 0; x < 160; x++) vram[y * 1024 + x] = (uint8_t)(x * 3 + y * 7);
    Blt b;
    b.width = 63; b.height = 63; b.dpitch = 64; b.spitch = 1024;
    b.dst = 0x200000; b.src = 10 * 1024 + 75; b.mode = 0x00; b.rop = 0x0d;
    blt_run(b);
    bool ok = true;
    for (int y = 0; y < 64 && ok; y++)
        for (int x = 0; x < 64; x++)
            if (vram[0x200000 + y * 64 + x] != (uint8_t)((x + 75) * 3 + (y + 10) * 7)) { ok = false; break; }
    ckf("screen-to-screen copy 64x64, SRCCOPY (Table 9-9)", ok);
    ckf("...nothing beyond the destination", vram[0x200000 + 64 * 64] == 0 && vram[0x1fffff] == 0);
    ck("GR31 reads idle afterwards", rgr(0x31) & 0x03, 0);

    // unaligned source and destination, width not a multiple of eight
    for (int i = 0; i < 64; i++) vram[0x3000 + i] = (uint8_t)(0x80 + i);
    memset(&vram[0x4000], 0xcc, 64);
    b = Blt();
    b.width = 12; b.height = 1; b.dpitch = 20; b.spitch = 16; b.dst = 0x4003; b.src = 0x3005;
    blt_run(b);
    ok = true;
    for (int y = 0; y < 2; y++)
        for (int x = 0; x < 13; x++)
            if (vram[0x4003 + y * 20 + x] != (uint8_t)(0x80 + 5 + y * 16 + x)) ok = false;
    ckf("unaligned 13-byte copy, two lines, pitches 20 and 16", ok);
    ckf("...bytes around it untouched", vram[0x4002] == 0xcc && vram[0x4010] == 0xcc && vram[0x4003 + 20 + 13] == 0xcc);

    // overlapping move one byte to the right: reverse direction keeps it
    // intact, forward direction (the documented hazard, 9.4.10) smears it
    for (int i = 0; i < 16; i++) vram[0x5000 + i] = (uint8_t)i;
    b = Blt();
    b.width = 7; b.height = 0; b.dpitch = 8; b.spitch = 8;
    b.dst = 0x5001 + 7; b.src = 0x5000 + 7; b.mode = 0x01;        // start addresses are the highest bytes
    blt_run(b);
    const uint8_t rev_want[9] = {0, 0, 1, 2, 3, 4, 5, 6, 7};
    ckf("reverse direction: overlapping move intact (9.4.10)", vram_is(0x5000, rev_want, 9));

    // SR2 as the BitBLT's byte write protect when GRB[2] is set (9.4.11.3)
    for (int i = 0; i < 32; i++) vram[0x6800 + i] = (uint8_t)(0x40 + i);
    memset(&vram[0x6900], 0xaa, 32);
    wgr(0x0b, 0x04); wsr(0x02, 0x0f);
    b = Blt();
    b.width = 31; b.height = 0; b.dst = 0x6900; b.src = 0x6800;
    blt_run(b);
    {
        bool ok = true;
        for (int i = 0; i < 32; i++) if (vram[0x6900 + i] != ((i & 4) ? 0xaa : (uint8_t)(0x40 + i))) ok = false;
        ckf("GRB[2]: SR2 = 0Fh protects lanes 4-7 of each qword from the BitBLT", ok);
    }
    wsr(0x02, 0xff); wgr(0x0b, 0x00);
    // a line wider than 256 bytes (the width is 13 bits)
    for (int i = 0; i < 700; i++) vram[0x20000 + i] = (uint8_t)(i * 7);
    b = Blt();
    b.width = 699; b.height = 0; b.dst = 0x21000; b.src = 0x20000;
    blt_run(b);
    ckf("a 700-byte line copies whole", memcmp(&vram[0x21000], &vram[0x20000], 700) == 0 && vram[0x21000 + 700] == 0);

    // the ROPs, Table 9-11: S = 0xF0, D = 0xCC
    static const struct { uint8_t code; uint8_t want; const char *name; } rops[] = {
        {0x00, 0x00, "00 zero"}, {0x90, 0x03, "90 NOT S AND NOT D"}, {0x50, 0x0c, "50 NOT S AND D"},
        {0xd0, 0x0f, "D0 NOT S"}, {0x09, 0x30, "09 S AND NOT D"}, {0x0b, 0x33, "0B NOT D"},
        {0x59, 0x3c, "59 S XOR D"}, {0xda, 0x3f, "DA NOT S OR NOT D"}, {0x05, 0xc0, "05 S AND D"},
        {0x95, 0xc3, "95 S XNOR D"}, {0x06, 0xcc, "06 D"}, {0xd6, 0xcf, "D6 NOT S OR D"},
        {0x0d, 0xf0, "0D S"}, {0xad, 0xf3, "AD S OR NOT D"}, {0x6d, 0xfc, "6D S OR D"}, {0x0e, 0xff, "0E one"},
    };
    for (auto &r : rops) {
        memset(&vram[0x6000], 0xf0, 8);
        memset(&vram[0x6100], 0xcc, 8);
        b = Blt();
        b.width = 7; b.height = 0; b.dst = 0x6100; b.src = 0x6000; b.rop = r.code;
        blt_run(b);
        char name[64];
        snprintf(name, sizeof name, "ROP %s: F0 op CC", r.name);
        ck(name, vram[0x6103], r.want);
    }

    // solid colour fill, 8/16/24/32 bpp (9.4.11.1, GR33[2], GR30[7:6])
    wgr(0x0e, 0x20);
    static const struct { int bpp; uint8_t mode; } fills[] = {{1, 0xc0}, {2, 0xd0}, {3, 0xe0}, {4, 0xf0}};
    for (auto &f : fills) {
        memset(&vram[0x7000], 0x11, 0x400);
        b = Blt();
        b.fg = 0xa1b2c3d4u; b.width = (uint16_t)(10 * f.bpp - 1); b.height = 2; b.dpitch = 64;
        b.dst = 0x7000 + 3 * f.bpp; b.mode = f.mode; b.ext = 0x04;
        blt_run(b);
        ok = true;
        for (int y = 0; y < 3; y++) {
            for (int x = 0; x < 10 * f.bpp; x++)
                if (vram[0x7000 + y * 64 + 3 * f.bpp + x] != (uint8_t)(0xa1b2c3d4u >> (8 * (x % f.bpp)))) ok = false;
            if (vram[0x7000 + y * 64 + 3 * f.bpp - 1] != 0x11 || vram[0x7000 + y * 64 + 13 * f.bpp] != 0x11) ok = false;
        }
        char name[64];
        snprintf(name, sizeof name, "solid fill 10 pixels x 3 lines at %d bpp", f.bpp * 8);
        ckf(name, ok);
    }
    wgr(0x0e, 0x00);
}

static void test_blitter_expand() {
    printf("-- BitBLT: colour expansion, patterns, transparency\n");
    memset(vram, 0, sizeof vram);
    wgr(0x0e, 0x20);
    Blt b;
    // colour expansion from display memory: a 24-pixel wide, 3 line glyph
    const uint8_t glyph[9] = {0x81, 0x7e, 0x18,  0xff, 0x00, 0xa5,  0x3c, 0xc3, 0x01};
    memcpy(&vram[0x8000], glyph, 9);
    static const int bpps[4] = {1, 2, 3, 4};
    for (int bi = 0; bi < 4; bi++) {
        int bpp = bpps[bi];
        memset(&vram[0x9000], 0x55, 0x400);
        b = Blt();
        b.fg = 0x11223344u; b.bg = 0xaabbccddu;
        b.width = (uint16_t)(24 * bpp - 1); b.height = 2; b.dpitch = 128;
        b.dst = 0x9000; b.src = 0x8000; b.mode = (uint8_t)(0x80 | ((bpp == 3 ? 2 : bpp == 4 ? 3 : bpp - 1) << 4));
        if (bpp == 3) b.mode |= 0x08;             // 24-bpp expansion must be transparent (Table 9-13)
        blt_run(b);
        bool ok = true;
        for (int y = 0; y < 3; y++) {
            uint8_t want[24 * 4];
            ref_expand(want, &glyph[y * 3], 24, bpp, 0x11223344u, 0xaabbccddu);
            for (int x = 0; x < 24 * bpp; x++) {
                int p = x / bpp;
                int bit = (glyph[y * 3 + (p >> 3)] >> (7 - (p & 7))) & 1;
                uint8_t w = (bpp == 3 && !bit) ? 0x55 : want[x];
                if (vram[0x9000 + y * 128 + x] != w) ok = false;
            }
        }
        char name[80];
        snprintf(name, sizeof name, "colour expand from display memory, 24 px x 3 lines, %d bpp (9.4.7)", bpp * 8);
        ckf(name, ok);
    }
    // ...the source is a linear bitstream: lines are byte packed and the
    // source pitch is ignored (GR30[7] text, "the source pitch is ignored")
    memset(&vram[0x9000], 0, 0x400);
    b = Blt();
    b.fg = 0x01; b.bg = 0x00; b.width = 11; b.height = 1; b.dpitch = 64; b.spitch = 0x1000;
    b.dst = 0x9000; b.src = 0x8000; b.mode = 0x80;
    memset(&vram[0x8000], 0, 16);
    vram[0x8000] = 0xff; vram[0x8001] = 0x0f; vram[0x8002] = 0xf0; vram[0x8003] = 0xff;
    blt_run(b);
    {
        bool ok = true;
        for (int x = 0; x < 12; x++) if (vram[0x9000 + x] != (x < 8 ? 1 : 0)) ok = false;       // ff, then 0f: 0000
        for (int x = 0; x < 12; x++) if (vram[0x9040 + x] != ((x < 4 || x >= 8) ? 1 : 0)) ok = false;  // f0 ff
        ckf("expand source is a linear bitstream, byte packed per line, pitch ignored", ok);
    }
    // transparency with expansion: background pixels not written (9.4.9)
    memset(&vram[0x9000], 0x55, 64);
    vram[0x8000] = 0xa5;
    b = Blt();
    b.fg = 0x7777; b.bg = 0x0000; b.width = 15; b.height = 0; b.dpitch = 64;
    b.dst = 0x9000; b.src = 0x8000; b.mode = 0x98;      // expand, 16 bpp, transparent
    blt_run(b);
    {
        bool ok = true;
        for (int p = 0; p < 8; p++) {
            int bit = (0xa5 >> (7 - p)) & 1;
            uint8_t w = bit ? 0x77 : 0x55;
            if (vram[0x9000 + 2 * p] != w || vram[0x9001 + 2 * p] != w) ok = false;
        }
        ckf("transparent expansion at 16 bpp leaves background pixels alone", ok);
    }
    // left-side clipping GR2F[2:0]: the first n pixels not written (TRM 5.8)
    memset(&vram[0x9000], 0x55, 64);
    vram[0x8000] = 0xff;
    b = Blt();
    b.fg = 0x33; b.bg = 0x22; b.width = 7; b.height = 0; b.dpitch = 64;
    b.dst = 0x9000; b.src = 0x8000; b.mode = 0x80; b.clip = 0x03;
    blt_run(b);
    {
        const uint8_t want[8] = {0x55, 0x55, 0x55, 0x33, 0x33, 0x33, 0x33, 0x33};
        ckf("GR2F[2:0] = 3: the first three pixels of each line are clipped", vram_is(0x9000, want, 8));
    }
    // GR33[3]: clipping suppresses background pixels only
    memset(&vram[0x9000], 0x55, 64);
    vram[0x8000] = 0x55;
    b.ext = 0x08;
    blt_run(b);
    {
        const uint8_t want[8] = {0x55, 0x33, 0x55, 0x33, 0x22, 0x33, 0x22, 0x33};
        ckf("GR33[3]: clipping writes foreground pixels inside the clip", vram_is(0x9000, want, 8));
    }
    // 8 x 8 pattern fill with colour expansion (9.4.8): the pattern's
    // vertical offset is GR2C[2:0]
    memset(&vram[0x9000], 0, 0x800);
    const uint8_t pat[8] = {0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01};
    memcpy(&vram[0xa000], pat, 8);
    b = Blt();
    b.fg = 0x0f; b.bg = 0x01; b.width = 19; b.height = 9; b.dpitch = 32;
    b.dst = 0x9000; b.src = 0xa000 + 3; b.mode = 0xc0;
    blt_run(b);
    {
        bool ok = true;
        for (int y = 0; y < 10; y++)
            for (int x = 0; x < 20; x++) {
                int row = (3 + y) & 7;
                int bit = (pat[row] >> (7 - (x & 7))) & 1;
                if (vram[0x9000 + y * 32 + x] != (bit ? 0x0f : 0x01)) ok = false;
            }
        ckf("pattern fill with colour expansion, 20 x 10, row offset 3 (9.4.8)", ok);
    }
    // colour pattern at 8 bpp: 64 bytes, 64-byte aligned; and at 16 bpp
    for (int i = 0; i < 64; i++) vram[0xb000 + i] = (uint8_t)(0xc0 + i);
    memset(&vram[0x9000], 0, 0x800);
    b = Blt();
    b.width = 15; b.height = 3; b.dpitch = 32; b.dst = 0x9000; b.src = 0xb000 + 2; b.mode = 0x40;
    blt_run(b);
    {
        bool ok = true;
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 16; x++)
                if (vram[0x9000 + y * 32 + x] != (uint8_t)(0xc0 + ((2 + y) & 7) * 8 + (x & 7))) ok = false;
        ckf("8-bpp colour pattern copy, 16 x 4, row offset 2 (Table 9-14)", ok);
    }
    for (int i = 0; i < 128; i++) vram[0xc000 + i] = (uint8_t)(i ^ 0x5a);
    memset(&vram[0x9000], 0, 0x800);
    b = Blt();
    b.width = 23; b.height = 1; b.dpitch = 32; b.dst = 0x9000; b.src = 0xc000; b.mode = 0x50;
    blt_run(b);
    {
        bool ok = true;
        for (int y = 0; y < 2; y++)
            for (int x = 0; x < 24; x++)
                if (vram[0x9000 + y * 32 + x] != (uint8_t)(((y & 7) * 16 + (x & 15)) ^ 0x5a)) ok = false;
        ckf("16-bpp colour pattern copy, 12 pixels x 2 lines", ok);
    }
    // source transparency without expansion, 8 and 16 bpp (9.4.9)
    for (int i = 0; i < 8; i++) vram[0xd000 + i] = (uint8_t)(i & 1 ? 0x42 : i);
    memset(&vram[0x9000], 0x99, 16);
    b = Blt();
    b.width = 7; b.height = 0; b.dst = 0x9000; b.src = 0xd000; b.mode = 0x08; b.transp = 0x4242;
    blt_run(b);
    {
        const uint8_t want[8] = {0x00, 0x99, 0x02, 0x99, 0x04, 0x99, 0x06, 0x99};
        ckf("8-bpp source transparency: pixels equal to GR34 not written", vram_is(0x9000, want, 8));
    }
    const uint8_t src16[8] = {0x34, 0x12, 0x34, 0x56, 0x34, 0x12, 0xab, 0xcd};   // 5634h shares the low byte
    memcpy(&vram[0xd000], src16, 8);
    memset(&vram[0x9000], 0x99, 16);
    b.mode = 0x18; b.transp = 0x1234;
    blt_run(b);
    {
        const uint8_t want[8] = {0x99, 0x99, 0x34, 0x56, 0x99, 0x99, 0xab, 0xcd};
        ckf("16-bpp source transparency: GR35:GR34 compared to the whole pixel", vram_is(0x9000, want, 8));
    }
    wgr(0x0e, 0x00);
}

static void sys_write(uint32_t v) { host(SP_BAR0, 0x1000000, true, 0xf, v); }

static void test_blitter_system() {
    printf("-- BitBLT: system-to-screen\n");
    memset(vram, 0, sizeof vram);
    wgr(0x0e, 0x20);
    // the text expansion example, Table 9-15: 150 x 25 at 8 bpp, pitch 400h,
    // monochrome image from the host, byte packed (GR33[0] = 0)
    uint8_t image[25][19];
    for (int y = 0; y < 25; y++)
        for (int i = 0; i < 19; i++) image[y][i] = (uint8_t)(y * 19 + i + 1);
    Blt b;
    b.fg = 0x00000000u; b.bg = 0xffffffffu; b.width = 0x95; b.height = 0x18; b.dpitch = 0x400;
    b.dst = 0x10000; b.mode = 0x84; b.rop = 0x0d; b.ext = 0x00;
    wgr(0x31, 0x40);                                        // the second aperture, Rev B
    blt_program(b);
    wgr(0x31, 0x42);
    // 25 lines x 19 bytes = 475 bytes = 119 dwords (last one partial)
    {
        uint8_t stream[480] = {0};
        memcpy(stream, image, sizeof image);
        for (int i = 0; i < 476; i += 4)
            sys_write((uint32_t)stream[i] | (uint32_t)stream[i + 1] << 8 | (uint32_t)stream[i + 2] << 16 | (uint32_t)stream[i + 3] << 24);
    }
    wait_blt();
    {
        bool ok = true;
        for (int y = 0; y < 25 && ok; y++)
            for (int x = 0; x < 150; x++) {
                int bit = (image[y][x >> 3] >> (7 - (x & 7))) & 1;
                if (vram[0x10000 + y * 0x400 + x] != (bit ? 0x00 : 0xff)) { ok = false; break; }
            }
        ckf("text expansion, 150 x 25 from the host, byte granularity (Table 9-15)", ok);
        ckf("...nothing written past pixel 149", vram[0x10000 + 150] == 0 && vram[0x10000 + 0x400 * 24 + 150] == 0);
    }
    // dword granularity (GR33[0] = 1): each line starts on a fresh dword
    memset(&vram[0x10000], 0x33, 0x2000);
    b = Blt();
    b.fg = 0x01; b.bg = 0x02; b.width = 9; b.height = 1; b.dpitch = 64; b.dst = 0x10000; b.mode = 0x84; b.ext = 0x01;
    blt_program(b);
    wgr(0x31, 0x42);
    sys_write(0x000000ffu | 0x0000c000u);   // line 0: ff, then 11 bits of byte 1 ... only 10 pixels used
    sys_write(0x00000f0fu);                 // line 1: 0f, 0f
    wait_blt();
    {
        const uint8_t l0[10] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
        const uint8_t l1[10] = {2, 2, 2, 2, 1, 1, 1, 1, 2, 2};
        ckf("dword granularity: line 1 starts with the second dword (GR33[0])", vram_is(0x10000, l0, 10) && vram_is(0x10040, l1, 10));
    }
    // inverted sense with transparency (GR33[1])
    memset(&vram[0x10000], 0x33, 64);
    b = Blt();
    b.fg = 0x07; b.bg = 0x00; b.width = 7; b.height = 0; b.dpitch = 64; b.dst = 0x10000; b.mode = 0x8c; b.ext = 0x02;
    blt_program(b);
    wgr(0x31, 0x42);
    sys_write(0x000000f0u);
    wait_blt();
    {
        const uint8_t want[8] = {0x33, 0x33, 0x33, 0x33, 0x07, 0x07, 0x07, 0x07};
        ckf("GR33[1]: a 1 in the host data is not written, a 0 is foreground", vram_is(0x10000, want, 8));
    }
    // colour data from the host (no expansion), up to three bytes discarded
    // at each line's end (9.4.5)
    memset(&vram[0x10000], 0, 64);
    b = Blt();
    b.width = 5; b.height = 1; b.dpitch = 16; b.dst = 0x10000; b.mode = 0x04;
    blt_program(b);
    wgr(0x31, 0x42);
    sys_write(0x04030201u); sys_write(0x08070605u);         // 6 bytes, two discarded
    sys_write(0x14131211u); sys_write(0x18171615u);
    wait_blt();
    {
        const uint8_t l0[8] = {1, 2, 3, 4, 5, 6, 0, 0};
        const uint8_t l1[8] = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0, 0};
        ckf("host colour source: 6 bytes a line, the rest of the dword discarded", vram_is(0x10000, l0, 8) && vram_is(0x10010, l1, 8));
    }
    // without GR31[6] the data comes through the frame buffer window itself,
    // and a write with no BitBLT wanting data is an ordinary write
    wgr(0x31, 0x00);
    memset(&vram[0x10000], 0, 64);
    b = Blt();
    b.fg = 0x0a; b.bg = 0x0b; b.width = 7; b.height = 0; b.dpitch = 8; b.dst = 0x10000; b.mode = 0x84;
    blt_program(b);
    wgr(0x31, 0x02);
    host(SP_BAR0, 0x20000, true, 0xf, 0x000000aau);          // a write anywhere feeds the engine
    wait_blt();
    {
        const uint8_t want[8] = {0x0a, 0x0b, 0x0a, 0x0b, 0x0a, 0x0b, 0x0a, 0x0b};
        ckf("GR31[6] = 0: a frame buffer write feeds the system-to-screen BitBLT", vram_is(0x10000, want, 8));
        ckf("...and does not land in memory", vram[0x20000] == 0);
    }
    host(SP_BAR0, 0x20000, true, 0xf, 0x55aa55aau);
    ck("with no BitBLT waiting, the same write is an ordinary one", mem_rd32(0x20000), 0x55aa55aau);
    // GR31[5] pause: writes go to memory while a system BitBLT waits
    memset(&vram[0x10000], 0, 64);
    blt_program(b);
    wgr(0x31, 0x02);
    wgr(0x31, 0x20);
    host(SP_BAR0, 0x20000, true, 0xf, 0x11111111u);
    ck("GR31[5]: a write during a paused BitBLT is a memory write", mem_rd32(0x20000), 0x11111111u);
    wgr(0x31, 0x00);
    host(SP_BAR0, 0x20000, true, 0xf, 0x000000ffu);
    wait_blt();
    ckf("...and after unpausing the engine takes data again", vram[0x10007] == 0x0a);
    wgr(0x0e, 0x00);
}

static void test_blitter_control() {
    printf("-- BitBLT: autostart, buffered registers, reset\n");
    memset(vram, 0, sizeof vram);
    wgr(0x0e, 0x20);
    // autostart: GR31[7], the set is complete when GR2A is written (9.4.3.2)
    wgr(0x31, 0x80);
    Blt b;
    b.fg = 0x11; b.width = 63; b.height = 63; b.dpitch = 64; b.dst = 0x30000; b.mode = 0xc0; b.ext = 0x04;
    blt_program(b);                                           // GR2A is written last in the pair: starts
    ticks(20);
    ckf("autostart: the BitBLT started on the GR2A write", (rgr(0x31) & 0x01) == 1);
    // the second set loads while the first runs: GR31[4] says it is taken
    b.fg = 0x22; b.dst = 0x31000;
    wgr(0x01, 0x22); wgr(0x28, 0x00); wgr(0x29, 0x10); wgr(0x2a, 0x03);
    ck("GR31[4]: buffered registers loaded and waiting", rgr(0x31) & 0x10, 0x10);
    wait_blt();
    ticks(20);
    wait_blt();
    ckf("both fills done, each with its own colour", vram[0x30000 + 63 * 64 + 63] == 0x11 && vram[0x31000] == 0x22 && vram[0x31000 + 63 * 64 + 63] == 0x22);
    ck("GR31[4] clear when the set has been taken", rgr(0x31) & 0x10, 0);
    // a write to the registers while the buffer is full is held (PCI retry, 9.4.3.3)
    b.fg = 0x33; b.dst = 0x32000; b.height = 255; b.width = 255; b.dpitch = 256;
    blt_program(b);                                           // starts
    b.fg = 0x44; b.dst = 0x40000;
    wgr(0x01, 0x44); wgr(0x28, 0x00); wgr(0x29, 0x00); wgr(0x2a, 0x04);   // buffered, waiting
    uint64_t t0 = cycles;
    wgr(0x20, 0x07);                                           // held until the engine takes the set
    ckf("a BitBLT register write waits while GR31[4] is set", cycles - t0 > 1000);
    wait_blt();
    ticks(20);
    wait_blt();
    ckf("the waiting set ran whole, the held write is in the buffer", vram[0x40000 + 255] == 0x44 && rgr(0x20) == 0x07);
    wgr(0x31, 0x00);
    // reset mid-way (GR31[2])
    b = Blt();
    b.fg = 0x55; b.width = 1023; b.height = 1023; b.dpitch = 1024; b.dst = 0x100000; b.mode = 0xc0; b.ext = 0x04;
    blt_program(b);
    wgr(0x31, 0x02);
    ticks(500);
    ck("a big fill is busy", rgr(0x31) & 1, 1);
    wgr(0x31, 0x04);
    ck("GR31[2]: reset, idle at once", rgr(0x31) & 0x07, 0);
    ckf("...and the fill stopped part way", vram[0x100000] == 0x55 && vram[0x100000 + 1023 * 1024 + 1023] == 0);
    wgr(0x0e, 0x00);
}

static void test_display_modes() {
    printf("-- display: packed-pixel modes\n");
    memset(vram, 0, sizeof vram);
    wsr(0x02, 0x0f);
    for (int i = 0; i < 256; i++) set_pal((uint8_t)i, (uint8_t)(i >> 2), (uint8_t)((255 - i) >> 2), (uint8_t)((i * 3) >> 2));

    // 8 bpp: a 64 x 16 gradient, pitch 128
    const int W = 64, H = 16;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 128 + x] = (uint8_t)(x * 4 + y);
    set_mode(W, H, 128, 8, 0x00);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)(x * 4 + y);
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("8-bpp palette gradient, 64 x 16, pitch 128: pixels wrong", (uint64_t)bad, 0);
        ck("...the line has 64 pixels", (uint64_t)cap_w, W);
        ck("...and no FIFO underruns in the frame", underruns_frame, 0);
        write_ppm("obj/gd5446-8bpp.ppm", frame, W, H);
    }
    // the frame period: (CR0 + 5) characters of 8 pixels by (CR6 + 2) lines
    {
        uint64_t t0;
        while (!m->frame) tick();
        t0 = cycles;
        tick();
        while (!m->frame) tick();
        ck("frame period = (CR0+5) x 8 x (CR6+2) pixel clocks", cycles - t0, (uint64_t)(W / 8 + 8) * 8 * (H + 8));
    }
    // pixel mask
    out8(0x3c6, 0x0f);
    grab_frame();
    {
        uint8_t i = 0x0f & (uint8_t)(10 * 4 + 3);
        uint32_t want = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
        ck("pixel mask 0Fh masks the LUT index (TRM 4.9)", frame[3 * W + 10] & 0xffffff, want);
    }
    out8(0x3c6, 0xff);
    // start address and the 4-byte skip: start at byte 4 of line 2
    set_mode(W, H, 128, 8, 0x00, 2 * 128 + 4);
    grab_frame();
    {
        bool ok = true;
        for (int y = 0; y < H - 2 && ok; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)((x + 4) * 4 + (y + 2));
                uint32_t want = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
                if (x + 4 >= W) want = 0;         // beyond the gradient: memory is 0 -> palette 0
                if (x + 4 >= W) { uint8_t z = 0; want = (c6((uint8_t)(z >> 2)) << 16) | (c6((uint8_t)((255 - z) >> 2)) << 8) | c6(0); }
                if ((frame[y * W + x] & 0xffffff) != want) { ok = false; break; }
            }
        ckf("Screen Start A = line 2 + 4 bytes: a dword start inside a qword (Table 4-3)", ok);
    }
    // the Offset's ninth bit (CR1B[4]): pitch 2048
    memset(vram, 0, 0x10000);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 2048 + x] = (uint8_t)(x + 3 * y);
    set_mode(W, H, 2048, 8, 0x00);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)(x + 3 * y);
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("pitch 2048 (CR13 = 0, CR1B[4] = 1): pixels wrong", (uint64_t)bad, 0);
    }
    // Screen Start A bit 19 (CR1D[7]): the display from the third megabyte
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[0x200000 + y * 128 + x] = (uint8_t)(x * 2 + y);
    set_mode(W, H, 128, 8, 0x00, 0x200000);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)(x * 2 + y);
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("Screen Start A = 200000h (CR1D[7]): pixels wrong", (uint64_t)bad, 0);
    }
    // the split screen: a line compare match restarts at address 0 (CR18)
    memset(vram, 0, 0x10000);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 128 + x] = (uint8_t)(x * 4 + y);
    set_mode(W, H, 128, 8, 0x00, 4 * 128);
    wcr(0x09, 0x00); wcr(0x18, 7);              // line compare = 7 (CR18, CR7[4], CR9[6]): line 8 is Screen B
    wcr(0x07, (uint8_t)(rcr(0x07) & ~0x10));
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                int ml = y < 8 ? y + 4 : y - 8;
                uint8_t i = (uint8_t)(x * 4 + ml);
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("line compare 7: lines 8 on are Screen B from address 0: pixels wrong", (uint64_t)bad, 0);
    }
    wcr(0x18, 0xff); wcr(0x09, 1 << 6); wcr(0x07, (uint8_t)(rcr(0x07) | 0x10));
    // 16 bpp 5:6:5 (HDR C1h, SR7 path 011)
    memset(vram, 0, 0x10000);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint16_t p = (uint16_t)(((x >> 1) << 11) | ((y << 2) << 5) | (31 - (x >> 1)));
            vram[y * 256 + 2 * x] = (uint8_t)p;
            vram[y * 256 + 2 * x + 1] = (uint8_t)(p >> 8);
        }
    set_mode(W, H, 256, 16, 0xc1);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint32_t r = x >> 1, g = y << 2, bl = 31 - (x >> 1);
                want[y * W + x] = (c5(r) << 16) | (c6x(g) << 8) | c5(bl);
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("16-bpp 5:6:5 gradient (HDR C1h, 9.3.2.7): pixels wrong", (uint64_t)bad, 0);
        write_ppm("obj/gd5446-16bpp.ppm", frame, W, H);
    }
    // 15 bpp 5:5:5 (HDR C0h) and the 256-colour mix (HDR D0h): bit 15 selects the palette
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint16_t p = (uint16_t)(((x >> 1) << 10) | ((y << 1) << 5) | (31 - (x >> 1)) | ((x & 1) ? 0x8000 : 0));
            vram[y * 256 + 2 * x] = (uint8_t)p;
            vram[y * 256 + 2 * x + 1] = (uint8_t)(p >> 8);
        }
    set_mode(W, H, 256, 16, 0xc0);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint32_t r = x >> 1, g = y << 1, bl = 31 - (x >> 1);
                want[y * W + x] = (c5(r) << 16) | (c5(g) << 8) | c5(bl);
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("15-bpp 5:5:5 (HDR C0h): bit 15 ignored, pixels wrong", (uint64_t)bad, 0);
    }
    set_mode(W, H, 256, 16, 0xd0);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                if (x & 1) {
                    // bits 7:0 of the pixel are the palette entry (p.9-15)
                    uint8_t i = (uint8_t)((((y << 1) << 5) | (31 - (x >> 1))) & 0xff);
                    want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
                } else {
                    uint32_t r = x >> 1, g = y << 1, bl = 31 - (x >> 1);
                    want[y * W + x] = (c5(r) << 16) | (c5(g) << 8) | c5(bl);
                }
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("5:5:5 with 256-colour mix (HDR D0h, 9.3.2.6): pixels wrong", (uint64_t)bad, 0);
    }
    // 24 bpp B,G,R (HDR C5h, path 010), pitch 256 (W*3 = 192 fits)
    memset(vram, 0, 0x10000);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            vram[y * 256 + 3 * x] = (uint8_t)(x * 4);          // blue
            vram[y * 256 + 3 * x + 1] = (uint8_t)(y * 16);     // green
            vram[y * 256 + 3 * x + 2] = (uint8_t)(255 - x * 4); // red
        }
    set_mode(W, H, 256, 24, 0xc5);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                want[y * W + x] = ((uint32_t)(255 - x * 4) << 16) | ((uint32_t)(y * 16) << 8) | (uint32_t)(x * 4);
        int first; int bad = frame_mismatches(want, &first);
        ck("24-bpp B,G,R gradient (9.3.2.10): pixels wrong", (uint64_t)bad, 0);
        write_ppm("obj/gd5446-24bpp.ppm", frame, W, H);
    }
    // 32 bpp B,G,R,A (path 100)
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            vram[y * 256 + 4 * x] = (uint8_t)(x * 4);
            vram[y * 256 + 4 * x + 1] = (uint8_t)(y * 16);
            vram[y * 256 + 4 * x + 2] = (uint8_t)(255 - x * 4);
            vram[y * 256 + 4 * x + 3] = 0xa5;                   // alpha, ignored
        }
    set_mode(W, H, 256, 32, 0xc5);
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                want[y * W + x] = ((uint32_t)(255 - x * 4) << 16) | ((uint32_t)(y * 16) << 8) | (uint32_t)(x * 4);
        int first; int bad = frame_mismatches(want, &first);
        ck("32-bpp B,G,R,A gradient (9.3.2.11): pixels wrong", (uint64_t)bad, 0);
        ck("...no underruns at 32 bpp", underruns_frame, 0);
    }
    // 8-bpp grayscale (C8h) and 3:3:2 (C9h)
    memset(vram, 0, 0x10000);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 128 + x] = (uint8_t)(x * 4 + y);
    set_mode(W, H, 128, 8, 0xc8);
    grab_frame();
    {
        uint8_t v = (uint8_t)(20 * 4 + 5);
        ck("8-bpp grayscale (HDR C8h): the byte on all three DACs", frame[5 * W + 20] & 0xffffff, ((uint32_t)v << 16) | ((uint32_t)v << 8) | v);
    }
    set_mode(W, H, 128, 8, 0xc9);
    grab_frame();
    {
        uint8_t v = (uint8_t)(20 * 4 + 5);
        uint32_t r = (v >> 5) & 7, g = (v >> 2) & 7, bl = v & 3;
        uint32_t want = (((r << 5) | (r << 2) | (r >> 1)) << 16) | (((g << 5) | (g << 2) | (g >> 1)) << 8) | ((bl << 6) | (bl << 4) | (bl << 2) | bl);
        ck("8-bpp 3:3:2 direct colour (HDR C9h, 9.3.2.3)", frame[5 * W + 20] & 0xffffff, want);
    }
    // clock-doubled 8 bpp: path 011 with the DAC in palette mode (HDR CAh):
    // sixteen pixels a character, CR1 programmed for half the characters
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 128 + x] = (uint8_t)(x * 4 + y);
    set_mode(W / 2, H, 128, 16, 0xca);
    frame_w = W;
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)(x * 4 + y);
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("clock-doubled 8 bpp (HDR CAh, SR7 path 011): 16 pixels a character", (uint64_t)bad, 0);
        ck("...64 pixels from 4 characters", (uint64_t)cap_w, W);
    }
    // CR9[4:0] = 1: every line twice
    set_mode(W, H, 128, 8, 0x00);
    wcr(0x09, (uint8_t)((1 << 6) | 1));
    grab_frame();
    {
        std::vector<uint32_t> want(W * H);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                uint8_t i = (uint8_t)(x * 4 + (y >> 1));
                want[y * W + x] = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)((255 - i) >> 2)) << 8) | c6((uint8_t)((i * 3) >> 2));
            }
        int first; int bad = frame_mismatches(want, &first);
        ck("CR9[4:0] = 1: each memory line is displayed twice: pixels wrong", (uint64_t)bad, 0);
    }
    wcr(0x09, 1 << 6);
    // screen off: SR1[5]
    wsr(0x01, 0x21);
    grab_frame();
    ck("SR1[5]: the picture is blank, syncs continue", frame[5 * W + 20] & 0xffffff, 0);
    ckf("...frames still come", frames_seen > 0);
    wsr(0x01, 0x01);
}

static void test_display_cursor_irq() {
    printf("-- display: hardware cursor, border, vertical interrupt\n");
    memset(vram, 0, sizeof vram);
    const int W = 64, H = 48;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 128 + x] = 0x80;
    set_pal(0x80, 0x10, 0x20, 0x30);
    set_mode(W, H, 128, 8, 0x00);
    // the extended LUT entries (SR12[1]): 0 = cursor background, Fh = foreground
    wsr(0x12, 0x02);
    set_pal(0x00, 0x3f, 0x00, 0x00);          // background: red
    set_pal(0x0f, 0x00, 0x00, 0x3f);          // foreground: blue
    set_pal(0x02, 0x00, 0x3f, 0x00);          // overscan: green
    wsr(0x12, 0x00);
    // a 32 x 32 pattern 3 at the top 16K: plane 0 then plane 1, 128 bytes each
    uint32_t cbase = 4 * 1024 * 1024 - 16384 + 3 * 256;
    for (int r = 0; r < 32; r++) {
        // row r: pixels 0-7 transparent, 8-15 invert, 16-23 background, 24-31 foreground
        uint8_t p0[4] = {0x00, 0xff, 0x00, 0xff};
        uint8_t p1[4] = {0x00, 0x00, 0xff, 0xff};
        memcpy(&vram[cbase + r * 4], p0, 4);
        memcpy(&vram[cbase + 128 + r * 4], p1, 4);
    }
    wsr(0x13, 0x03);
    out16(0x3c4, (uint16_t)((20 << 5) | 0x10));
    out16(0x3c4, (uint16_t)((4 << 5) | 0x11));
    wsr(0x12, 0x01);
    grab_frame();
    {
        uint32_t bgpix = (c6(0x10) << 16) | (c6(0x20) << 8) | c6(0x30);
        uint32_t red = c6(0x3f) << 16, blue = c6(0x3f);
        ck("cursor: transparent column shows the picture", frame[10 * W + 24] & 0xffffff, bgpix);
        ck("cursor: plane 0 only inverts", frame[10 * W + 30] & 0xffffff, (~bgpix) & 0xffffff);
        ck("cursor: plane 1 only is the background colour (extended LUT 0)", frame[10 * W + 40] & 0xffffff, red);
        ck("cursor: both planes is the foreground (extended LUT Fh)", frame[10 * W + 48] & 0xffffff, blue);
        ck("cursor: left of X is the picture", frame[10 * W + 19] & 0xffffff, bgpix);
        ck("cursor: X + 31 is the last cursor column", frame[10 * W + 51] & 0xffffff, blue);
        ck("cursor: X + 32 is the picture again", frame[10 * W + 52] & 0xffffff, bgpix);
        ck("cursor: above Y is the picture", frame[3 * W + 48] & 0xffffff, bgpix);
        ck("cursor: below Y + 32 is the picture", frame[(4 + 32) * W + 48] & 0xffffff, bgpix);
        ck("cursor: the last row is drawn", frame[(4 + 31) * W + 48] & 0xffffff, blue);
        write_ppm("obj/gd5446-cursor.ppm", frame, W, H);
    }
    // 64 x 64: pattern 1 of 16, rows of 8 bytes plane 0 then 8 bytes plane 1
    uint32_t cbase64 = 4 * 1024 * 1024 - 16384 + 1 * 1024;
    for (int r = 0; r < 64; r++) {
        // rows 0-15 transparent, then byte i: 0 transparent, 1 invert, 2 background, 3 foreground...
        for (int i = 0; i < 8; i++) {
            vram[cbase64 + r * 16 + i] = (uint8_t)((r >= 16 && (i & 1)) ? 0xff : 0x00);        // plane 0
            vram[cbase64 + r * 16 + 8 + i] = (uint8_t)((r >= 16 && (i & 2)) ? 0xff : 0x00);    // plane 1
        }
    }
    wsr(0x13, 0x04);
    wsr(0x12, 0x05);
    out16(0x3c4, (uint16_t)((0 << 5) | 0x10));
    out16(0x3c4, (uint16_t)((0 << 5) | 0x11));
    grab_frame();
    {
        uint32_t bgpix = (c6(0x10) << 16) | (c6(0x20) << 8) | c6(0x30);
        uint32_t red = c6(0x3f) << 16, blue = c6(0x3f);
        ck("64 x 64 cursor: byte 0 transparent", frame[20 * W + 4] & 0xffffff, bgpix);
        ck("64 x 64 cursor: row 15 is transparent, rows count from the pattern's own", frame[15 * W + 28] & 0xffffff, bgpix);
        ck("64 x 64 cursor: byte 1 inverted", frame[20 * W + 12] & 0xffffff, (~bgpix) & 0xffffff);
        ck("64 x 64 cursor: byte 2 background", frame[20 * W + 20] & 0xffffff, red);
        ck("64 x 64 cursor: byte 3 foreground", frame[20 * W + 28] & 0xffffff, blue);
        ck("64 x 64 cursor: byte 7 foreground at x 60", frame[31 * W + 60] & 0xffffff, blue);
    }
    wsr(0x12, 0x00);
    // the vertical retrace interrupt (TRM 4.38 CR11: bit 5 disables, bit 4
    // = 0 clears and holds clear; Table 9-44 swaps them, the register page
    // and Picasso96's driver -- CR11 = 03h, no interrupt wanted -- do not)
    wcr(0x11, (uint8_t)((rcr(0x11) & ~0x10) | 0x20));   // disabled, and cleared
    wcr(0x11, (uint8_t)(rcr(0x11) | 0x30));              // disabled, not clearing
    grab_frame();
    ck("CR11[5] = 1: disabled, no interrupt pending", in8(0x3c2) >> 7, 0);
    wcr(0x11, (uint8_t)(rcr(0x11) & ~0x30));             // enabled, held clear
    grab_frame();
    ck("CR11[4] = 0 holds the request clear across a vertical sync", in8(0x3c2) >> 7, 0);
    wcr(0x11, (uint8_t)((rcr(0x11) | 0x10) & ~0x20));   // enabled, armed
    grab_frame();
    ck("CR11[5] = 0, CR11[4] = 1: FEAT[7] pending after a vertical sync", in8(0x3c2) >> 7, 1);
    ck("GR17[2] = 0: INTR# not driven", m->intr_pull, 0);
    wgr(0x17, 0x04);
    ck("GR17[2] = 1: INTR# pulled low", m->intr_pull, 1);
    wcr(0x11, (uint8_t)(rcr(0x11) | 0x20));
    ck("CR11[5] = 1 keeps INTR# inactive", m->intr_pull, 0);
    wcr(0x11, (uint8_t)(rcr(0x11) & ~0x20));
    ck("CR11[5] = 0 again: still pending, INTR# low", ((in8(0x3c2) >> 7) << 1) | m->intr_pull, 3);
    wcr(0x11, (uint8_t)(rcr(0x11) & ~0x10));     // clear
    ck("CR11[4] = 0 clears the request", (in8(0x3c2) >> 7) | m->intr_pull, 0);
    wcr(0x11, (uint8_t)(rcr(0x11) | 0x30));
    wgr(0x17, 0x00);
    // STAT: bit 3 vertical retrace, bit 0 display disabled (Table 9-1, 3DA)
    {
        int saw_vs = 0, saw_de = 0, saw_blank = 0;
        for (int i = 0; i < 20000; i++) {
            uint8_t s = in8(0x3da);
            if (s & 0x08) saw_vs++;
            if (!(s & 0x01)) saw_de++; else saw_blank++;
        }
        ckf("STAT[3] is seen during vertical sync, STAT[0] both ways", saw_vs > 0 && saw_de > 0 && saw_blank > 0);
    }
    // GR16/GR17[1:0]: the active display line, read 17 then 16 (TRM 8.25)
    {
        bool plausible = true;
        for (int i = 0; i < 50; i++) {
            int hi = rgr(0x17) & 3, lo = rgr(0x16);
            int line = (hi << 8) | lo;
            if (line >= H + 8) plausible = false;
        }
        ckf("GR16/GR17 line counter stays below the vertical total", plausible);
    }
}

static void test_picture() {
    printf("-- display: a bigger picture to look at\n");
    // 320 x 200 at 8 bpp with a colour wedge, a 16-bpp strip blitted into
    // it with the pattern fill, and the cursor
    memset(vram, 0, sizeof vram);
    for (int i = 0; i < 256; i++) set_pal((uint8_t)i, (uint8_t)(i >> 2), (uint8_t)(i >> 2), (uint8_t)(i >> 2));
    for (int i = 0; i < 64; i++) { set_pal((uint8_t)i, (uint8_t)i, 0, 0); set_pal((uint8_t)(64 + i), 0, (uint8_t)i, 0); set_pal((uint8_t)(128 + i), 0, 0, (uint8_t)i); }
    const int W = 320, H = 200;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) vram[y * 512 + x] = (uint8_t)((x * 256) / W);
    wgr(0x0e, 0x20);
    Blt b;
    const uint8_t pat[8] = {0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55};
    memcpy(&vram[0x80000], pat, 8);
    b.fg = 0xc0; b.bg = 0xff; b.width = 199; b.height = 39; b.dpitch = 512; b.dst = 80 * 512 + 60; b.src = 0x80000; b.mode = 0xc0;
    blt_run(b);
    set_mode(W, H, 512, 8, 0x00);
    grab_frame();
    {
        bool ok = true;
        for (int x = 0; x < W; x++) {
            uint8_t i = (uint8_t)((x * 256) / W);
            uint32_t want = i < 64 ? c6(i) << 16 : i < 128 ? c6((uint8_t)(i - 64)) << 8 : i < 192 ? c6((uint8_t)(i - 128)) : (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)(i >> 2)) << 8) | c6((uint8_t)(i >> 2));
            if ((frame[10 * W + x] & 0xffffff) != want) ok = false;
        }
        ckf("320 x 200: the colour wedge on line 10", ok);
        ok = true;
        for (int y = 80; y < 120; y++)
            for (int x = 60; x < 260; x++) {
                int bit = (pat[(y - 80) & 7] >> (7 - ((x - 60) & 7))) & 1;
                uint8_t i = bit ? 0xc0 : 0xff;
                uint32_t want = (c6((uint8_t)(i >> 2)) << 16) | (c6((uint8_t)(i >> 2)) << 8) | c6((uint8_t)(i >> 2));
                if ((frame[y * W + x] & 0xffffff) != want) ok = false;
            }
        ckf("320 x 200: the checkerboard the blitter drew", ok);
        write_ppm("obj/gd5446-320x200.ppm", frame, W, H);
        printf("  obj/gd5446-320x200.ppm written; frame of %d clocks\n", (int)((W / 8 + 8) * 8 * (H + 8)));
    }
    wgr(0x0e, 0x00);
}

// scan_hold and the mir_* ports: a host that draws the picture itself
static void test_scan_hold_and_mirror() {
    printf("\nscan_hold and the register mirror\n");
    reset();
    wsr(0x02, 0x0f);
    set_mode(320, 200, 320, 8, 0x00);
    set_pal(7, 0x11, 0x22, 0x33);
    wcr(0x0c, 0x12); wcr(0x0d, 0x34);
    out8(0x3c4, 0x70); out8(0x3c5, 0x05);   // cursor X = 05h:3 (the low three bits ride in the index's top bits)
    out8(0x3c4, 0x51); out8(0x3c5, 0x06);   // cursor Y = 06h:2
    ticks(4);
    auto crb = [&](int i) { return (uint8_t)((m->mir_cr[i / 4] >> (8 * (i % 4))) & 0xff); };
    ck("mirror: CR0C", crb(0x0c), 0x12);
    // CR50-CR5F: the extension registers, CR51[3] the capture enable (the Picasso IV
    // board reads it as its monitor switch)
    auto crvb = [&](int i) { return (uint8_t)((m->mir_crv[i / 4] >> (8 * (i % 4))) & 0xff); };
    ck("mirror: CR51 at reset", crvb(1), 0x00);
    wcr(0x51, 0x09); wcr(0x57, 0x38); ticks(2);
    ck("mirror: CR51 after a write of 09h", crvb(1), 0x09);
    ck("mirror: CR57 sits at its own place", crvb(7), 0x38);
    ck("mirror: CR50 untouched", crvb(0), 0x00);
    wcr(0x51, 0x00); wcr(0x57, 0x00); ticks(2);
    ck("mirror: CR51 cleared again", crvb(1), 0x00);
    ck("mirror: CR0D", crb(0x0d), 0x34);
    ck("mirror: CR01 as programmed", crb(0x01), rcr(0x01));
    in8(0x3da); out8(0x3c0, 0x03); out8(0x3c0, 0x0b);    // AR03
    ck("mirror: AR03", (m->mir_ar[0] >> 24) & 0xff, 0x0b);
        ck("mirror: cursor X", m->mir_cur_x, 0x2b);
    ck("mirror: cursor Y", m->mir_cur_y, 0x32);
    m->mir_pal_a = 7; ticks(2);
    ck("mirror: palette entry 7", m->mir_pal_d, (0x11u << 12) | (0x22u << 6) | 0x33u);
    // with the hold the display makes no memory requests at all
    m->scan_hold = 1;
    ticks(2);
    uint64_t reqs = 0;
    for (int i = 0; i < 400000; i++) { tick(); if (m->m_req) reqs++; }
    ck("scan_hold: no display fetches in a frame", reqs, 0);
    ckf("scan_hold: the frame strobe still comes", frames_seen > 0);
    // and a host access still gets through
    mem_wr32(0x100, 0xdeadbeef);
    ck("scan_hold: the host still reaches memory", mem_rd32(0x100), 0xdeadbeef);
    m->scan_hold = 0;
    reqs = 0;
    for (int i = 0; i < 400000; i++) { tick(); if (m->m_req) reqs++; }
    ckf("scan_hold off: the display fetches again", reqs > 1000);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    setvbuf(stdout, NULL, _IOLBF, 0);
    m = new Vgd5446;
    reset();
    test_reset_and_ids();
    test_io_mechanics();
    test_pci_config();
    test_memory_apertures();
    test_blitter_basic();
    test_blitter_expand();
    test_blitter_system();
    test_blitter_control();
    test_display_modes();
    test_display_cursor_irq();
    test_picture();
    test_scan_hold_and_mirror();
    printf("tb_gd5446: %d checks, %d failed\n", checks, fails);
    delete m;
    return fails ? 1 : 0;
}
