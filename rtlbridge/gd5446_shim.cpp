/*
 * gd5446_shim.cpp - retrochips_gd5446.h over the verilated CL-GD5446.
 *
 * Plumbing only; the chip is rtl/gd5446/gd5446.sv. The shim is the
 * board around it: a 4-Mbyte DRAM answered in the same tick, the pixel
 * clock enable held high, PCI-lane accesses on the host port, and a
 * frame grabber on pix_de/pix_rgb. retrochips_gd5446_render() is the one
 * thing here that is not plumbing: a C reading of the same registers
 * the RTL displays from, for a host that cannot clock a whole frame.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_gd5446.h"

#include <cstring>
#include <vector>

namespace {
const size_t VRAM_SIZE = 4u * 1024 * 1024;
const double REF_HZ = 14318180.0;
}

// A card model that holds the chip (amigachips' picasso4) compiles this
// file with RETROCHIPS_GD5446_RENDER_ONLY for the two _state() functions,
// which need no verilated model.
#ifndef RETROCHIPS_GD5446_RENDER_ONLY
#include "Vgd5446.h"
#include "Vgd5446___024root.h"
#include "verilated.h"

struct RetrochipsGd5446 {
    Vgd5446 *m;
    uint64_t ticks;
    unsigned poll_boost;
    uint8_t *vram;

    // frame grabbing
    std::vector<uint32_t> cur, last;
    int cap_x, cap_y, cap_w, last_w, last_h;
    bool last_de;
    uint64_t frames;
};

static void tick(RetrochipsGd5446 *g) {
    Vgd5446 *m = g->m;
    m->clk = 0;
    m->eval();
    m->m_ack = m->m_req;
    if (m->m_req) {
        uint32_t a = (uint32_t)m->m_addr * 8;
        if (m->m_we) {
            for (int i = 0; i < 8; i++)
                if (m->m_be & (1u << i)) g->vram[a + i] = (uint8_t)(m->m_wdata >> (8 * i));
        } else {
            uint64_t q = 0;
            for (int i = 0; i < 8; i++) q |= (uint64_t)g->vram[a + i] << (8 * i);
            m->m_rdata = q;
        }
    }
    m->eval();
    m->clk = 1;
    m->eval();
    g->ticks++;

    if (m->frame) {
        // the frame just finished: keep it
        g->last.swap(g->cur);
        g->last_w = g->cap_w;
        g->last_h = g->cap_y + (g->last_de ? 1 : 0);
        g->frames++;
        g->cur.clear();
        g->cap_x = g->cap_y = 0;
        g->cap_w = 0;
        g->last_de = false;
    }
    if (m->pix_de) {
        g->cur.push_back(m->pix_rgb);
        g->cap_x++;
    } else if (g->last_de) {
        if (g->cap_w == 0) g->cap_w = g->cap_x;
        g->cap_x = 0;
        g->cap_y++;
    }
    g->last_de = m->pix_de;
}

extern "C" {

RetrochipsGd5446 *retrochips_gd5446_new(void) {
    RetrochipsGd5446 *g = new RetrochipsGd5446();
    g->m = new Vgd5446;
    g->vram = new uint8_t[VRAM_SIZE]();
    g->poll_boost = 64;
    g->m->pclk_en = 1;
    g->m->ddc_scl_in = 1;
    g->m->ddc_sda_in = 1;
    retrochips_gd5446_reset(g);
    return g;
}

void retrochips_gd5446_free(RetrochipsGd5446 *g) {
    delete g->m;
    delete[] g->vram;
    delete g;
}

void retrochips_gd5446_reset(RetrochipsGd5446 *g) {
    g->m->rst = 1;
    g->m->h_req = 0;
    for (int i = 0; i < 4; i++) tick(g);
    g->m->rst = 0;
    tick(g);
    g->cur.clear();
    g->cap_x = g->cap_y = g->cap_w = 0;
    g->last_de = false;
}

void retrochips_gd5446_run(RetrochipsGd5446 *g, uint64_t n) {
    while (n-- > 0) tick(g);
}

uint64_t retrochips_gd5446_ticks(const RetrochipsGd5446 *g) { return g->ticks; }

static uint32_t host_access(RetrochipsGd5446 *g, int space, uint32_t addr, int size, bool we, uint32_t val) {
    Vgd5446 *m = g->m;
    unsigned lane = addr & 3;
    unsigned be = ((1u << size) - 1u) << lane;
    m->h_space = (uint8_t)space;
    m->h_addr = addr & ~3u & 0x1ffffffu;
    m->h_we = we;
    m->h_be = be & 0xf;
    m->h_wdata = val << (8 * lane);
    m->h_req = 1;
    uint64_t t0 = g->ticks;
    do {
        tick(g);
        if (g->ticks - t0 > 20000000ull) break;        // a held access: the engine never took its set
    } while (!m->h_ack);
    uint32_t v = m->h_rdata >> (8 * lane);
    m->h_req = 0;
    tick(g);
    if (size < 4) v &= (1u << (8 * size)) - 1u;
    return v;
}

uint32_t retrochips_gd5446_read(RetrochipsGd5446 *g, int space, uint32_t addr, int size) {
    uint32_t v = host_access(g, space, addr, size, false, 0);
    // a guest polling GR31: give the engine some time per poll
    if (g->poll_boost && g->m->rootp->gd5446__DOT__blt_busy) {
        bool gr31 = (space == RETROCHIPS_GD5446_IO && (addr & 0x3ff) == 0x3cf && g->m->rootp->gd5446__DOT__grx == 0x31) ||
                    (space == RETROCHIPS_GD5446_REGS && (addr & 0xfff) == 0x140) ||
                    (space == RETROCHIPS_GD5446_REGS && (addr & 0x1f) == 0x0f && g->m->rootp->gd5446__DOT__grx == 0x31);
        if (gr31) retrochips_gd5446_run(g, g->poll_boost);
    }
    return v;
}

void retrochips_gd5446_write(RetrochipsGd5446 *g, int space, uint32_t addr, int size, uint32_t val) {
    host_access(g, space, addr, size, true, val);
}

void retrochips_gd5446_set_poll_boost(RetrochipsGd5446 *g, unsigned t) { g->poll_boost = t; }

uint8_t *retrochips_gd5446_vram(RetrochipsGd5446 *g, size_t *size) {
    if (size) *size = VRAM_SIZE;
    return g->vram;
}

int retrochips_gd5446_intr(RetrochipsGd5446 *g) { return g->m->intr_pull; }
int retrochips_gd5446_blt_busy(RetrochipsGd5446 *g) { return g->m->rootp->gd5446__DOT__blt_busy; }
unsigned retrochips_gd5446_underruns(RetrochipsGd5446 *g) { return g->m->fifo_underruns; }

int retrochips_gd5446_run_frame(RetrochipsGd5446 *g, uint64_t max_ticks,
                                const uint32_t **pixels, int *w, int *h) {
    uint64_t f0 = g->frames;
    uint64_t t0 = g->ticks;
    while (g->frames == f0) {
        tick(g);
        if (g->ticks - t0 >= max_ticks) return 0;
    }
    if (pixels) *pixels = g->last.data();
    if (w) *w = g->last_w;
    if (h) *h = g->last_h;
    return 1;
}

}  /* extern "C" */
#endif /* RETROCHIPS_GD5446_RENDER_ONLY */

// ---- the register state, read behind the chip's back (no side effects) --

#ifndef RETROCHIPS_GD5446_RENDER_ONLY
static RetrochipsGd5446State state_of(RetrochipsGd5446 *g) {
    auto *r = g->m->rootp;
    RetrochipsGd5446State st;
    st.cr = &r->gd5446__DOT__cr[0];
    st.sr = &r->gd5446__DOT__sr[0];
    st.misc = r->gd5446__DOT__misc;
    st.hdr = r->gd5446__DOT__hdr;
    st.pixmask = r->gd5446__DOT__pixmask;
    st.cur_x = ((unsigned)st.sr[0x10] << 3) | r->gd5446__DOT__cur_x_lo;
    st.cur_y = ((unsigned)st.sr[0x11] << 3) | r->gd5446__DOT__cur_y_lo;
    st.pal = &r->gd5446__DOT__pal[0];
    st.pal_x = &r->gd5446__DOT__pal_x[0];
    st.vram = g->vram;
    return st;
}
#endif

extern "C" {

static inline uint32_t rgb18(uint32_t p) {
    uint32_t r = (p >> 12) & 0x3f, gr = (p >> 6) & 0x3f, b = p & 0x3f;
    return ((r << 2 | r >> 4) << 16) | ((gr << 2 | gr >> 4) << 8) | (b << 2 | b >> 4);
}
static inline uint32_t c5(uint32_t c) { c &= 0x1f; return (c << 3) | (c >> 2); }
static inline uint32_t c6(uint32_t c) { c &= 0x3f; return (c << 2) | (c >> 4); }

struct Geo {
    bool on, ext, mux8;
    int bpp, chars, width, height, repeat;
    uint32_t start, pitch, line_cmp;
};

static Geo geo_of(const RetrochipsGd5446State &R) {
    Geo G;
    const uint8_t *cr = R.cr, *sr = R.sr;
    G.on = (cr[0x17] & 0x80) && !(sr[0x01] & 0x20);
    G.ext = sr[0x07] & 1;
    int path = (sr[0x07] >> 1) & 7;
    bool pal_mode = !(R.hdr & 0x80) || ((R.hdr & 0xc0) == 0xc0 && (R.hdr & 0x0f) == 0x0a);
    G.bpp = path == 3 ? 2 : path == 2 ? 3 : path == 4 ? 4 : 1;
    if (!G.ext) G.bpp = 1;
    G.mux8 = G.ext && path == 3 && pal_mode;
    G.chars = cr[0x01] + 1;
    G.width = G.chars * (G.mux8 ? 16 : 8);
    G.height = (cr[0x12] | ((cr[0x07] & 0x02) << 7) | ((cr[0x07] & 0x40) << 3)) + 1;
    G.repeat = ((cr[0x09] & 0x1f) + 1) * ((cr[0x09] & 0x80) ? 2 : 1);
    uint32_t sa = cr[0x0d] | (cr[0x0c] << 8) | ((cr[0x1b] & 1) << 16) | ((cr[0x1b] & 0x0c) << 15) | ((cr[0x1d] & 0x80) << 12);
    G.start = sa * 4;
    G.pitch = (cr[0x13] | ((cr[0x1b] & 0x10) << 4)) * 8;
    G.line_cmp = cr[0x18] | ((cr[0x07] & 0x10) << 4) | ((cr[0x09] & 0x40) << 3);
    return G;
}

int retrochips_gd5446_mode_state(const RetrochipsGd5446State *st, int *width, int *height, int *bpp,
                                 uint32_t *pixel_clock_hz, uint32_t *frame_ticks) {
    const RetrochipsGd5446State &R = *st;
    Geo G = geo_of(R);
    if (!(R.cr[0x17] & 0x80)) return 0;
    if (width) *width = G.width;
    if (height) *height = G.height;
    if (bpp) *bpp = G.mux8 ? 8 : G.bpp * 8;
    if (pixel_clock_hz) {
        int sel = (R.misc >> 2) & 3;
        unsigned num = R.sr[0x0b + sel] & 0x7f;
        unsigned den = (R.sr[0x1b + sel] >> 1) & 0x7f;
        unsigned ps = R.sr[0x1b + sel] & 1;
        double hz;
        if (R.sr[0x1f] & 0x40) hz = REF_HZ * (R.sr[0x1f] & 0x3f) / 8.0 / (ps ? 2 : 1);
        else hz = den ? REF_HZ * num / den / (ps ? 2 : 1) : 0;
        if (G.mux8) hz *= 2;        // two pixels a DCLK
        *pixel_clock_hz = (uint32_t)hz;
    }
    if (frame_ticks) {
        uint32_t htot = (R.cr[0x00] + 5u) * (G.mux8 ? 16 : 8);
        uint32_t vtot = (R.cr[0x06] | ((R.cr[0x07] & 1) << 8) | ((R.cr[0x07] & 0x20) << 4)) + 2u;
        *frame_ticks = htot * vtot * ((R.cr[0x17] & 0x04) ? 2 : 1);
    }
    return 1;
}

#ifndef RETROCHIPS_GD5446_RENDER_ONLY
int retrochips_gd5446_mode(RetrochipsGd5446 *g, int *width, int *height, int *bpp,
                           uint32_t *pixel_clock_hz, uint32_t *frame_ticks) {
    RetrochipsGd5446State st = state_of(g);
    return retrochips_gd5446_mode_state(&st, width, height, bpp, pixel_clock_hz, frame_ticks);
}
#endif

int retrochips_gd5446_render_state(const RetrochipsGd5446State *st, uint32_t *out, int max_pixels) {
    const RetrochipsGd5446State &R = *st;
    Geo G = geo_of(R);
    if (!G.on || G.width * G.height > max_pixels) return 0;
    const uint8_t *vram = R.vram;
    const uint32_t vmask = (uint32_t)VRAM_SIZE - 1;

    // cursor
    bool cur_en = R.sr[0x12] & 1, cur_big = R.sr[0x12] & 4;
    int cur_size = cur_big ? 64 : 32;
    uint32_t cur_base = (uint32_t)VRAM_SIZE - 16384 + (cur_big ? ((R.sr[0x13] >> 2) & 0xf) * 1024 : (R.sr[0x13] & 0x3f) * 256);
    uint32_t cur_bg = rgb18(R.pal_x[0]);
    uint32_t cur_fg = rgb18(R.pal_x[15]);

    uint32_t line_base = G.start;
    int rs = 0;
    int bytes_per_pixel = G.mux8 ? 1 : G.bpp;
    for (int y = 0; y < G.height; y++) {
        if (y > 0) {
            if ((uint32_t)(y - 1) == G.line_cmp && rs == G.repeat - 1) { line_base = 0; rs = 0; }
            else if (rs == G.repeat - 1) { line_base += G.pitch; rs = 0; }
            else rs++;
        }
        uint32_t *row = out + (size_t)y * G.width;
        for (int x = 0; x < G.width; x++) {
            uint32_t a = (line_base + (uint32_t)x * bytes_per_pixel) & vmask;
            uint32_t px;
            if (bytes_per_pixel == 1) {
                uint8_t v = vram[a];
                if (R.hdr == 0xc8) px = (v << 16) | (v << 8) | v;
                else if (R.hdr == 0xc9) {
                    uint32_t r = v >> 5, gg = (v >> 2) & 7, b = v & 3;
                    px = (((r << 5) | (r << 2) | (r >> 1)) << 16) | (((gg << 5) | (gg << 2) | (gg >> 1)) << 8) | ((b << 6) | (b << 4) | (b << 2) | b);
                } else px = rgb18(R.pal[v & R.pixmask]);
            } else if (bytes_per_pixel == 2) {
                uint32_t v = vram[a] | (vram[(a + 1) & vmask] << 8);
                if ((R.hdr & 0x40) && (R.hdr & 0x0f) == 1)
                    px = (c5(v >> 11) << 16) | (c6(v >> 5) << 8) | c5(v);
                else if ((R.hdr & 0x10) && (v & 0x8000))
                    px = rgb18(R.pal[(v & 0xff) & R.pixmask]);
                else
                    px = (c5(v >> 10) << 16) | (c5(v >> 5) << 8) | c5(v);
            } else {
                px = (vram[(a + 2) & vmask] << 16) | (vram[(a + 1) & vmask] << 8) | vram[a];
            }
            if (cur_en && (unsigned)x >= R.cur_x && (unsigned)x < R.cur_x + cur_size &&
                (unsigned)y >= R.cur_y && (unsigned)y < R.cur_y + cur_size) {
                int cx = x - (int)R.cur_x, cy = y - (int)R.cur_y;
                uint32_t p0a, p1a;
                if (cur_big) { p0a = cur_base + cy * 16; p1a = p0a + 8; }
                else { p0a = cur_base + cy * 4; p1a = p0a + 128; }
                int bit0 = (vram[(p0a + (cx >> 3)) & vmask] >> (7 - (cx & 7))) & 1;
                int bit1 = (vram[(p1a + (cx >> 3)) & vmask] >> (7 - (cx & 7))) & 1;
                if (bit1 && bit0) px = cur_fg;
                else if (bit1) px = cur_bg;
                else if (bit0) px = ~px & 0xffffff;
            }
            row[x] = px;
        }
    }
    return G.width * G.height;
}

#ifndef RETROCHIPS_GD5446_RENDER_ONLY
int retrochips_gd5446_render(RetrochipsGd5446 *g, uint32_t *out, int max_pixels) {
    RetrochipsGd5446State st = state_of(g);
    return retrochips_gd5446_render_state(&st, out, max_pixels);
}
#endif

}  /* extern "C" */
