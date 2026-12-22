/*
 * wd1772_shim.cpp - retrochips_wd1772.h over the verilated WD1772 core,
 * built as the WD1772 (Vwd1772) and as the WD1770 (Vwd1770), plus the
 * drives that serve sector images through the chip's drive pins.
 * Plumbing and the drive; the chip is rtl/wd1772/wd1772.sv.
 *
 * The drive encodes a track from the image in the data sheet's
 * recommended format (WD1770/1772 data sheet pp. 58-60): MFM with 4E gaps,
 * 12 zeros and three A1s with a missing clock before each mark; FM with
 * FF gaps, 6 zeros and marks with clock C7. CRC-CCITT preset to ones over
 * the marks and fields (p. 45). What the chip writes is recorded as WD
 * pulses while WG is high, placed in half cells by their distance from
 * the first (as a head and a data separator would), and the track is then
 * decoded back: every sector with good CRCs whose ID names this cylinder,
 * side and a sector of the image goes into the image.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_wd1772.h"
#include "Vwd1772.h"
#include "Vwd1770.h"
#include "verilated.h"
#include <cstring>
#include <vector>

namespace {

const long REV = 1600000;           // ticks per revolution: 200 ms at 8 MHz
const long INDEX = 16000;           // index pulse: 2 ms

uint16_t crc_ccitt(uint16_t c, uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        int x = ((c >> 15) ^ (b >> i)) & 1;
        c = (uint16_t)(c << 1);
        if (x) c ^= 0x1021;
    }
    return c;
}

struct Enc {
    std::vector<uint8_t> c;
    bool mfm;
    int prev = 0;
    uint16_t crc = 0xffff;
    void raw16(uint16_t w) { for (int i = 15; i >= 0; i--) c.push_back((w >> i) & 1); }
    void byte(uint8_t b, uint8_t clk = 0xff) {
        crc = crc_ccitt(crc, b);
        for (int i = 7; i >= 0; i--) {
            int d = (b >> i) & 1;
            c.push_back(mfm ? (!prev && !d) : ((clk >> i) & 1));
            c.push_back(d);
            prev = d;
        }
    }
    void bytes(uint8_t b, int n) { for (int i = 0; i < n; i++) byte(b); }
    void mark(uint8_t b) {
        crc = 0xffff;
        if (mfm) {
            for (int i = 0; i < 3; i++) { raw16(0x4489); crc = crc_ccitt(crc, 0xa1); }
            prev = 1;
            byte(b);
        } else
            byte(b, 0xc7);
    }
    void put_crc() { uint16_t v = crc; byte(v >> 8); byte(v & 0xff); }
};

struct Drive {
    bool present = false;
    uint8_t *img = nullptr;
    int cyls = 0, heads = 0, spt = 0, len = 0, first = 1, mfm = 1, wprot = 0;
    int cyl = 0;
    uint64_t written = 0;
    std::vector<uint8_t> cells;
    int cache_cyl = -1, cache_side = -1;
    int ssize() const { return 128 << len; }
    long ncells() const { return REV / (mfm ? 16 : 32); }
    uint8_t *sector(int c, int h, int s) { return img + (((long)c * heads + h) * spt + s) * ssize(); }
};

// bytes of the recommended format for one sector (pp. 58-60)
int sector_bytes(bool mfm, int ss) {
    return mfm ? 12 + 3 + 1 + 4 + 2 + 22 + 12 + 3 + 1 + ss + 2 + 24
               : 6 + 1 + 4 + 2 + 11 + 6 + 1 + ss + 2 + 10;
}

void build(Drive &d, int side) {
    Enc e;
    e.mfm = d.mfm;
    d.cells.clear();
    if (side >= d.heads || d.cyl >= d.cyls) {
        d.cells.assign(d.ncells(), 0);      // no track there: no flux
    } else {
        if (d.mfm) e.bytes(0x4e, 60); else e.bytes(0xff, 40);
        for (int s = 0; s < d.spt; s++) {
            if (d.mfm) e.bytes(0x00, 12); else e.bytes(0x00, 6);
            e.mark(0xfe);
            e.byte(d.cyl); e.byte(side); e.byte(d.first + s); e.byte(d.len);
            e.put_crc();
            if (d.mfm) { e.bytes(0x4e, 22); e.bytes(0x00, 12); }
            else { e.bytes(0xff, 11); e.bytes(0x00, 6); }
            e.mark(0xfb);
            const uint8_t *p = d.sector(d.cyl, side, s);
            for (int i = 0; i < d.ssize(); i++) e.byte(p[i]);
            e.put_crc();
            if (d.mfm) e.bytes(0x4e, 24); else e.bytes(0xff, 10);
        }
        while ((long)e.c.size() < d.ncells()) e.byte(d.mfm ? 0x4e : 0xff);
        e.c.resize(d.ncells());
        d.cells.swap(e.c);
    }
    d.cache_cyl = d.cyl;
    d.cache_side = side;
}

uint8_t dec_byte(const std::vector<uint8_t> &c, long p) {
    uint8_t b = 0;
    long n = c.size();
    for (int i = 0; i < 8; i++) b = (uint8_t)(b << 1 | c[(p + 2 * i + 1) % n]);
    return b;
}
uint8_t dec_clock(const std::vector<uint8_t> &c, long p) {
    uint8_t b = 0;
    long n = c.size();
    for (int i = 0; i < 8; i++) b = (uint8_t)(b << 1 | c[(p + 2 * i) % n]);
    return b;
}
uint16_t raw_at(const std::vector<uint8_t> &c, long p) {
    uint16_t w = 0;
    long n = c.size();
    for (int i = 0; i < 16; i++) w = (uint16_t)(w << 1 | c[(p + i) % n]);
    return w;
}

// The position just after a mark's sync (the mark byte's first cell), and
// the CRC preset with the syncs, or -1. MFM: one or more 4489s; FM: a
// clock of C7.
long mark_at(const std::vector<uint8_t> &c, bool mfm, long p, uint16_t *crc) {
    if (mfm) {
        if (raw_at(c, p) != 0x4489) return -1;
        long q = p;
        uint16_t k = 0xffff;
        while (raw_at(c, q) == 0x4489) { k = crc_ccitt(k, 0xa1); q += 16; }
        *crc = k;
        return q;
    }
    if (dec_clock(c, p) != 0xc7) return -1;
    *crc = 0xffff;
    return p;
}

// copy every good sector of the track overlapping [w0, w1) into the image
void decode_back(Drive &d, long w0, long w1) {
    const std::vector<uint8_t> &c = d.cells;
    long n = c.size();
    int side = d.cache_side;
    if (d.cache_cyl >= d.cyls || side >= d.heads) return;
    for (long p = 0; p < n; p++) {
        uint16_t crc;
        long q = mark_at(c, d.mfm, p, &crc);
        if (q < 0 || dec_byte(c, q) != 0xfe) continue;
        crc = crc_ccitt(crc, 0xfe);
        uint8_t id[6];
        for (int i = 0; i < 6; i++) { id[i] = dec_byte(c, q + 16 * (i + 1)); crc = crc_ccitt(crc, id[i]); }
        p = q + 16 * 7 - 1;
        if (crc != 0 || id[0] != d.cache_cyl || id[1] != side || id[3] != d.len) continue;
        int s = id[2] - d.first;
        if (s < 0 || s >= d.spt) continue;
        // the data mark within 60 bytes
        for (long r = q + 16 * 7; r < q + 16 * 67; r++) {
            uint16_t dc;
            long m = mark_at(c, d.mfm, r, &dc);
            if (m < 0) continue;
            uint8_t mk = dec_byte(c, m);
            if ((mk & 0xfc) != 0xf8) break;
            dc = crc_ccitt(dc, mk);
            std::vector<uint8_t> buf(d.ssize());
            for (int i = 0; i < d.ssize(); i++) { buf[i] = dec_byte(c, m + 16 * (i + 1)); dc = crc_ccitt(dc, buf[i]); }
            dc = crc_ccitt(dc, dec_byte(c, m + 16 * (d.ssize() + 1)));
            dc = crc_ccitt(dc, dec_byte(c, m + 16 * (d.ssize() + 2)));
            if (dc != 0) break;
            long end = m + 16 * (d.ssize() + 3);
            // the data field overlaps the cells just written (circular)
            long a = ((m - w0) % n + n) % n, len = ((w1 - w0) % n + n) % n;
            long b = ((end - w0) % n + n) % n;
            bool hit = a < len || b < len || (a > b);
            std::memcpy(d.sector(d.cache_cyl, side, s), buf.data(), d.ssize());
            if (hit) d.written++;
            p = end;
            break;
        }
    }
}

}  // namespace

struct RetrochipsWd1772 {
    int part;
    Vwd1772 *a = nullptr;
    Vwd1770 *b = nullptr;
    uint64_t ticks = 0;
    Drive d[4];
    int sel = -1, side = 0;
    long rot = 0;
    // raw pins (no drive selected)
    int rd_n = 1, ip_n = 1, tr00_n = 1, wprt_n = 1, dden_n = 0;
    int last_step = 0, last_wg = 0, last_wd = 0;
    long wg_t0 = 0, wg_rot0 = 0;
    std::vector<long> pulses;
};

// both models have the same ports; this applies f to whichever is in use
#define M(r, f) do { if ((r)->b) { auto *m = (r)->b; f; } else { auto *m = (r)->a; f; } } while (0)

static void clock(RetrochipsWd1772 *r, int tick) {
    M(r, m->tick = tick; m->clk = 0; m->eval(); m->clk = 1; m->eval();
          m->tick = 0; m->rd_end = 0; m->wr_begin = 0; m->wr_end = 0; m->eval());
}

static Drive *cur(RetrochipsWd1772 *r) {
    if (r->sel < 0 || !r->d[r->sel].present) return nullptr;
    return &r->d[r->sel];
}

static void commit(RetrochipsWd1772 *r, Drive &dv, long now) {
    int hc = dv.mfm ? 16 : 32;
    long n = dv.cells.size();
    long c0 = r->wg_rot0 / hc;
    long ncell = (now - r->wg_t0) / hc + 1;
    for (long i = 0; i < ncell && i < n; i++) dv.cells[(c0 + i) % n] = 0;
    if (!r->pulses.empty()) {
        long t0 = r->pulses[0];
        long first = (r->wg_rot0 + (t0 - r->wg_t0)) / hc;
        for (long t : r->pulses) {
            long k = (t - t0 + hc / 2) / hc;
            dv.cells[(first + k) % n] = 1;
        }
    }
    decode_back(dv, c0, c0 + ncell);
}

static void one_tick(RetrochipsWd1772 *r) {
    Drive *dv = cur(r);
    int mo;
    M(r, mo = m->mo);
    if (dv) {
        int hc = dv->mfm ? 16 : 32;
        if (dv->cache_cyl != dv->cyl || dv->cache_side != r->side) build(*dv, r->side);
        int rd = 1, ip = 1;
        if (mo) {
            long cell = (r->rot / hc) % (long)dv->cells.size(), ph = r->rot % hc;
            ip = r->rot < INDEX ? 0 : 1;
            rd = (dv->cells[cell] && !r->last_wg && ph >= hc / 2 - 1 && ph < hc / 2 + 2) ? 0 : 1;
        }
        M(r, m->rd_n = rd; m->ip_n = ip; m->tr00_n = dv->cyl == 0 ? 0 : 1;
              m->wprt_n = dv->wprot ? 0 : 1; m->dden_n = dv->mfm ? 0 : 1);
    } else {
        M(r, m->rd_n = r->rd_n; m->ip_n = r->ip_n; m->tr00_n = r->tr00_n;
              m->wprt_n = r->wprt_n; m->dden_n = r->dden_n);
    }
    clock(r, 1);
    long now = (long)r->ticks;
    int step, dirc, wg, wd;
    M(r, step = m->step; dirc = m->dirc; wg = m->wg; wd = m->wd; mo = m->mo);
    if (dv) {
        if (step && !r->last_step) {
            if (dirc) { if (dv->cyl < 85) dv->cyl++; }
            else if (dv->cyl > 0) dv->cyl--;
        }
        if (wg && !r->last_wg) { r->wg_t0 = now; r->wg_rot0 = r->rot; r->pulses.clear(); }
        if (wg && wd && !r->last_wd) r->pulses.push_back(now);
        if (!wg && r->last_wg) commit(r, *dv, now);
    }
    r->last_step = step; r->last_wg = wg; r->last_wd = wd;
    if (mo && ++r->rot >= REV) r->rot = 0;
    r->ticks++;
}

extern "C" {

RetrochipsWd1772 *retrochips_wd1772_new(int part) {
    RetrochipsWd1772 *r = new RetrochipsWd1772();
    r->part = part;
    if (part == RETROCHIPS_WD1770) r->b = new Vwd1770; else r->a = new Vwd1772;
    retrochips_wd1772_reset(r);
    return r;
}
void retrochips_wd1772_free(RetrochipsWd1772 *r) {
    delete r->a;
    delete r->b;
    delete r;
}
void retrochips_wd1772_reset(RetrochipsWd1772 *r) {
    M(r, m->rst = 1);
    for (int i = 0; i < 4; i++) clock(r, 1);
    M(r, m->rst = 0);
    clock(r, 1);
}

void retrochips_wd1772_tick(RetrochipsWd1772 *r, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) one_tick(r);
}
uint64_t retrochips_wd1772_tick_until(RetrochipsWd1772 *r, uint64_t n) {
    uint64_t i;
    for (i = 0; i < n; ) {
        one_tick(r);
        i++;
        int stop;
        M(r, stop = m->drq || m->intrq);
        if (stop) break;
    }
    return i;
}
uint64_t retrochips_wd1772_ticks(const RetrochipsWd1772 *r) { return r->ticks; }

void retrochips_wd1772_write(RetrochipsWd1772 *r, int reg, uint8_t val) {
    M(r, m->addr = reg & 3; m->din = val; m->wr_begin = 1);
    clock(r, 0);
    M(r, m->wr_end = 1);
    clock(r, 0);
}
uint8_t retrochips_wd1772_read(RetrochipsWd1772 *r, int reg) {
    uint8_t v;
    M(r, m->addr = reg & 3; m->rd = 1; m->eval(); v = m->dout; m->rd_end = 1);
    clock(r, 0);
    M(r, m->rd = 0; m->eval());
    return v;
}
uint8_t retrochips_wd1772_peek(RetrochipsWd1772 *r, int reg) {
    uint8_t v;
    M(r, m->addr = reg & 3; m->rd = 1; m->eval(); v = m->dout; m->rd = 0; m->eval());
    return v;
}
int retrochips_wd1772_drq(RetrochipsWd1772 *r) { int v; M(r, v = m->drq); return v; }
int retrochips_wd1772_intrq(RetrochipsWd1772 *r) { int v; M(r, v = m->intrq); return v; }

int retrochips_wd1772_insert(RetrochipsWd1772 *r, int drive, uint8_t *image,
                             int cyls, int heads, int spt, int len_code,
                             int first_sector, int mfm, int wprot) {
    if (drive < 0 || drive > 3 || len_code < 0 || len_code > 3 || !image) return -1;
    long track = mfm ? 6250 : 3125;
    if ((mfm ? 60 : 40) + (long)spt * sector_bytes(mfm, 128 << len_code) > track) return -1;
    Drive &d = r->d[drive];
    int cyl = d.cyl;
    d = Drive();
    d.present = true; d.img = image; d.cyls = cyls; d.heads = heads; d.spt = spt;
    d.len = len_code; d.first = first_sector; d.mfm = !!mfm; d.wprot = !!wprot;
    d.cyl = cyl;
    return 0;
}
void retrochips_wd1772_eject(RetrochipsWd1772 *r, int drive) {
    if (drive < 0 || drive > 3) return;
    int cyl = r->d[drive].cyl;
    r->d[drive] = Drive();
    r->d[drive].cyl = cyl;
}
void retrochips_wd1772_select(RetrochipsWd1772 *r, int drive, int side) {
    r->sel = (drive >= 0 && drive <= 3) ? drive : -1;
    r->side = side ? 1 : 0;
}
int retrochips_wd1772_cylinder(RetrochipsWd1772 *r, int drive) {
    return (drive >= 0 && drive <= 3) ? r->d[drive].cyl : -1;
}
uint64_t retrochips_wd1772_sectors_written(RetrochipsWd1772 *r, int drive) {
    return (drive >= 0 && drive <= 3) ? r->d[drive].written : 0;
}

void retrochips_wd1772_set_drive_pins(RetrochipsWd1772 *r, int rd_n, int ip_n,
                                      int tr00_n, int wprt_n) {
    r->rd_n = !!rd_n; r->ip_n = !!ip_n; r->tr00_n = !!tr00_n; r->wprt_n = !!wprt_n;
}
void retrochips_wd1772_set_dden(RetrochipsWd1772 *r, int dden_n) { r->dden_n = !!dden_n; }
int retrochips_wd1772_drive_pins(RetrochipsWd1772 *r) {
    int v;
    M(r, m->eval();
          v = (m->step ? RETROCHIPS_WD1772_STEP : 0) | (m->dirc ? RETROCHIPS_WD1772_DIRC : 0) |
              (m->mo ? RETROCHIPS_WD1772_MO : 0) | (m->wg ? RETROCHIPS_WD1772_WG : 0) |
              (m->wd ? RETROCHIPS_WD1772_WD : 0));
    return v;
}

}  /* extern "C" */
