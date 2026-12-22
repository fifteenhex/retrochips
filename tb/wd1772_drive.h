// wd1772_drive.h - a 5 1/4 inch drive and a track encoder/decoder for the
// WD1772 testbenches (tb_wd1772.cpp, tb_wd1772_bus.cpp).
//
// Nothing here is taken from the core. The track formats are the data
// sheet's recommended ones (WD1770/1772 data sheet pp. 58-60, "WD" below):
// FM on p. 58/59, MFM on p. 59/60, gap sizes from the table on p. 60. The
// CRC is CRC-CCITT, G(x) = x^16 + x^12 + x^5 + 1, preset to ones (WD
// p. 45), computed here bit by bit. MFM's rule (a clock pulse between two
// zero data bits) and FM's (a clock pulse in every cell) are the standard
// encodings the data sheet names (p. 43); the missing-clock A1 and C2 are
// WD p. 55's footnotes, written out as raw cells.
//
// The drive works in HALF CELLS: a cell holds 1 where there is a flux
// transition. A half cell is 16 ticks of the 8 MHz CLK in MFM, 32 in FM.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <cstdint>
#include <cstdlib>
#include <map>
#include <vector>

typedef std::vector<uint8_t> Cells;

static uint16_t crc_ccitt(uint16_t c, uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        int x = ((c >> 15) ^ (b >> i)) & 1;
        c = (uint16_t)(c << 1);
        if (x) c ^= 0x1021;
    }
    return c;
}

struct Enc {
    Cells c;
    bool mfm;
    int prev = 0;           // last data bit (MFM)
    uint16_t crc = 0xffff;
    explicit Enc(bool m) : mfm(m) {}
    void raw16(uint16_t w) { for (int i = 15; i >= 0; i--) c.push_back((w >> i) & 1); }
    // a byte, clock pattern `clk` in FM (0xff for data)
    void byte(uint8_t b, uint8_t clk = 0xff) {
        crc = crc_ccitt(crc, b);
        for (int i = 7; i >= 0; i--) {
            int d = (b >> i) & 1;
            if (mfm) c.push_back(!prev && !d);
            else c.push_back((clk >> i) & 1);
            c.push_back(d);
            prev = d;
        }
    }
    void bytes(uint8_t b, int n) { for (int i = 0; i < n; i++) byte(b); }
    // MFM A1 with a missing clock (4489): the CRC is preset before the
    // first of a run, so it covers all three (WD p. 45: "starting with the
    // address mark")
    void a1(int n = 3) {
        crc = 0xffff;
        for (int i = 0; i < n; i++) { raw16(0x4489); crc = crc_ccitt(crc, 0xa1); }
        prev = 1;
    }
    void c2() { raw16(0x5224); prev = 0; }
    // FM address mark: clock C7, CRC preset before it
    void fm_mark(uint8_t b) { crc = 0xffff; byte(b, 0xc7); }
    void put_crc(bool bad = false) {
        uint16_t v = crc ^ (bad ? 0x0101 : 0);
        byte(v >> 8);
        byte(v & 0xff);
    }
};

struct SecSpec {
    int track, side, sector, len;   // len code 0..3 (WD p. 47)
    std::vector<uint8_t> data;
    bool deleted = false, bad_id_crc = false, bad_data_crc = false;
};

// One track in the data sheet's recommended format, padded with gap 4 to
// `bytes` bytes (a short track keeps simulated revolutions short).
static Cells format_track(bool mfm, const std::vector<SecSpec> &secs, int bytes) {
    Enc e(mfm);
    if (mfm) {
        e.bytes(0x4e, 60);                                    // WD p. 60 gap I
        for (auto &s : secs) {
            e.bytes(0x00, 12); e.a1(); e.byte(0xfe);
            e.byte(s.track); e.byte(s.side); e.byte(s.sector); e.byte(s.len);
            e.put_crc(s.bad_id_crc);
            e.bytes(0x4e, 22); e.bytes(0x00, 12); e.a1();     // gap II
            e.byte(s.deleted ? 0xf8 : 0xfb);
            for (uint8_t b : s.data) e.byte(b);
            e.put_crc(s.bad_data_crc);
            e.bytes(0x4e, 24);                                // gap III
        }
        while ((int)e.c.size() < bytes * 16) e.byte(0x4e);    // gap IV
    } else {
        e.bytes(0xff, 40);                                    // WD p. 58
        for (auto &s : secs) {
            e.bytes(0x00, 6); e.fm_mark(0xfe);
            e.byte(s.track); e.byte(s.side); e.byte(s.sector); e.byte(s.len);
            e.put_crc(s.bad_id_crc);
            e.bytes(0xff, 11); e.bytes(0x00, 6);
            e.fm_mark(s.deleted ? 0xf8 : 0xfb);
            for (uint8_t b : s.data) e.byte(b);
            e.put_crc(s.bad_data_crc);
            e.bytes(0xff, 10);
        }
        while ((int)e.c.size() < bytes * 16) e.byte(0xff);
    }
    e.c.resize(bytes * 16);
    return e.c;
}

static std::vector<uint8_t> pattern(int n, int seed) {
    std::vector<uint8_t> v(n);
    for (int i = 0; i < n; i++) v[i] = (uint8_t)(i * 7 + seed * 31 + (i >> 3));
    return v;
}

// ---- decoding a track the controller wrote --------------------------------

// data bits of the byte whose clock cell is at `p` (circular)
static uint8_t dec_byte(const Cells &c, size_t p) {
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) b = (uint8_t)(b << 1 | c[(p + 2 * i + 1) % c.size()]);
    return b;
}
static uint8_t dec_clock(const Cells &c, size_t p) {
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) b = (uint8_t)(b << 1 | c[(p + 2 * i) % c.size()]);
    return b;
}
static uint16_t raw_at(const Cells &c, size_t p) {
    uint16_t w = 0;
    for (int i = 0; i < 16; i++) w = (uint16_t)(w << 1 | c[(p + i) % c.size()]);
    return w;
}

struct Found {
    bool ok = false;
    uint8_t mark = 0;
    std::vector<uint8_t> data;
    bool crc_ok = false;
    size_t id_end = 0, dam_pos = 0;   // cell positions
    int a1_count = 0, zeros_before = 0;
    uint8_t after = 0;                // the byte after the data CRC
};

// Find the sector whose ID says `sector`, then its data field.
static Found find_sector(const Cells &c, bool mfm, int sector, int nbytes) {
    Found f;
    size_t n = c.size();
    for (size_t p = 0; p < n; p++) {
        size_t q;
        uint16_t crc;
        if (mfm) {
            if (raw_at(c, p) != 0x4489) continue;
            q = p;
            while (raw_at(c, q) == 0x4489) q += 16;
            if (dec_byte(c, q) != 0xfe) continue;
            crc = 0xffff;
            for (size_t r = p; r < q; r += 16) crc = crc_ccitt(crc, 0xa1);
        } else {
            if (dec_clock(c, p) != 0xc7 || dec_byte(c, p) != 0xfe) continue;
            q = p;
            crc = 0xffff;
        }
        crc = crc_ccitt(crc, 0xfe);
        uint8_t id[6];
        for (int i = 0; i < 6; i++) { id[i] = dec_byte(c, q + 16 * (i + 1)); crc = crc_ccitt(crc, id[i]); }
        if (crc != 0 || id[2] != sector) continue;
        f.id_end = q + 16 * 7;
        // the data mark: within 60 bytes of the ID
        for (size_t d = f.id_end; d < f.id_end + 16 * 60; d++) {
            size_t m;
            uint16_t dc;
            if (mfm) {
                if (raw_at(c, d) != 0x4489) continue;
                m = d;
                int a1 = 0;
                while (raw_at(c, m) == 0x4489) { m += 16; a1++; }
                f.a1_count = a1;
                dc = 0xffff;
                for (int i = 0; i < a1; i++) dc = crc_ccitt(dc, 0xa1);
                int z = 0;
                for (size_t r = d - 16; z < 40 && dec_byte(c, r) == 0x00; r -= 16) z++;
                f.zeros_before = z;
            } else {
                if (dec_clock(c, d) != 0xc7) continue;
                uint8_t mk = dec_byte(c, d);
                if ((mk & 0xfc) != 0xf8) continue;
                m = d;
                dc = 0xffff;
                int z = 0;
                for (size_t r = d - 16; z < 40 && dec_byte(c, r) == 0x00 && dec_clock(c, r) == 0xff; r -= 16) z++;
                f.zeros_before = z;
            }
            f.dam_pos = m;
            f.mark = dec_byte(c, m);
            dc = crc_ccitt(dc, f.mark);
            for (int i = 0; i < nbytes; i++) { uint8_t b = dec_byte(c, m + 16 * (i + 1)); f.data.push_back(b); dc = crc_ccitt(dc, b); }
            dc = crc_ccitt(dc, dec_byte(c, m + 16 * (nbytes + 1)));
            dc = crc_ccitt(dc, dec_byte(c, m + 16 * (nbytes + 2)));
            f.crc_ok = dc == 0;
            f.after = dec_byte(c, m + 16 * (nbytes + 3));
            f.ok = true;
            return f;
        }
    }
    return f;
}

// ---- the drive -----------------------------------------------------------

struct Pulse { long t; int width; };

struct Drive {
    bool mfm = true;
    int hc = 16;                      // ticks per half cell
    int track_bytes = 2000;
    int cyl = 5, max_cyl = 79;
    bool stuck_off_t0 = false;        // TR00 never asserted
    bool wprt = false;
    int jitter = 0;                   // read pulse jitter, +- ticks
    int permille = 0;                 // spindle speed error: cells this much longer
    std::map<int, Cells> trk;
    long rot = 0;                     // tick within the revolution
    long now = 0;
    int ip_width = 400;               // ticks (50 us; WD p. 64: TIP >= 20 us)
    int index_count = 0;              // leading edges of IP
    std::vector<long> index_times;
    // outputs to the controller
    int ip_n = 1, rd_n = 1, tr00_n = 1, wprt_n = 1;
    // what the controller did
    int last_step = 0, last_dirc = 0, last_wg = 0, last_wd = 0;
    long dirc_changed = -1000000, step_rise = -1, step_width = -1;
    std::vector<long> step_times;
    std::vector<long> step_dirc_setup;
    std::vector<int> step_widths;
    long wg_rise = -1, wg_fall = -1, wd_first = -1, wd_last = -1;
    std::vector<Pulse> pulses;        // WD rising edges while WG
    long wd_rise_t = -1;
    int writes = 0;
    std::vector<int> offsets;         // early/late of each written pulse
    std::vector<int> written_cells;   // its half cell index from the first
    long write_cell0 = 0, first_cell = 0;

    Cells &cur() {
        Cells &c = trk[cyl];
        if (c.empty()) c.assign(track_bytes * 16, 0);
        return c;
    }
    // a half cell lasts hc * (1000 + permille) / 1000 ticks
    long rev_ticks() { return (long)cur().size() * hc * (1000 + permille) / 1000; }

    // inputs for this tick, given the motor
    void drive_pins(int mo) {
        tr00_n = (cyl == 0 && !stuck_off_t0) ? 0 : 1;
        wprt_n = wprt ? 0 : 1;
        if (!mo) { ip_n = 1; rd_n = 1; return; }   // a stopped drive has no index
        Cells &c = cur();
        long len = (long)hc * (1000 + permille);   // half cell, in 1/1000 ticks
        long cell = rot * 1000 / len, ph = (rot * 1000 % len) / 1000;
        if (cell >= (long)c.size()) cell = c.size() - 1;
        int ip = rot < ip_width ? 0 : 1;
        if (!ip && ip_n) { index_count++; index_times.push_back(now); }
        ip_n = ip;
        int j = 0;
        if (jitter) j = (int)((cell * 2654435761u + index_count * 40503u) >> 7) % (2 * jitter + 1) - jitter;
        rd_n = (c[cell] && !last_wg && ph >= hc / 2 - 1 + j && ph < hc / 2 + 2 + j) ? 0 : 1;
    }
    // the controller's outputs after the tick
    void observe(int mo, int step, int dirc, int wg, int wd) {
        if (dirc != last_dirc) dirc_changed = now;
        if (step && !last_step) {
            step_times.push_back(now);
            step_dirc_setup.push_back(now - dirc_changed);
            step_rise = now;
            if (dirc) { if (cyl < max_cyl) cyl++; }
            else if (cyl > 0) cyl--;
        }
        if (!step && last_step) step_widths.push_back((int)(now - step_rise));
        if (wg && !last_wg) { wg_rise = now; pulses.clear(); wd_first = -1; write_cell0 = rot / hc; }
        if (wg && wd && !last_wd) {
            if (wd_first < 0) wd_first = now;
            wd_last = now;
            wd_rise_t = now;
        }
        if (wg && !wd && last_wd && wd_rise_t >= 0) pulses.push_back({wd_rise_t, (int)(now - wd_rise_t)});
        if (!wg && last_wg) { wg_fall = now; commit(); }
        last_step = step; last_dirc = dirc; last_wg = wg; last_wd = wd;
        if (mo) {
            rot++;
            if (rot >= rev_ticks()) rot = 0;
        }
        now++;
    }
    // put what was written onto the track: the cells from WG rising to
    // WG falling are replaced; a pulse lands in the cell of its distance
    // from the first pulse, rounded, as a read head and separator would
    void commit() {
        Cells &c = cur();
        long n = c.size();
        long ncells = (wg_fall - wg_rise) / hc + 1;
        for (long i = 0; i < ncells; i++) c[(write_cell0 + i) % n] = 0;
        offsets.clear(); written_cells.clear();
        if (pulses.empty()) return;
        long t0 = pulses[0].t;
        long cell0 = write_cell0 + (t0 - wg_rise) / hc;
        first_cell = cell0 % n;
        for (auto &p : pulses) {
            long d = p.t - t0;
            long k = (d + hc / 2) / hc;
            offsets.push_back((int)(d - k * hc));
            written_cells.push_back((int)k);
            c[(cell0 + k) % n] = 1;
        }
        writes++;
    }
};
