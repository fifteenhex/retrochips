/*
 * i82072_drive.h - a floppy drive on the 82072's pins, for the testbench
 * (tb/tb_i82072.cpp) and the C bridge (i82072_shim.cpp). Header-only C++.
 *
 * It knows nothing of the RTL. A track is the list of its flux
 * transitions, as times in 24 MHz oscillator periods from the index
 * hole; the drive turns, raises IDX for the first IDX_LEN periods of a
 * revolution, pulses RDDATA at each transition under the selected head,
 * steps on STEP edges, reports TRK0, WP and RDY, and while WE is high
 * records every rising edge of WRDATA, splicing them into the track when
 * WE falls.
 *
 * Tracks are built here from sector images by an encoder of its own: the
 * IBM System 34 double density layout (82072 data sheet, Figure 12 p.
 * 3-56), MFM cells (a clock cell between two zero data bits), A1 sync
 * marks with the clock missing between data bits 4 and 5, and
 * CRC-CCITT (x^16 + x^12 + x^5 + 1, preset FFFF, over the A1s, the mark
 * and the field) computed from a table, not bit by bit as the RTL does.
 * decode() reads a track back the way a test would: intervals between
 * transitions rounded to cells.
 *
 * FM (single density, Figure 13 p. 3-56) is the same drive with cells
 * twice as long (the data rate is half the DSR's MFM figure, Table 4
 * p. 3-42): build_cells_fm()/decode_fm()/Drive::build_fm(). A bit is a
 * clock cell then a data cell, the clock a one except in an address
 * mark: C7h for FE, FB and F8, D7h for the index mark FC (the IBM 3740
 * values; the data sheet draws the format but gives no patterns). The
 * layout is 40 x FF, 6 x 00, FC, 26 x FF, then per sector 6 x 00, FE,
 * C H R N, CRC, 11 x FF, 6 x 00, FB or F8, data, CRC, GPL x FF; the CRC
 * starts at the mark, with no A1s.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef I82072_DRIVE_H
#define I82072_DRIVE_H

#include <algorithm>
#include <cstdint>
#include <map>
#include <vector>

namespace i82072drv {

static inline uint16_t crc16(const uint8_t *p, size_t n, uint16_t crc = 0xffff) {
    static uint16_t table[256];
    static bool made = false;
    if (!made) {
        for (int i = 0; i < 256; i++) {
            uint16_t v = (uint16_t)(i << 8);
            for (int k = 0; k < 8; k++)
                v = (v & 0x8000) ? (uint16_t)((v << 1) ^ 0x1021) : (uint16_t)(v << 1);
            table[i] = v;
        }
        made = true;
    }
    for (size_t i = 0; i < n; i++)
        crc = (uint16_t)((crc << 8) ^ table[((crc >> 8) ^ p[i]) & 0xff]);
    return crc;
}

/* A sector as the track builder lays it down. */
struct Sector {
    uint8_t c = 0, h = 0, r = 1, n = 2;
    std::vector<uint8_t> data;          /* 128 << n bytes, or fewer (padded with 00) */
    bool deleted = false;               /* F8 instead of FB */
    bool bad_id_crc = false;
    bool bad_data_crc = false;
    bool no_dam = false;                /* the ID field only */
};

struct Layout {
    int gap4a = 80, sync = 12, gap1 = 50, gap2 = 22, gap3 = 54;
    bool iam = true;
};

/* MFM cells of a byte stream */
struct Cells {
    std::vector<uint8_t> c;
    int last = 0;
    void byte(uint8_t b) {
        for (int i = 7; i >= 0; i--) {
            int d = (b >> i) & 1;
            c.push_back((!last && !d) ? 1 : 0);
            c.push_back((uint8_t)d);
            last = d;
        }
    }
    void raw(uint16_t pat, int lastbit) {
        for (int i = 15; i >= 0; i--) c.push_back((pat >> i) & 1);
        last = lastbit;
    }
    void a1() { raw(0x4489, 1); }
    void c2() { raw(0x5224, 0); }
    void fill(uint8_t b, int k) { for (int i = 0; i < k; i++) byte(b); }
};

/* FM cells of a byte stream: clock cell, data cell */
struct FmCells {
    std::vector<uint8_t> c;
    void byte(uint8_t b, uint8_t clk = 0xff) {
        for (int i = 7; i >= 0; i--) {
            c.push_back((clk >> i) & 1);
            c.push_back((b >> i) & 1);
        }
    }
    void fill(uint8_t b, int k) { for (int i = 0; i < k; i++) byte(b); }
};

static inline Layout fm_layout() {
    Layout L;
    L.gap4a = 40; L.sync = 6; L.gap1 = 26; L.gap2 = 11; L.gap3 = 27;
    return L;
}

static inline size_t sector_bytes(uint8_t n) { return (size_t)128 << (n & 7); }

/* The cells of one track: preamble, sectors, then 4E to `total_cells`. */
static inline std::vector<uint8_t> build_cells(const std::vector<Sector> &secs, const Layout &L,
                                               size_t total_cells) {
    Cells k;
    k.fill(0x4e, L.gap4a);
    if (L.iam) {
        k.fill(0x00, L.sync);
        k.c2(); k.c2(); k.c2();
        k.byte(0xfc);
        k.fill(0x4e, L.gap1);
    }
    for (const Sector &s : secs) {
        k.fill(0x00, L.sync);
        uint8_t id[8] = {0xa1, 0xa1, 0xa1, 0xfe, s.c, s.h, s.r, s.n};
        uint16_t crc = crc16(id, 8);
        if (s.bad_id_crc) crc ^= 0x0101;
        k.a1(); k.a1(); k.a1();
        for (int i = 3; i < 8; i++) k.byte(id[i]);
        k.byte((uint8_t)(crc >> 8)); k.byte((uint8_t)crc);
        k.fill(0x4e, L.gap2);
        k.fill(0x00, L.sync);
        if (!s.no_dam) {
            std::vector<uint8_t> f = {0xa1, 0xa1, 0xa1, (uint8_t)(s.deleted ? 0xf8 : 0xfb)};
            std::vector<uint8_t> d(sector_bytes(s.n), 0);
            for (size_t i = 0; i < d.size() && i < s.data.size(); i++) d[i] = s.data[i];
            f.insert(f.end(), d.begin(), d.end());
            crc = crc16(f.data(), f.size());
            if (s.bad_data_crc) crc ^= 0x8001;
            k.a1(); k.a1(); k.a1();
            for (size_t i = 3; i < f.size(); i++) k.byte(f[i]);
            k.byte((uint8_t)(crc >> 8)); k.byte((uint8_t)crc);
        }
        k.fill(0x4e, L.gap3);
    }
    while (k.c.size() + 16 <= total_cells) k.byte(0x4e);
    k.c.resize(total_cells, 0);
    return k.c;
}

/* The FM cells of one track (Figure 13), FF to `total_cells`. */
static inline std::vector<uint8_t> build_cells_fm(const std::vector<Sector> &secs, const Layout &L,
                                                  size_t total_cells) {
    FmCells k;
    k.fill(0xff, L.gap4a);
    if (L.iam) {
        k.fill(0x00, L.sync);
        k.byte(0xfc, 0xd7);
        k.fill(0xff, L.gap1);
    }
    for (const Sector &s : secs) {
        k.fill(0x00, L.sync);
        uint8_t id[5] = {0xfe, s.c, s.h, s.r, s.n};
        uint16_t crc = crc16(id, 5);
        if (s.bad_id_crc) crc ^= 0x0101;
        k.byte(0xfe, 0xc7);
        for (int i = 1; i < 5; i++) k.byte(id[i]);
        k.byte((uint8_t)(crc >> 8)); k.byte((uint8_t)crc);
        k.fill(0xff, L.gap2);
        k.fill(0x00, L.sync);
        if (!s.no_dam) {
            std::vector<uint8_t> f = {(uint8_t)(s.deleted ? 0xf8 : 0xfb)};
            std::vector<uint8_t> d(sector_bytes(s.n), 0);
            for (size_t i = 0; i < d.size() && i < s.data.size(); i++) d[i] = s.data[i];
            f.insert(f.end(), d.begin(), d.end());
            crc = crc16(f.data(), f.size());
            if (s.bad_data_crc) crc ^= 0x8001;
            k.byte(f[0], 0xc7);
            for (size_t i = 1; i < f.size(); i++) k.byte(f[i]);
            k.byte((uint8_t)(crc >> 8)); k.byte((uint8_t)crc);
        }
        k.fill(0xff, L.gap3);
    }
    while (k.c.size() + 16 <= total_cells) k.byte(0xff);
    k.c.resize(total_cells, 0);
    return k.c;
}

/* Cells to transition times: a one cell is a transition mid-cell, the
 * whole track stretched by `stretch` (a drive turning slow or fast). A
 * jitter of `j` periods moves each transition by -j..+j; an impulse of
 * `imp` moves every `every`th by +-imp instead. Deterministic. */
struct Noise { int jitter = 0; double stretch = 1.0; int imp = 0, every = 0; };
static inline std::vector<uint32_t> cells_to_times(const std::vector<uint8_t> &cells, int half,
                                                   const Noise &nz = Noise()) {
    std::vector<uint32_t> t;
    uint32_t seed = 12345;
    int k = 0;
    for (size_t i = 0; i < cells.size(); i++)
        if (cells[i]) {
            double at = ((double)i * half + half / 2) * nz.stretch;
            int off = 0;
            seed = seed * 1103515245u + 12345u;
            if (nz.jitter) off = (int)((seed >> 16) % (2 * nz.jitter + 1)) - nz.jitter;
            if (nz.every && ++k % nz.every == 0) off = (seed & 0x8000) ? nz.imp : -nz.imp;
            t.push_back((uint32_t)((int64_t)at + off));
        }
    return t;
}

/* A sector read back from transitions. */
struct Found {
    uint8_t c, h, r, n;
    bool id_ok;
    bool has_data = false, deleted = false, data_ok = false;
    std::vector<uint8_t> data;
    uint32_t id_time = 0, dam_time = 0;
};

/* the index address marks (three C2 with a missing clock, then FC) */
static inline int count_iam(const std::vector<uint32_t> &tr, int half) {
    std::vector<uint8_t> cells;
    for (size_t i = 1; i < tr.size(); i++) {
        int k = (int)((tr[i] - tr[i - 1] + half / 2) / half);
        for (int z = 1; z < k && z < 16; z++) cells.push_back(0);
        cells.push_back(1);
    }
    int n = 0;
    for (size_t i = 0; i + 64 <= cells.size(); i++) {
        bool ok = true;
        for (int m = 0; m < 3 && ok; m++) {
            uint16_t p = 0;
            for (int b = 0; b < 16; b++) p = (uint16_t)((p << 1) | cells[i + 16 * m + b]);
            ok = p == 0x5224;
        }
        if (!ok) continue;
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) v = (uint8_t)((v << 1) | cells[i + 48 + 2 * b + 1]);
        if (v == 0xfc) { n++; i += 63; }
    }
    return n;
}

/* Decode a track's transitions (any phase, any small speed error): the
 * intervals rounded to cells, A1 marks found as 4489h. */
static inline std::vector<Found> decode(const std::vector<uint32_t> &tr, int half, uint32_t rev) {
    std::vector<uint8_t> cells;
    std::vector<uint32_t> ctime;
    for (size_t i = 1; i < tr.size(); i++) {
        uint32_t dt = tr[i] - tr[i - 1];
        int k = (int)((dt + half / 2) / half);
        if (k < 1) k = 1;
        if (k > 16) k = 16;     /* a splice or an erased stretch */
        for (int z = 1; z < k; z++) { cells.push_back(0); ctime.push_back(tr[i]); }
        cells.push_back(1);
        ctime.push_back(tr[i]);
    }
    (void)rev;
    std::vector<Found> out;
    size_t n = cells.size();
    auto pat_at = [&](size_t i) {
        uint16_t p = 0;
        for (int b = 0; b < 16; b++) p = (uint16_t)((p << 1) | cells[i + b]);
        return p;
    };
    auto byte_at = [&](size_t i) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) v = (uint8_t)((v << 1) | cells[i + 2 * b + 1]);
        return v;
    };
    size_t i = 0;
    while (i + 64 < n) {
        if (pat_at(i) != 0x4489) { i++; continue; }
        /* a run of A1s */
        int a1 = 0;
        while (i + 16 < n && pat_at(i) == 0x4489) { a1++; i += 16; }
        if (a1 < 3 || i + 16 > n) continue;
        uint8_t mark = byte_at(i);
        i += 16;
        if (mark == 0xfe) {
            if (i + 6 * 16 > n) break;
            uint8_t f[10] = {0xa1, 0xa1, 0xa1, 0xfe};
            for (int b = 0; b < 6; b++) f[4 + b] = byte_at(i + 16 * b);
            Found s{f[4], f[5], f[6], f[7], crc16(f, 10) == 0};
            s.id_time = ctime[i];
            out.push_back(s);
            i += 6 * 16;
        } else if ((mark == 0xfb || mark == 0xf8) && !out.empty() && !out.back().has_data) {
            Found &s = out.back();
            size_t len = sector_bytes(s.n);
            s.dam_time = ctime[i];
            if (i + (len + 2) * 16 > n) break;
            std::vector<uint8_t> f = {0xa1, 0xa1, 0xa1, mark};
            for (size_t b = 0; b < len + 2; b++) f.push_back(byte_at(i + 16 * b));
            s.has_data = true;
            s.deleted = mark == 0xf8;
            s.data_ok = crc16(f.data(), f.size()) == 0;
            s.data.assign(f.begin() + 4, f.begin() + 4 + (long)len);
            i += (len + 2) * 16;
        }
    }
    return out;
}

/* The FM cells of a track's transitions (`half` is the MFM cell length
 * of the DSR's rate; an FM cell is twice it). */
static inline std::vector<uint8_t> fm_cells_of(const std::vector<uint32_t> &tr, int half,
                                               std::vector<uint32_t> *ctime = nullptr) {
    std::vector<uint8_t> cells;
    int cell = 2 * half;
    for (size_t i = 1; i < tr.size(); i++) {
        uint32_t dt = tr[i] - tr[i - 1];
        int k = (int)((dt + cell / 2) / cell);
        if (k < 1) k = 1;
        if (k > 16) k = 16;
        for (int z = 1; z < k; z++) { cells.push_back(0); if (ctime) ctime->push_back(tr[i]); }
        cells.push_back(1);
        if (ctime) ctime->push_back(tr[i]);
    }
    return cells;
}

static inline bool fm_mark_pat(uint16_t p, uint8_t *byte) {
    switch (p) {
    case 0xf57e: *byte = 0xfe; return true;
    case 0xf56f: *byte = 0xfb; return true;
    case 0xf56a: *byte = 0xf8; return true;
    case 0xf77a: *byte = 0xfc; return true;
    }
    return false;
}

/* the FM index address marks (FC with clock D7) */
static inline int count_iam_fm(const std::vector<uint32_t> &tr, int half) {
    std::vector<uint8_t> cells = fm_cells_of(tr, half);
    int n = 0;
    for (size_t i = 0; i + 16 <= cells.size(); i++) {
        uint16_t p = 0;
        for (int b = 0; b < 16; b++) p = (uint16_t)((p << 1) | cells[i + b]);
        if (p == 0xf77a) { n++; i += 15; }
    }
    return n;
}

/* Decode an FM track the way decode() does an MFM one. */
static inline std::vector<Found> decode_fm(const std::vector<uint32_t> &tr, int half, uint32_t rev) {
    std::vector<uint32_t> ctime;
    std::vector<uint8_t> cells = fm_cells_of(tr, half, &ctime);
    (void)rev;
    std::vector<Found> out;
    size_t n = cells.size();
    auto pat_at = [&](size_t i) {
        uint16_t p = 0;
        for (int b = 0; b < 16; b++) p = (uint16_t)((p << 1) | cells[i + b]);
        return p;
    };
    auto byte_at = [&](size_t i) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) v = (uint8_t)((v << 1) | cells[i + 2 * b + 1]);
        return v;
    };
    size_t i = 0;
    while (i + 64 < n) {
        uint8_t mark;
        if (!fm_mark_pat(pat_at(i), &mark)) { i++; continue; }
        i += 16;
        if (mark == 0xfe) {
            if (i + 6 * 16 > n) break;
            uint8_t f[7] = {0xfe};
            for (int b = 0; b < 6; b++) f[1 + b] = byte_at(i + 16 * b);
            Found s{f[1], f[2], f[3], f[4], crc16(f, 7) == 0};
            s.id_time = ctime[i];
            out.push_back(s);
            i += 6 * 16;
        } else if ((mark == 0xfb || mark == 0xf8) && !out.empty() && !out.back().has_data) {
            Found &s = out.back();
            size_t len = sector_bytes(s.n);
            s.dam_time = ctime[i];
            if (i + (len + 2) * 16 > n) break;
            std::vector<uint8_t> f = {mark};
            for (size_t b = 0; b < len + 2; b++) f.push_back(byte_at(i + 16 * b));
            s.has_data = true;
            s.deleted = mark == 0xf8;
            s.data_ok = crc16(f.data(), f.size()) == 0;
            s.data.assign(f.begin() + 1, f.begin() + 1 + (long)len);
            i += (len + 2) * 16;
        }
    }
    return out;
}

/* One drive. */
struct Drive {
    int half = 48;                      /* cell length the tracks were built for */
    uint32_t rev = 4800000;             /* periods per revolution (300 rpm) */
    uint32_t idx_len = 2400;            /* index pulse (100 us) */
    int ncyl = 80;
    int cyl = 0;
    bool wp = false, ready = true;
    std::map<int, std::vector<uint32_t>> tracks;   /* key cyl * 2 + head */

    /* outputs */
    bool idx = false, trk0 = true, rddata = false;

    /* the host's hook: a track is about to be needed, or was written */
    void (*need)(void *op, Drive &d, int cyl, int head) = nullptr;
    void (*wrote)(void *op, Drive &d, int cyl, int head) = nullptr;
    void *op = nullptr;

    uint64_t t = 0;
    int head = 0, key = -1;
    size_t ptr = 0;
    int rd_left = 0;
    bool p_stp = false, p_we = false, p_wd = false;
    uint32_t w_start = 0;
    uint64_t w_t0 = 0;
    std::vector<uint32_t> wbuf;
    long steps = 0;

    std::vector<uint32_t> &track(int c, int h) {
        int k = c * 2 + h;
        if (!tracks.count(k) && need) need(op, *this, c, h);
        return tracks[k];
    }
    void set_track(int c, int h, const std::vector<uint8_t> &cells, const Noise &nz = Noise()) {
        tracks[c * 2 + h] = cells_to_times(cells, half, nz);
        key = -1;
    }
    void build(int c, int h, const std::vector<Sector> &secs, const Layout &L = Layout(),
               const Noise &nz = Noise()) {
        size_t cells = (size_t)((double)rev / nz.stretch / half);
        set_track(c, h, build_cells(secs, L, cells), nz);
    }
    /* an FM track: cells twice as long as the MFM cell `half` */
    void build_fm(int c, int h, const std::vector<Sector> &secs, const Layout &L = fm_layout(),
                  const Noise &nz = Noise()) {
        size_t cells = (size_t)((double)rev / nz.stretch / (2 * half));
        tracks[c * 2 + h] = cells_to_times(build_cells_fm(secs, L, cells), 2 * half, nz);
        key = -1;
    }
    void resync(uint32_t ph) {
        std::vector<uint32_t> &tr = track(cyl, head);
        ptr = (size_t)(std::lower_bound(tr.begin(), tr.end(), ph) - tr.begin());
        key = cyl * 2 + head;
    }

    /* one oscillator period; `sel` = this drive is selected */
    void tick(bool sel, int hd, bool stp, bool dirin, bool we, bool wd) {
        uint32_t ph = (uint32_t)(t % rev);
        idx = ph < idx_len;
        if (sel && stp && !p_stp) {
            steps++;
            cyl += dirin ? 1 : -1;
            if (cyl < 0) cyl = 0;
            if (cyl >= ncyl) cyl = ncyl - 1;
        }
        p_stp = sel && stp;
        trk0 = cyl == 0;
        head = hd;
        if (key != cyl * 2 + head || ph == 0) resync(ph);

        /* writing */
        bool wr = sel && we;
        if (wr && !p_we) { w_start = ph; w_t0 = t; wbuf.clear(); }
        if (wr && wd && !p_wd) wbuf.push_back(ph);
        if (!wr && p_we) { splice(); resync(ph); }
        p_we = wr;
        p_wd = wr && wd;

        /* reading */
        rddata = false;
        if (rd_left > 0) { rd_left--; rddata = true; }
        std::vector<uint32_t> &tr = tracks[key];
        while (ptr < tr.size() && tr[ptr] <= ph) {
            if (tr[ptr] == ph && sel && !wr) { rddata = true; rd_left = 1; }
            ptr++;
        }
        t++;
    }

    /* replace the arc written with what was written */
    void splice() {
        std::vector<uint32_t> &tr = tracks[cyl * 2 + head];
        uint64_t len = t - w_t0;
        std::vector<uint32_t> keep;
        for (uint32_t x : tr) {
            uint32_t rel = (x + rev - w_start) % rev;
            if (len < rev && rel >= len) keep.push_back(x);
        }
        for (uint32_t x : wbuf) keep.push_back(x);
        std::sort(keep.begin(), keep.end());
        tr = keep;
        if (wrote) wrote(op, *this, cyl, head);
    }
};

}  // namespace i82072drv

#endif
