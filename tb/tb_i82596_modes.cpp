// tb_i82596_modes.cpp - the 82596 core's 82586 mode and 32-bit segmented
// mode, checked against the data sheet, with the linear mode run through
// the SAME checks as the control.
//
//     make check-i82596_modes
//
// SYSBUS M1:M0 (fig. 15, p. 25) select the mode: 00 the 82586's, 01 the
// 32-bit segmented, 10 linear. The same commands run in each mode, in
// both byte orders, through one description of where the mode keeps
// things (the layout helpers below, written from the data sheet's
// figures: 15-20 SCP, ISCP and SCB, 21-33 the command blocks, 34-35 the
// dump areas, 31 TBD, 40-43 RFD and RBD). tb_i82596.cpp is the linear
// mode's own bench and is not touched by this one; the linear runs here
// show that the layout description itself is right.
//
// What is expected comes from the 82596DX/SX data sheet (Intel
// 290219-006; page numbers are that document's) and the 82586 reference
// manual (210891-002); a check that rests on neither says UNVERIFIED and
// is listed in doc/i82596.md. The frame check sequence is computed here
// bit by bit, a different formulation from the core's.
//
// The memory map: the segmented modes' structures are all in one 64 KiB
// segment at BASE (a base that is not 64 KiB aligned, so an offset's sum
// carries past the next boundary, and above 24 bits in the 32-bit
// segmented mode); the data buffers are outside it (linear addresses);
// in the 82586 mode every address written is given garbage in A31-A24,
// which "are considered to be zero" (pp. 26, 47), and the data must land
// at the masked address.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi82596.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

static Vi82596 *top;
static int fails, checks;
static uint64_t cyc;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, uint64_t got, uint64_t want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %llx want %llx\n", w, (unsigned long long)got,
                  (unsigned long long)want); fails++; }
}

static const int DIV = 2;     // model clocks per 82596 CLK
static const int TXP = 10;    // model clocks per TxC period (and RxC)

// ---- memory (lanes as the LE/BE pin selects, p. 12) ------------------------
static std::unordered_map<uint32_t, uint8_t> mem;
static bool LE = true;
static int lat = 1, lat_left = -1;
static int n_acc, n_badbe;

static uint8_t rd8(uint32_t a) { auto i = mem.find(a); return i == mem.end() ? 0 : i->second; }
static void wr8(uint32_t a, uint8_t v) { mem[a] = v; }
static uint16_t rd16(uint32_t a) {
    return LE ? (rd8(a) | rd8(a + 1) << 8) : (rd8(a) << 8 | rd8(a + 1));
}
static void wr16(uint32_t a, uint16_t v) {
    if (LE) { wr8(a, v); wr8(a + 1, v >> 8); }
    else { wr8(a, v >> 8); wr8(a + 1, v); }
}
// two 16-bit entities, the low word at the lower address (p. 29)
static uint32_t rdw2(uint32_t a) { return rd16(a) | (uint32_t)rd16(a + 2) << 16; }
static void wrw2(uint32_t a, uint32_t v) { wr16(a, v); wr16(a + 2, v >> 16); }
static void fill(uint32_t a, int n, uint8_t v) { for (int i = 0; i < n; i++) wr8(a + i, v); }
static int lane_of(int k) { return LE ? k : 3 - k; }

static void mem_service() {
    top->mem_ack = 0;
    top->mem_err = 0;
    if (!top->mem_req) { lat_left = -1; return; }
    if (lat_left < 0) lat_left = lat;
    if (lat_left > 0) { lat_left--; return; }
    uint32_t a = top->mem_addr;
    if (top->mem_be == 0) n_badbe++;
    n_acc++;
    if (top->mem_we) {
        for (int k = 0; k < 4; k++)
            if (top->mem_be >> lane_of(k) & 1)
                wr8(a + k, top->mem_wdata >> (8 * lane_of(k)));
    } else {
        uint32_t d = 0;
        for (int k = 0; k < 4; k++) d |= (uint32_t)rd8(a + k) << (8 * lane_of(k));
        top->mem_rdata = d;
    }
    top->mem_ack = 1;
    lat_left = -1;
}

// ---- the wire ------------------------------------------------------------
static bool echo = true, cts = true, ext_crs = false;
static std::vector<std::vector<int>> attempts;   // TxD bits per RTS assertion
static bool rts_prev = true;
static std::vector<std::vector<int>> rxq;
static size_t rx_pos;
static int rx_state;              // 0 idle, 1 sending
static int rx_gap = 0;

static void wire_comb() {
    int ph = cyc % TXP;
    top->txc = ph < TXP / 2;
    top->rxc = ph < TXP / 2;
    bool sending = !top->rts_n;
    bool crs = ext_crs || (echo && sending) || rx_state == 1;
    top->crs_n = !crs;
    top->cts_n = !cts;
    top->cdt_n = 1;
}
static void wire_clock() {
    int ph = cyc % TXP;
    bool rts = !top->rts_n;
    if (rts && rts_prev) attempts.push_back({});
    rts_prev = !rts;
    if (ph == 0) {
        if (rts && !attempts.empty()) attempts.back().push_back(top->txd);
        if (rx_state == 0 && !rxq.empty()) {
            if (rx_gap > 0) rx_gap--;
            else { rx_state = 1; rx_pos = 0; }
        }
        if (rx_state == 1) {
            if (rx_pos < rxq.front().size()) top->rxd = rxq.front()[rx_pos++];
            else { rx_state = 0; top->rxd = 1; rxq.erase(rxq.begin()); rx_gap = 120; }
        }
    }
}
static void step() {
    top->clk_en = (cyc % DIV) == 0;
    wire_comb();
    mem_service();
    wire_clock();
    wire_comb();
    top->eval();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->port_wr = 0;
    cyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) step(); }
static bool run_until(std::function<bool()> f, int max) {
    for (int i = 0; i < max; i++) { if (f()) return true; step(); }
    return f();
}

// ---- the CRC, computed independently (as tb_i82596.cpp) -------------------
static uint32_t crc_be(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffff;
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++) {
            int in = (p[i] >> b) & 1;
            int top_ = c >> 31;
            c <<= 1;
            if (top_ ^ in) c ^= 0x04C11DB7;
        }
    return c;
}
static std::vector<uint8_t> fcs(const std::vector<uint8_t> &f) {
    uint32_t c = ~crc_be(f.data(), f.size());
    std::vector<uint8_t> out(4, 0);
    for (int j = 0; j < 32; j++)
        if (c >> (31 - j) & 1) out[j / 8] |= 1 << (j % 8);
    return out;
}
// the multicast hash index. UNVERIFIED (doc/i82596.md): the same six bits
// as the linear bench; the modes do not change it, so here it only has to
// agree with the core's
static int hash_of(const uint8_t *a, int n) { return (crc_be(a, n) >> 2) & 0x3f; }

static std::vector<int> bits_of(const std::vector<uint8_t> &b) {
    std::vector<int> v;
    for (uint8_t x : b) for (int i = 0; i < 8; i++) v.push_back(x >> i & 1);
    return v;
}
static void rx_frame(const std::vector<uint8_t> &f, bool good_fcs = true, int extra_bits = 0) {
    std::vector<uint8_t> w(7, 0x55);
    w.push_back(0xD5);
    w.insert(w.end(), f.begin(), f.end());
    auto c = fcs(f);
    if (!good_fcs) c[0] ^= 0x01;
    w.insert(w.end(), c.begin(), c.end());
    auto b = bits_of(w);
    for (int i = 0; i < extra_bits; i++) b.push_back(i & 1);
    rxq.push_back(b);
}
static void rx_drain(int max = 400000) {
    run_until([] { return rxq.empty() && rx_state == 0; }, max);
    run(400);
}
struct TxFrame { int pre_bits; std::vector<uint8_t> bytes; int tail_bits; bool sfd; };
static TxFrame decode(const std::vector<int> &b) {
    TxFrame t{0, {}, 0, false};
    size_t z = 0;
    while (z < b.size() && b[z] == 1) z++;
    size_t lead = z > 0 ? z - 1 : 0;
    size_t i = z;
    for (; i < b.size(); i++)
        if (i >= 2 && b[i] == 1 && b[i - 1] == 1 && b[i - 2] == 0) { t.sfd = true; i++; break; }
    t.pre_bits = (int)(i - lead);
    for (; i + 8 <= b.size(); i += 8) {
        uint8_t x = 0;
        for (int k = 0; k < 8; k++) x |= b[i + k] << k;
        t.bytes.push_back(x);
    }
    t.tail_bits = (int)(b.size() - i);
    return t;
}

// ---- the CPU's side ------------------------------------------------------
static void port(uint32_t v) {
    // two strobes: the even word of the bus, then the odd word (p. 27)
    uint32_t d = LE ? v : (v << 16 | v >> 16);
    for (int i = 0; i < 2; i++) {
        top->port_wr = 1; top->port_d = d;
        step();
        run(4);
    }
}
static void ca() {
    top->ca = 1; run(2 * DIV);
    top->ca = 0; run(2 * DIV);
}
static void hw_reset() {
    top->rst = 1; run(12);
    top->rst = 0; run(8);
}

// ===========================================================================
// THE LAYOUT: where each mode keeps things
// ===========================================================================
enum { M86 = 0, MSEG = 1, MLIN = 2 };
static int MODE;
static bool seg() { return MODE != MLIN; }
static bool m86() { return MODE == M86; }
static bool lin() { return MODE == MLIN; }
static const char *mode_name() { return MODE == M86 ? "82586" : MODE == MSEG ? "32-bit segmented" : "linear"; }

static const uint32_t NONE = 0xffffffff;
static uint32_t BASE;                 // the SCB's base (linear: just an address)
static uint32_t SCP, ISCP, SCB, CBL, RFA, RBDS, BUFS, RBUF, DUMPA;

static void layout(int mode) {
    MODE = mode;
    BASE = mode == MSEG ? 0x1234F000u : 0x0005F000u;
    SCP = 0x00010010; ISCP = 0x00010100;
    SCB = BASE + 0x200; CBL = BASE + 0x1000; RFA = BASE + 0x4000; RBDS = BASE + 0x6000;
    DUMPA = BASE + 0x800;
    BUFS = BASE + 0x20000; RBUF = BASE + 0x28000;     // linear addresses, outside the segment
}

// a pointer in a structure: a 16-bit offset from BASE in the segmented
// modes (FFFFh = none), a 32-bit linear address otherwise (FFFFFFFFh = none)
static void put_ptr(uint32_t a, uint32_t v) {
    if (seg()) wr16(a, v == NONE ? 0xFFFF : (uint16_t)(v - BASE));
    else wrw2(a, v);
}
// a buffer address: 32 bits, or 24 in the 82586 mode (garbage in A31-A24)
static void put_buf(uint32_t a, uint32_t v) { wrw2(a, m86() ? (v | 0xAB000000u) : v); }

// status, command, link (fig. 21); the word at +6 is the command's own
static void cb(uint32_t a, uint16_t cmd, uint32_t link) {
    wr16(a, 0);
    wr16(a + 2, cmd);
    put_ptr(a + 4, link);
}
static uint32_t P_OFS() { return seg() ? 6 : 8; }     // IA, Configure bytes
enum { CX = 0x8000, FR = 0x4000, CNA = 0x2000, RNR = 0x1000 };
enum { EL = 0x8000, SUS = 0x4000, INTR = 0x2000, SF = 0x0008 };

static uint16_t scb_status() { return rd16(SCB); }
static uint16_t scb_cmd() { return rd16(SCB + 2); }
static int cus_of(uint16_t s) { return s >> 8 & 7; }
static int rus_of(uint16_t s) { return s >> 4 & 15; }
// the statistical counters (figs. 18-20): the 82586's are four words at
// +8, the others 32 bits at +8 (segmented) or +12 (linear)
static uint32_t counter(int k) {
    if (m86()) return k < 4 ? rd16(SCB + 8 + 2 * k) : 0;
    return rdw2(SCB + (seg() ? 8 : 12) + 4 * k);
}
static void zero_counters() { fill(SCB + 8, 32, 0); }

// SCP, ISCP and SCB as figures 15-17 draw them
static void build_init(uint32_t scp, uint8_t sysbus) {
    fill(scp, 12, 0);
    wr16(scp + 2, sysbus);                                 // SYSBUS: odd word, low byte
    wrw2(scp + 8, m86() ? (ISCP | 0xAB000000u) : ISCP);    // ISCP address (24 bits in the 82586 mode)
    wr16(ISCP, 0x0001);                                    // BUSY
    wr8(ISCP + (LE ? 1 : 0), 0x5A);                        // the BUSY word's other byte
    if (seg()) {
        wr16(ISCP + 2, (uint16_t)(SCB - BASE));            // SCB OFFSET
        wrw2(ISCP + 4, m86() ? (BASE | 0xAB000000u) : BASE);   // SCB BASE
    } else {
        wrw2(ISCP + 4, SCB);                               // SCB ABSOLUTE ADDRESS
    }
    fill(SCB, 40, 0);
}
static uint8_t sysbus_of(int mode) { return 0x40 | (mode << 1); }    // bit 6 = 1, M1:M0 (fig. 15)
static bool init_done() { return rd16(ISCP) == 0x5A00 && top->irq; }
static bool init_chip() {
    build_init(SCP, sysbus_of(MODE));
    port(SCP | 2);
    ca();
    return run_until(init_done, 20000);
}
static bool scb_command(uint16_t cmd, uint32_t cbl = 0, uint32_t rfa = 0) {
    wr16(SCB + 2, cmd);
    if (cbl) put_ptr(SCB + 4, cbl);
    if (rfa) { if (seg()) put_ptr(SCB + 6, rfa); else wrw2(SCB + 8, rfa); }
    ca();
    return run_until([] { return scb_cmd() == 0; }, 20000);
}
static void ack_all() {
    scb_command(scb_status() & 0xf000);
    run(50);
}
static bool wait_cu_idle(int max = 400000) {
    return run_until([] { return top->cus == 0; }, max) && (run(200), true);
}
static bool run_list(uint32_t first) { return scb_command(0x0100, first) && wait_cu_idle(); }
static void ru_start(uint32_t rfa) { scb_command(0x0010, 0, rfa); run(100); }
static void clear_wire() { attempts.clear(); }
static bool tx_once(uint32_t a) { clear_wire(); return scb_command(0x0100, a) && wait_cu_idle(2000000); }

// ---- command blocks, per mode --------------------------------------------
static std::vector<uint8_t> cfg_default() {
    return {0x0E, 0xC8, 0x40, 0x26, 0x00, 0x60, 0x00, 0xF2, 0x00, 0x00, 0x40, 0xFF, 0x00, 0x3F};
}
static void cb_config(uint32_t a, const std::vector<uint8_t> &c, uint16_t flags, uint32_t link) {
    cb(a, flags | 2, link);
    for (size_t i = 0; i < c.size(); i++) wr8(a + P_OFS() + i, c[i]);     // figs. 23-25
}
static void cb_ia(uint32_t a, const uint8_t *ia, int n, uint16_t flags, uint32_t link) {
    cb(a, flags | 1, link);
    for (int i = 0; i < n; i++) wr8(a + P_OFS() + i, ia[i]);              // fig. 22
}
// MC Setup (figs. 26, 27): the count at +6 (segmented) or +8, the list after it
static void cb_mc(uint32_t a, const std::vector<uint8_t> &list, int count, uint16_t flags, uint32_t link) {
    cb(a, flags | 3, link);
    wr16(a + P_OFS(), count);
    for (size_t i = 0; i < list.size(); i++) wr8(a + P_OFS() + 2 + i, list[i]);
}
static void cb_dump(uint32_t a, uint32_t buf, uint16_t flags, uint32_t link) {
    cb(a, flags | 6, link);
    if (seg()) put_ptr(a + 6, buf); else wrw2(a + 8, buf);                // fig. 33
}
static uint32_t tdr_result(uint32_t a) { return rd16(a + (seg() ? 6 : 8)); }

static const uint8_t MYIA[6] = {0x02, 0x60, 0x8c, 0x12, 0x34, 0x56};
static const uint8_t PEER[6] = {0x08, 0x00, 0x3e, 0xaa, 0xbb, 0xcc};
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

// bring the chip up: init, Configure (cfg), IA Setup
static bool bring_up(const std::vector<uint8_t> &cfg) {
    hw_reset();
    if (!init_chip()) return false;
    ack_all();
    cb_config(CBL, cfg, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, EL, NONE);
    bool ok = run_list(CBL);
    ack_all();
    zero_counters();
    return ok;
}

static std::vector<uint8_t> payload(int n, uint8_t seed) {
    std::vector<uint8_t> v;
    for (int i = 0; i < n; i++) v.push_back((uint8_t)(seed + 7 * i));
    return v;
}
// a frame as received: destination, source, length, data
static std::vector<uint8_t> frame(const uint8_t *da, int n, uint8_t seed) {
    std::vector<uint8_t> f(da, da + 6);
    f.insert(f.end(), PEER, PEER + 6);
    f.push_back(n >> 8); f.push_back(n & 0xff);
    auto d = payload(n, seed);
    f.insert(f.end(), d.begin(), d.end());
    return f;
}
static bool mem_eq(uint32_t a, const std::vector<uint8_t> &v) {
    for (size_t i = 0; i < v.size(); i++) if (rd8(a + i) != v[i]) return false;
    return true;
}
static std::vector<uint8_t> sub(const std::vector<uint8_t> &v, size_t a, size_t n) {
    return std::vector<uint8_t>(v.begin() + a, v.begin() + a + n);
}

// ---- transmit: TCB, TBDs ---------------------------------------------------
// a TBD (fig. 31): EOF and size, next, buffer; its bytes go to the buffer
static void tbd(uint32_t a, const std::vector<uint8_t> &data, bool eof, uint32_t next, uint32_t buf) {
    wr16(a, (eof ? 0x8000 : 0) | data.size());
    if (lin()) { wr16(a + 2, 0); wrw2(a + 4, next); put_buf(a + 8, buf); }
    else { put_ptr(a + 2, next); put_buf(a + 4, buf); }
    for (size_t k = 0; k < data.size(); k++) wr8(buf + k, data[k]);        // the masked address
}
// a flexible transmit block. tcb: the bytes kept in the block (the 82586
// mode's is always the eight of the destination address and length field;
// another size is padded with bytes that must not be sent)
static void cb_tx(uint32_t a, std::vector<uint8_t> tcb, uint32_t first_tbd, uint16_t flags, uint32_t link) {
    if (m86()) {
        while (tcb.size() < 8) tcb.push_back(0xEE);
        cb(a, flags | 4, link);
        put_ptr(a + 6, first_tbd);
        for (int i = 0; i < 8; i++) wr8(a + 8 + i, tcb[i]);                 // fig. 28
    } else if (seg()) {
        cb(a, flags | 4 | SF, link);
        put_ptr(a + 6, first_tbd);
        wr16(a + 8, tcb.size()); wr16(a + 10, 0);                           // fig. 29
        for (size_t i = 0; i < tcb.size(); i++) wr8(a + 12 + i, tcb[i]);
    } else {
        cb(a, flags | 4 | SF, link);
        wrw2(a + 8, first_tbd);
        wr16(a + 12, tcb.size()); wr16(a + 14, 0);                          // fig. 30
        for (size_t i = 0; i < tcb.size(); i++) wr8(a + 16 + i, tcb[i]);
    }
}
// the simplified structure (segmented and linear only): all in the TCB
static void cb_tx_simple(uint32_t a, const std::vector<uint8_t> &bytes, uint16_t flags, uint32_t link) {
    cb(a, flags | 4, link);
    if (seg()) {
        put_ptr(a + 6, NONE);
        wr16(a + 8, 0x8000 | bytes.size()); wr16(a + 10, 0);
        for (size_t i = 0; i < bytes.size(); i++) wr8(a + 12 + i, bytes[i]);
    } else {
        wrw2(a + 8, NONE);
        wr16(a + 12, 0x8000 | bytes.size()); wr16(a + 14, 0);
        for (size_t i = 0; i < bytes.size(); i++) wr8(a + 16 + i, bytes[i]);
    }
}
// a frame with source insertion: the destination and length field in the
// block, the data in the block (simplified) or one TBD (the 82586 mode's
// only form); the wire carries dest, our address, length, data, FCS
static void cb_send(uint32_t a, const uint8_t *da, const std::vector<uint8_t> &data, uint16_t flags) {
    std::vector<uint8_t> hdr(da, da + 6);
    hdr.push_back(data.size() >> 8); hdr.push_back(data.size() & 0xff);
    if (m86()) {
        tbd(a + 0x400, data, true, NONE, BUFS);
        cb_tx(a, hdr, a + 0x400, flags, NONE);
    } else {
        auto all = hdr; all.insert(all.end(), data.begin(), data.end());
        cb_tx_simple(a, all, flags, NONE);
    }
}
static std::vector<uint8_t> wire_frame(const uint8_t *da, const std::vector<uint8_t> &data) {
    std::vector<uint8_t> w(da, da + 6);
    w.insert(w.end(), MYIA, MYIA + 6);
    w.push_back(data.size() >> 8); w.push_back(data.size() & 0xff);
    w.insert(w.end(), data.begin(), data.end());
    auto f = fcs(w);
    w.insert(w.end(), f.begin(), f.end());
    return w;
}

// ---- receive: RFD, RBD -----------------------------------------------------
// an RFD (figs. 40-42). size: the bytes kept in the RFD (segmented and
// linear); the 82586 mode's RFD keeps the address and length fields.
static uint32_t rfd_data(uint32_t a) { return a + (m86() ? 8 : seg() ? 12 : 16); }
static void rfd(uint32_t a, uint16_t size, uint16_t cmd, uint32_t link, uint32_t rbd_ = NONE) {
    if (m86()) cmd &= ~SF;      // the 82586 RFD has no SF bit: always buffers (fig. 40)
    wr16(a, 0);
    wr16(a + 2, cmd);
    put_ptr(a + 4, link);
    if (lin()) { wrw2(a + 8, rbd_); wr16(a + 12, 0); wr16(a + 14, size); }
    else { put_ptr(a + 6, rbd_); if (seg()) { wr16(a + 8, 0); wr16(a + 10, size); } }
    fill(rfd_data(a), 64, 0);
}
static uint32_t rfd_count(uint32_t a) { return rd16(a + (seg() ? 8 : 12)); }
static uint32_t rfd_rbd(uint32_t a) {
    if (lin()) return rdw2(a + 8);
    uint16_t o = rd16(a + 6);
    return o == 0xFFFF ? NONE : BASE + o;
}
// an RBD (fig. 43): count, next, buffer, EL P SIZE
static uint32_t RBD_SZ() { return seg() ? 8 : 12; }
static void rbd(uint32_t a, uint16_t size, bool el, uint32_t next, uint32_t buf) {
    wr16(a, 0);
    if (lin()) { wr16(a + 2, 0); wrw2(a + 4, next); put_buf(a + 8, buf); }
    else { put_ptr(a + 2, next); put_buf(a + 4, buf); }
    wr16(a + RBD_SZ(), (el ? 0x8000 : 0) | size);
    wr16(a + RBD_SZ() + 2, 0);
}
// a big buffer and an unused EL one behind it: a frame that ends in an
// EL buffer counts as out of buffer space in this model, so give it room
static void rbd_pair(uint32_t a) {
    rbd(a, 1500, false, a + 0x20, RBUF);
    rbd(a + 0x20, 1500, true, NONE, RBUF + 0x800);
}

// ===========================================================================
// PORT, Channel Attention and initialisation (pp. 24-27, figs. 15-17)
// ===========================================================================
static void test_init() {
    printf(" init\n");
    hw_reset();
    ck("INT low after reset", !top->irq);
    build_init(SCP, sysbus_of(MODE));
    port(SCP | 2);
    ckv("PORT alone starts nothing", n_acc, 0);
    ca();
    ck("first CA after reset initialises from the PORT's SCP", run_until(init_done, 20000));
    ckv("BUSY cleared, the BUSY word's other byte not modified (p. 26)", rd16(ISCP), 0x5A00);
    ckv("SCB status (at base + offset in the segmented modes): CX and CNA, CU and RU idle (p. 27)",
        scb_status(), 0xA000);
    ckv("SCB command word cleared", scb_cmd(), 0);
    ck("INT asserted", top->irq);
    ckv("SYSBUS taken: M1:M0 (fig. 15)", top->sysbus & 0x46, 0x40 | (MODE << 1));
    ckv("no access with no byte enabled", n_badbe, 0);
    ck("ACK accepted", scb_command(CX | CNA));
    run(50);
    ckv("ACK clears CX and CNA", scb_status() & 0xf000, 0);
    ck("INT drops", !top->irq);

    // the default SCP at 00FFFFF4h when no PORT came first
    hw_reset();
    build_init(0x00FFFFF4, sysbus_of(MODE));
    ca();
    ck("default SCP at 00FFFFF4h", run_until(init_done, 20000));
    ack_all();

    // SYSBUS bit 7 is the linear mode's (p. 29): in the others pointers stay
    // two words whatever it says. The structures here are built as two words.
    hw_reset();
    build_init(SCP, sysbus_of(MODE) | 0x80);
    port(SCP | 2);
    ca();
    bool ok = run_until(init_done, 20000);
    ckv("SYSBUS bit 7 reported", top->sysbus >> 7, 1);
    if (!lin()) {
        ck("SYSBUS bit 7 with pointers as two words: initialised", ok);
        ack_all();
        cb(CBL, EL | INTR, NONE);
        ck("... and a command block at an offset runs", run_list(CBL));
        ckv("... NOP C, OK", rd16(CBL), 0xA000);
    }
}

// ===========================================================================
// The command unit: NOP, EL S I, CU control (pp. 29, 32, 35-36)
// ===========================================================================
static void test_cu() {
    printf(" command unit\n");
    hw_reset();
    init_chip();
    ack_all();
    // three NOPs linked by offset (segmented) or address; the middle one has I; the last EL
    cb(CBL, 0, CBL + 0x20);
    cb(CBL + 0x20, INTR, CBL + 0x40);
    cb(CBL + 0x40, EL, NONE);
    ck("CU Start (CBL offset or address at SCB+4) accepted", scb_command(0x0100, CBL));
    ck("the list runs to EL", wait_cu_idle());
    ckv("NOP 1 status C, OK (p. 36)", rd16(CBL), 0xA000);
    ckv("NOP 2 status C, OK", rd16(CBL + 0x20), 0xA000);
    ckv("NOP 3 status C, OK", rd16(CBL + 0x40), 0xA000);
    ckv("CX (an I bit) and CNA set, CU idle", scb_status(), 0xA000);
    ack_all();

    // I clear: no CX
    cb(CBL, EL, NONE);
    scb_command(0x0100, CBL);
    wait_cu_idle();
    ckv("without I, CX stays clear; CNA set", scb_status() & 0xf000, CNA);
    ack_all();

    // S: suspend after the block, then Resume (CUC 2)
    cb(CBL, SUS, CBL + 0x20);
    cb(CBL + 0x20, EL | INTR, NONE);
    scb_command(0x0100, CBL);
    run_until([] { return top->cus == 1; }, 20000);
    run(200);
    ckv("S bit: CU suspended (CUS 1)", cus_of(scb_status()), 1);
    ckv("... the next block not executed", rd16(CBL + 0x20), 0);
    ack_all();
    scb_command(0x0200);
    wait_cu_idle();
    ckv("Resume runs the next block (the link was an offset)", rd16(CBL + 0x20), 0xA000);
    ckv("... CX from its I bit, CNA at EL", scb_status() & 0xf000, CX | CNA);
    ack_all();

    // CU Abort when suspended: idle
    cb(CBL, SUS, CBL + 0x20);
    cb(CBL + 0x20, EL, NONE);
    scb_command(0x0100, CBL);
    run_until([] { return top->cus == 1; }, 20000);
    ack_all();
    scb_command(0x0400);
    run(200);
    ckv("CU Abort while suspended: idle", top->cus, 0);
    ack_all();

    // Diagnose (7): OK, F clear
    cb(CBL, EL | 7, NONE);
    run_list(CBL);
    ckv("Diagnose: C, OK", rd16(CBL), 0xA000);
    ack_all();

    // the bus throttle timers (CUC 5): "not valid in 82586 mode" (p. 32);
    // T-ON and T-OFF are at SCB+32 (segmented) or +36 (linear), and T
    // (status bit 3) shows them loaded (p. 33)
    uint32_t T = seg() ? 32 : 36;
    wr16(SCB + T, 0x0123); wr16(SCB + T + 2, 0x0456);
    scb_command(0x0500);
    ckv(m86() ? "Load timers (CUC 5) in the 82586 mode: no T bit" : "Load timers (CUC 5): T set",
        scb_status() & 0x0008, m86() ? 0 : 8);
    ack_all();
    ckv("the status word's other bits unchanged", scb_status() & 0xf0f7, 0);
}

// ===========================================================================
// Configure, IA Setup, MC Setup, Dump (figs. 22-27, 33-35)
// ===========================================================================
static void test_dump() {
    printf(" configure, IA setup, dump\n");
    auto cfg = cfg_default();
    cfg[0] = 0x0E; cfg[1] = 0xC7; cfg[2] = 0x40; cfg[3] = 0x26; cfg[4] = 0x11; cfg[5] = 0x62;
    cfg[6] = 0x33; cfg[7] = 0xF4; cfg[8] = 0x55; cfg[9] = 0x66; cfg[10] = 0x40;
    cfg[11] = 0xFF; cfg[12] = 0x77; cfg[13] = 0x3F;
    ck("bring up", bring_up(cfg));
    // a transmitted and a received frame for the status words
    cb_send(CBL, PEER, payload(46, 0x10), EL);
    tx_once(CBL);
    ckv("transmit C, OK", rd16(CBL), 0xA000);
    ack_all();
    rfd(RFA, 14, SF, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 14, SF | EL, RFA, NONE);
    rbd_pair(RBDS);
    ru_start(RFA);
    rx_frame(frame(MYIA, 46, 0x20));
    rx_drain();
    ckv("receive C, OK", rd16(RFA), 0xA000);
    ack_all();
    // addresses until the hash register has a bit in each of its four words
    std::vector<uint8_t> mlist;
    uint64_t hash = 0;
    for (int n = 1; n < 200 && (hash >> 0 & 0xffff) * (hash >> 16 & 0xffff) * (hash >> 32 & 0xffff) * (hash >> 48) == 0; n++) {
        uint8_t m[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, (uint8_t)n};
        mlist.insert(mlist.end(), m, m + 6);
        hash |= 1ull << hash_of(m, 6);
    }
    cb_mc(CBL, mlist, mlist.size(), EL, NONE);
    ck("MC Setup", run_list(CBL));
    ckv("MC Setup C, OK", rd16(CBL), 0xA000);
    ack_all();
    uint32_t T = seg() ? 32 : 36;
    wr16(SCB + T, 0x0123); wr16(SCB + T + 2, 0x0456);
    scb_command(0x0500);
    ack_all();

    fill(DUMPA, 0x140, 0xee);
    cb_dump(CBL, DUMPA, EL, NONE);
    ck("Dump runs", run_list(CBL));
    ckv("Dump C, OK", rd16(CBL), 0xA000);
    if (m86()) {
        // figure 34: word n at byte 2n; 170 bytes (p. 49)
        ckv("dump 02h: configure bytes 3, 2", rd16(DUMPA + 0x02), cfg[3] << 8 | cfg[2]);
        ckv("dump 04h: configure bytes 5, 4", rd16(DUMPA + 0x04), cfg[5] << 8 | cfg[4]);
        ckv("dump 06h: configure bytes 7, 6", rd16(DUMPA + 0x06), cfg[7] << 8 | cfg[6]);
        ckv("dump 08h: configure bytes 9, 8", rd16(DUMPA + 0x08), cfg[9] << 8 | cfg[8]);
        ckv("dump 0Ah: configure byte 10", rd16(DUMPA + 0x0A), cfg[10]);
        ckv("dump 0Ch: IA bytes 1, 0", rd16(DUMPA + 0x0C), MYIA[1] << 8 | MYIA[0]);
        ckv("dump 0Eh: IA bytes 3, 2", rd16(DUMPA + 0x0E), MYIA[3] << 8 | MYIA[2]);
        ckv("dump 10h: IA bytes 5, 4", rd16(DUMPA + 0x10), MYIA[5] << 8 | MYIA[4]);
        ckv("dump 12h: last transmit status C, OK", rd16(DUMPA + 0x12), 0xA000);
        ckv("dump 22h: last received status C, OK", rd16(DUMPA + 0x22), 0xA000);
        for (int i = 0; i < 4; i++) {
            char w[64];
            snprintf(w, sizeof w, "dump %02Xh: hash register bytes %d, %d", 0x24 + 2 * i, 2 * i + 1, 2 * i);
            ckv(w, rd16(DUMPA + 0x24 + 2 * i), hash >> (16 * i) & 0xffff);
        }
        ckv("dump 9Ch: throttle timers not loadable in this mode", rd16(DUMPA + 0x9C), 0);
        ckv("dump: the last word, A8h, is written (not user defined: 0)", rd16(DUMPA + 0xA8), 0);
        ckv("dump: 170 bytes, nothing at AAh (p. 49)", rd16(DUMPA + 0xAA), 0xEEEE);
        ckv("dump: nothing after", rd16(DUMPA + 0xAC), 0xEEEE);
        ckv("dump 30h: a word the figure marks not user defined reads 0", rd16(DUMPA + 0x30), 0);
        ckv("dump 00h: the DMA control register word reads 0", rd16(DUMPA), 0);
    } else {
        // figure 35: dwords, 304 bytes
        ckv("dump 00h: configure bytes 5, 4, 3, 2", rdw2(DUMPA), (uint32_t)cfg[5] << 24 | cfg[4] << 16 | cfg[3] << 8 | cfg[2]);
        ckv("dump 04h: configure bytes 9, 8, 7, 6", rdw2(DUMPA + 4), (uint32_t)cfg[9] << 24 | cfg[8] << 16 | cfg[7] << 8 | cfg[6]);
        ckv("dump 08h: configure bytes 13, 12, 11, 10", rdw2(DUMPA + 8), (uint32_t)cfg[13] << 24 | cfg[12] << 16 | cfg[11] << 8 | cfg[10]);
        ckv("dump 0Ch: IA bytes 1, 0 in the odd word", rdw2(DUMPA + 0x0C) >> 16, MYIA[1] << 8 | MYIA[0]);
        ckv("dump 10h: IA bytes 5..2", rdw2(DUMPA + 0x10), (uint32_t)MYIA[5] << 24 | MYIA[4] << 16 | MYIA[3] << 8 | MYIA[2]);
        ckv("dump 14h: last transmit status", rdw2(DUMPA + 0x14) & 0xffff, 0xA000);
        ckv("dump 24h: last received status", rdw2(DUMPA + 0x24) & 0xffff, 0xA000);
        ckv("dump 24h: hash bytes 1, 0", rdw2(DUMPA + 0x24) >> 16, hash & 0xffff);
        ckv("dump 28h: hash bytes 5..2", rdw2(DUMPA + 0x28), hash >> 16 & 0xffffffff);
        ckv("dump 2Ch: hash bytes 7, 6", rdw2(DUMPA + 0x2C) & 0xffff, hash >> 48);
        ckv("dump 114h: the bus throttle timers, T-ON T-OFF (fig. 35)", rdw2(DUMPA + 0x114), 0x04560123);
        ckv("dump 110h: the reserved row reads 0", rdw2(DUMPA + 0x110), 0);
        ckv("dump: 304 bytes, nothing at 130h", rd16(DUMPA + 0x130), 0xEEEE);
    }
    ack_all();
}

// ===========================================================================
// Transmit (pp. 44-47, figs. 28-31)
// ===========================================================================
static void test_tx() {
    printf(" transmit\n");
    auto cfg = cfg_default();
    ck("bring up with the default configuration", bring_up(cfg));
    // the TCB holds the destination address and length field, the TBDs the
    // data; the source address goes in after the destination (p. 46 note 2)
    std::vector<uint8_t> hdr(PEER, PEER + 6);
    hdr.push_back(0x00); hdr.push_back(0x2e);
    std::vector<uint8_t> b1 = payload(17, 0x21), b2 = payload(1, 0x99), b3 = payload(30, 0x50);
    uint32_t T = CBL + 0x400;
    uint32_t bufs[3] = {BUFS + 1, BUFS + 0x103, BUFS + 0x200};
    tbd(T, b1, false, T + 0x10, bufs[0]);
    tbd(T + 0x10, b2, false, T + 0x20, bufs[1]);
    tbd(T + 0x20, b3, true, NONE, bufs[2]);
    cb_tx(CBL, hdr, T, EL | INTR, NONE);
    ck("transmit runs", tx_once(CBL));
    ckv("one attempt", attempts.size(), 1);
    ckv("status C, OK, no collisions (p. 45)", rd16(CBL), 0xA000);
    ckv("CX and CNA", scb_status() & 0xf000, CX | CNA);
    std::vector<uint8_t> data;
    for (auto *b : {&b1, &b2, &b3}) data.insert(data.end(), b->begin(), b->end());
    std::vector<uint8_t> want(PEER, PEER + 6);
    want.insert(want.end(), MYIA, MYIA + 6);
    want.push_back(0x00); want.push_back(0x2e);
    want.insert(want.end(), data.begin(), data.end());
    auto f = fcs(want);
    want.insert(want.end(), f.begin(), f.end());
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ck("SFD found", t.sfd);
        ckv("frame length: DA SA LEN, three TBD buffers, FCS", t.bytes.size(), want.size());
        ck("destination, inserted source, length, the TBD buffers in order, FCS", t.bytes == want);
        ckv("no stray bits after the FCS", t.tail_bits, 0);
    }
    ack_all();

    // no source insertion (byte 3 bit 3): the whole frame is in the buffers
    // and the TCB is not used (p. 46 note 3); the TBD chain, offsets and all
    cfg[3] = 0x2E;
    bring_up(cfg);
    std::vector<uint8_t> raw(PEER, PEER + 6);
    raw.insert(raw.end(), MYIA, MYIA + 6);
    raw.push_back(0x08); raw.push_back(0x00);
    auto d2 = payload(47, 0x40);
    raw.insert(raw.end(), d2.begin(), d2.end());
    tbd(T, sub(raw, 0, 20), false, T + 0x10, bufs[0]);
    tbd(T + 0x10, sub(raw, 20, raw.size() - 20), true, NONE, bufs[2]);
    cb_tx(CBL, {}, T, EL, NONE);
    tx_once(CBL);
    auto rawf = raw; auto rf = fcs(raw); rawf.insert(rawf.end(), rf.begin(), rf.end());
    ck("no source insertion: the buffers' bytes as given (nothing of the TCB), then FCS",
           !attempts.empty() && decode(attempts[0]).bytes == rawf);
    ckv("status OK", rd16(CBL), 0xA000);

    if (!m86()) {
        // the TCB's own bytes first, then the TBDs (p. 46)
        cb_tx(CBL, sub(raw, 0, 14), T + 0x10, EL, NONE);
        tx_once(CBL);
        auto want2 = sub(raw, 0, 14);
        want2.insert(want2.end(), raw.begin() + 20, raw.end());
        auto f2 = fcs(want2); want2.insert(want2.end(), f2.begin(), f2.end());
        ck("TCB COUNT bytes, then the TBD's", !attempts.empty() && decode(attempts[0]).bytes == want2);
        // flexible, TCB COUNT the whole frame, the TBD pointer all ones (p. 45):
        // no TBD is read, the TCB is all there is
        cb_tx(CBL, sub(raw, 0, 20), NONE, EL, NONE);
        tx_once(CBL);
        auto want4 = sub(raw, 0, 20);
        auto f4 = fcs(want4); want4.insert(want4.end(), f4.begin(), f4.end());
        ck("TBD pointer all ones: the TCB's bytes only", !attempts.empty() && decode(attempts[0]).bytes == want4);
        // the simplified structure: all in the TCB, TBD pointer all ones
        cb_tx_simple(CBL, raw, EL, NONE);
        tx_once(CBL);
        ck("simplified: the TCB's bytes, from +12 (segmented) or +16",
           !attempts.empty() && decode(attempts[0]).bytes == rawf);
        // NC (command bit 20): no FCS
        cb_tx_simple(CBL, raw, EL | 0x0010, NONE);
        tx_once(CBL);
        ck("NC: the frame without an FCS", !attempts.empty() && decode(attempts[0]).bytes == raw);
    } else {
        // the 82586 mode: a TBD pointer of FFFFh means no TBD (p. 45): the
        // eight bytes of the TCB are all the frame has besides the source
        cfg[3] = 0x26;
        bring_up(cfg);
        cb_tx(CBL, hdr, NONE, EL, NONE);
        tx_once(CBL);
        std::vector<uint8_t> w3(PEER, PEER + 6);
        w3.insert(w3.end(), MYIA, MYIA + 6);
        w3.push_back(0x00); w3.push_back(0x2e);
        auto f3 = fcs(w3); w3.insert(w3.end(), f3.begin(), f3.end());
        ck("no TBD: destination, inserted source, length, FCS",
           !attempts.empty() && decode(attempts[0]).bytes == w3);
    }
    ack_all();
}

// ===========================================================================
// Receive: RFDs and RBDs (pp. 52-59, figs. 40-43)
// ===========================================================================
static void test_rx() {
    printf(" receive\n");
    auto cfg = cfg_default();
    cfg[0] = 0x8E;                                  // P: mark prefetched RBDs (p. 38)
    ck("bring up", bring_up(cfg));
    // three RFDs, flexible: the address and length fields (14 bytes) in the
    // RFD, the rest in five 32-byte buffers, the last EL
    rfd(RFA, 14, SF, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 14, SF, RFA + 0x200, NONE);
    rfd(RFA + 0x200, 14, SF | EL, RFA, NONE);
    for (int i = 0; i < 5; i++)
        rbd(RBDS + 16 * i, 32, i == 4, i == 4 ? NONE : RBDS + 16 * (i + 1), RBUF + 0x100 * i);
    ru_start(RFA);
    ckv("RU Start (RFA at SCB+6 / SCB+8): RUS Ready (p. 33)", rus_of(scb_status()), 4);
    ack_all();
    auto fa = frame(MYIA, 56, 0x31);                // 70 bytes
    rx_frame(fa);
    rx_drain();
    ckv("RFD 0: C, OK (p. 57)", rd16(RFA), 0xA000);
    ck("the destination, source and length fields in the RFD", mem_eq(rfd_data(RFA), sub(fa, 0, 14)));
    if (!m86()) ckv("actual count: EOF, F, 14 bytes in the RFD", rfd_count(RFA), 0xC000 | 14);
    ckv("RBD 0: F, 32 (p. 59)", rd16(RBDS), 0x4000 | 32);
    ckv("RBD 1: EOF, F, 24", rd16(RBDS + 16), 0xC000 | 24);
    ck("buffer 0 at the (24-bit masked) address", mem_eq(RBUF, sub(fa, 14, 32)));
    ck("buffer 1", mem_eq(RBUF + 0x100, sub(fa, 46, 24)));
    ckv("the next RFD gets the next free RBD (p. 55)", rfd_rbd(RFA + 0x100), RBDS + 32);
    ckv(m86() ? "no P mark in the 82586 mode (p. 38)" : "P marked in the RBDs used (p. 59)",
        rd16(RBDS + RBD_SZ()), (m86() ? 0 : 0x4000) | 32);
    ckv("... never in one not yet used", rd16(RBDS + 16 * 4 + RBD_SZ()), 0x8000 | 32);
    ckv("FR set, RU still ready", scb_status() & 0xf0f0, FR | 0x40);
    ck("INT asserted", top->irq);
    ack_all();

    auto fb = frame(BCAST, 56, 0x41);
    rx_frame(fb);
    rx_drain();
    ckv("RFD 1 (a broadcast): C, OK, bit 1 (not our address)", rd16(RFA + 0x100), 0xA002);
    ckv("RBD 2: F, 32", rd16(RBDS + 32), 0x4000 | 32);
    ckv("RBD 3: EOF, F, 24", rd16(RBDS + 48), 0xC000 | 24);
    ck("its buffers", mem_eq(RBUF + 0x200, sub(fb, 14, 32)) && mem_eq(RBUF + 0x300, sub(fb, 46, 24)));
    ckv("the last RFD gets the last RBD", rfd_rbd(RFA + 0x200), RBDS + 64);
    ack_all();

    // the next frame runs out of buffers: the last (EL) one is too small
    rx_frame(frame(MYIA, 56, 0x51));
    rx_drain();
    ckv("out of buffers mid-frame: reclaimed, RFD untouched", rd16(RFA + 0x200), 0);
    ckv("... RSCERRS (p. 34)", counter(2), 1);
    ckv(m86() ? "... RU: no resources (2: the 82586 has no \"no more RBDs\" state), RNR (p. 33)"
              : "... RU: no resources, no more RBDs (Ah, p. 33), RNR",
        scb_status() & 0x10f0, RNR | (m86() ? 0x20 : 0xA0));
    ack_all();

    // an RFD with no RBD (pointer all ones, p. 57) and a frame that does not
    // fit its SIZE: out of buffers
    bring_up(cfg);
    rfd(RFA, 14, SF | EL, RFA, NONE);
    ru_start(RFA);
    rx_frame(frame(MYIA, 56, 0x55));
    rx_drain();
    ckv("no RBD (pointer all ones): reclaimed, RFD untouched", rd16(RFA), 0);
    ckv("... RSCERRS", counter(2), 1);
    ckv("... RU: no resources (no more RBDs in the segmented and linear modes)",
        scb_status() & 0x10f0, RNR | (m86() ? 0x20 : 0xA0));
    ack_all();

    // errors: counters, at the mode's offsets and widths (figs. 18-20)
    bring_up(cfg);
    rfd(RFA, 14, SF | EL, RFA, RBDS);
    rbd_pair(RBDS);
    ru_start(RFA);
    rx_frame(frame(MYIA, 50, 0x61), false);
    rx_drain();
    ckv("CRC error: reclaimed, nothing written", rd16(RFA), 0);
    ckv("CRCERRS = 1", counter(0), 1);
    rx_frame(frame(MYIA, 50, 0x62), false, 3);
    rx_drain();
    ckv("bad CRC and 3 extra bits: ALNERRS = 1", counter(1), 1);
    ckv("... and not counted as a CRC error", counter(0), 1);
    rx_frame(frame(MYIA, 16, 0x63));                // 30 + FCS: too short
    rx_drain();
    ckv("short frame: not stored", rd16(RFA), 0);
    ckv("... and it touched neither the CRC nor the alignment counter", counter(0) << 8 | counter(1), 0x0101);
    if (m86())
        ckv("the 82586 has four counters and no SHRTFRM: SCB+16 on untouched",
            rdw2(SCB + 16) | rdw2(SCB + 20) | rdw2(SCB + 24) | rdw2(SCB + 28), 0);
    else
        ckv("SHRTFRM = 1", counter(5), 1);
    rx_frame(frame(MYIA, 50, 0x64), true, 5);       // good CRC on the whole bytes
    rx_drain();
    ckv("good CRC with 5 extra bits: a good frame (p. 34)", rd16(RFA), 0xA000);
    ack_all();
    // the RFD had EL: no resources now, and a good frame is a resource error
    rx_frame(frame(MYIA, 50, 0x65));
    rx_drain();
    ckv("a good frame with no resources: RSCERRS = 1", counter(2), 1);

    // Save Bad Frames (byte 2 bit 7, p. 38) and a frame shorter than the
    // RFD's own fields: all ten bytes in the RFD, no buffer in use
    cfg[2] = 0xC0;
    bring_up(cfg);
    rfd(RFA, 14, SF | EL, RFA, RBDS);
    rbd_pair(RBDS);
    ru_start(RFA);
    std::vector<uint8_t> tiny(MYIA, MYIA + 6);
    tiny.push_back(0x11); tiny.push_back(0x22); tiny.push_back(0x33); tiny.push_back(0x44);
    rx_frame(tiny);
    rx_drain();
    ckv("save bad frames: a short frame stored, C, bit 7, not OK", rd16(RFA), 0x8080);
    ck("... its ten bytes from the RFD's data area", mem_eq(rfd_data(RFA), tiny));
    ckv("... the byte after them untouched", rd8(rfd_data(RFA) + 10), 0);
    if (!m86()) ckv("... RFD actual count: EOF, F, 10", rfd_count(RFA), 0xC000 | 10);
    ckv("... no buffer used", rd16(RBDS), 0);
    cfg[2] = 0x40;

    // all in the buffers (Configure byte 3 bit 3 set: in the 82586 mode the
    // address and length fields are not used, p. 58; SIZE 0 elsewhere)
    cfg[3] = 0x2E;
    bring_up(cfg);
    rfd(RFA, 0, SF | EL, RFA, RBDS);
    rbd(RBDS, 40, false, RBDS + 0x20, RBUF);
    rbd(RBDS + 0x20, 40, false, RBDS + 0x40, RBUF + 0x100);
    rbd(RBDS + 0x40, 1500, true, NONE, RBUF + 0x200);
    ru_start(RFA);
    auto fc = frame(MYIA, 50, 0x71);                // 64 bytes
    rx_frame(fc);
    rx_drain();
    ckv("all in the buffers: RFD C, OK", rd16(RFA), 0xA000);
    ck("... the RFD's data area untouched", rd8(rfd_data(RFA)) == 0 && rd8(rfd_data(RFA) + 13) == 0);
    ck("... the first buffer", mem_eq(RBUF, sub(fc, 0, 40)));
    ck("... the second", mem_eq(RBUF + 0x100, sub(fc, 40, 24)));
    ckv("... RBD 0 F, 40", rd16(RBDS), 0x4000 | 40);
    ckv("... RBD 1 EOF, F, 24", rd16(RBDS + 0x20), 0xC000 | 24);
    cfg[3] = 0x26;
    cfg[0] = 0x0E;

    if (!m86()) {
        // the simplified structure: SF clear, the whole frame in the RFD (p. 53)
        bring_up(cfg);
        rfd(RFA, 1600, EL, RFA);
        ru_start(RFA);
        auto fd = frame(MYIA, 50, 0x81);
        rx_frame(fd);
        rx_drain();
        ckv("simplified: RFD C, OK", rd16(RFA), 0xA000);
        ckv("actual count: EOF, F, 64 bytes in the RFD", rfd_count(RFA), 0xC000 | 64);
        ck("the frame from +12 (segmented) or +16", mem_eq(rfd_data(RFA), fd));
        ckv("... nothing after it", rd8(rfd_data(RFA) + 64), 0);
    }
    ack_all();
}

// ===========================================================================
// The address filter: MC Setup and Multi-IA, and Configure's byte count
// ===========================================================================
static void rx_one(const uint8_t *da, uint8_t seed) {
    // one frame into a fresh RFD list with buffers: was it stored
    rfd(RFA, 14, SF, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 14, SF | EL, RFA, NONE);
    rbd_pair(RBDS);
    ru_start(RFA);
    rx_frame(frame(da, 50, seed));
    rx_drain();
}
static void test_filter() {
    printf(" multicast, Multi-IA, Configure byte count\n");
    auto cfg = cfg_default();
    uint8_t m1[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x01}, m2[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x02};
    uint8_t m3[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x03};
    while (hash_of(m2, 6) == hash_of(m1, 6)) m2[5]++;
    while (hash_of(m3, 6) == hash_of(m1, 6) || hash_of(m3, 6) == hash_of(m2, 6)) m3[5]++;
    bring_up(cfg);
    std::vector<uint8_t> lst;
    lst.insert(lst.end(), m1, m1 + 6);
    lst.insert(lst.end(), m2, m2 + 6);
    lst.insert(lst.end(), m3, m3 + 6);
    // 13 bytes: cut to a multiple of the address length (p. 43): two addresses
    cb_mc(CBL, lst, 13, EL, NONE);
    run_list(CBL);
    ckv("MC Setup: C OK", rd16(CBL), 0xA000);
    rx_one(m1, 1);
    ckv("the first address: taken, bit 1", rd16(RFA), 0xA002);
    ack_all();
    rx_one(m2, 2);
    ckv("the second (the list starts at +8 in the segmented modes, +10 linear): taken", rd16(RFA), 0xA002);
    ack_all();
    rx_one(m3, 3);
    ckv("the third, beyond MC COUNT 13 cut to 12: rejected", rd16(RFA), 0);
    ack_all();
    cb_mc(CBL, lst, 0, EL, NONE);
    run_list(CBL);
    rx_one(m1, 4);
    ckv("MC COUNT 0 empties the table (p. 43)", rd16(RFA), 0);
    ack_all();

    // Multi-IA (byte 13 bit 6): MC Setup also loads individual addresses.
    // The 82586 mode's Configure is at most 12 bytes (p. 37): a count of 14
    // is cut to 12 and byte 13 is not taken, so Multi-IA stays off there
    uint8_t u1[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
    cfg[13] = 0x7F;
    bring_up(cfg);
    cb_mc(CBL, std::vector<uint8_t>(u1, u1 + 6), 6, EL, NONE);
    run_list(CBL);
    rx_one(u1, 5);
    if (m86()) ckv("82586 mode: a count of 14 is cut to 12, byte 13 not taken: no Multi-IA", rd16(RFA), 0);
    else ckv("Multi-IA: an individual address in the table taken (bit 1)", rd16(RFA), 0xA002);
    ack_all();

    // a count below 4 is read as 4 (p. 37): bytes 1-3 from this command, the rest kept
    cfg[13] = 0x3F;
    bring_up(cfg);
    std::vector<uint8_t> c3 = {0x01, 0xC8, 0x40, 0x16, 0x99, 0x99};
    cb_config(CBL, c3, EL, NONE);
    run_list(CBL);
    ckv("Configure count 1: C, OK", rd16(CBL), 0xA000);
    fill(DUMPA, 0x140, 0xee);
    cb_dump(CBL, DUMPA, EL, NONE);
    run_list(CBL);
    if (m86()) {
        ckv("count 1 taken as 4: bytes 3, 2 = 16h, 40h", rd16(DUMPA + 2), 0x1640);
        ckv("... bytes 5, 4 kept", rd16(DUMPA + 4), 0x6000);
    } else {
        ckv("count 1 taken as 4: bytes 2 and 3 changed, 4 and 5 kept", rdw2(DUMPA), 0x60001640);
    }
    ack_all();
}

// ===========================================================================
// A four-byte address (Configure byte 3 bits 2:0, p. 39): the receive side
// ===========================================================================
static void test_addr_len() {
    printf(" address length 4\n");
    auto cfg = cfg_default();
    cfg[3] = 0x24;                                  // ADR LEN 4, source inserted
    ck("bring up", bring_up(cfg));
    // destination 4, source 4, length 2, data: 10 bytes of header. The RFD
    // keeps them (SIZE 10; in the 82586 mode 2 * ADDR LEN + 2, UNVERIFIED:
    // the data sheet says the fields are 0 to 6 bytes long and packed)
    std::vector<uint8_t> g(MYIA, MYIA + 4);
    g.insert(g.end(), PEER, PEER + 4);
    g.push_back(0x00); g.push_back(0x32);
    auto e = payload(50, 0x12);
    g.insert(g.end(), e.begin(), e.end());
    rfd(RFA, 10, SF | EL, RFA, RBDS);
    rbd_pair(RBDS);
    ru_start(RFA);
    rx_frame(g);
    rx_drain();
    ckv("4-byte destination matching the IA: taken", rd16(RFA), 0xA000);
    ck("the 10 bytes of address and length fields in the RFD", mem_eq(rfd_data(RFA), sub(g, 0, 10)));
    ck("... the rest in the buffer", mem_eq(RBUF, sub(g, 10, 50)));
    if (!m86()) ckv("... RFD actual count 10", rfd_count(RFA), 0xC000 | 10);
    ack_all();
}

// ===========================================================================
// TDR (pp. 47-48)
// ===========================================================================
static void test_tdr() {
    printf(" TDR\n");
    bring_up(cfg_default());
    cb(CBL, EL | 5, NONE);
    wr16(CBL + (seg() ? 6 : 8), 0x1234);
    tx_once(CBL);
    ckv("TDR: command C OK", rd16(CBL), 0xA000);
    ckv("the result at +6 (segmented) or +8: LNK OK, TIME 7FFh", tdr_result(CBL), 0x87FF);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ckv("the TDR frame: 2048 bits with preamble and FCS (p. 47)",
            t.pre_bits + 8 * t.bytes.size() + t.tail_bits, 2048);
    }
    echo = false;
    cb(CBL, EL | 5, NONE);
    tx_once(CBL);
    echo = true;
    ckv("no carrier sense: XCVR PRB, TIME 7FFh", tdr_result(CBL), 0x47FF);
    ack_all();
}

// ===========================================================================
// PORT: dump, self-test, SCP, reset (table 2, p. 27, p. 49)
// ===========================================================================
static void test_port() {
    printf(" PORT\n");
    hw_reset();
    ck("init", init_chip());
    ack_all();
    // PORT Dump (function 3): the dump area at a linear address, and the
    // extra status word after its last byte (p. 49): 170 bytes in the
    // 82586 mode, 304 otherwise
    fill(0x6000, 0x140, 0xee);
    port(0x6000 | 3);
    run(4000);
    ckv("dump: configure bytes at the mode's offsets (reset defaults, table 4)",
        m86() ? rd16(0x6000 + 2) : rdw2(0x6000), m86() ? 0x2640 : 0x60002640);
    ckv("dump: IA = broadcast before IA Setup (p. 36)", m86() ? rd16(0x6000 + 0x0E) : rdw2(0x6010),
        m86() ? 0xffff : 0xffffffff);
    // A006, not A000: the Dump command code 6 is in the low bits (UNVERIFIED, as in the linear bench)
    ckv("dump: the status word C|OK|6 after the last byte (p. 49)", rd16(0x6000 + (m86() ? 0xAA : 0x130)), 0xA006);
    ckv("dump wrote nothing past it", rd16(0x6000 + (m86() ? 0xAC : 0x132)), 0xEEEE);
    ckv("... the last word or dword before it is written", m86() ? rd16(0x6000 + 0xA8) : rdw2(0x6000 + 0x12C), 0);

    // PORT Self-test (function 1): a signature and a zero result
    // (UNVERIFIED format, as in the linear mode)
    fill(0x5000, 8, 0xee);
    port(0x5000 | 1);
    run(400);
    ckv("self-test signature (UNVERIFIED format)", rdw2(0x5000), 0xFFC00000);
    ckv("self-test result 0 = passed (UNVERIFIED format)", rdw2(0x5004), 0);

    // PORT Reset (function 0): the next CA initialises again (p. 27)
    port(0x0);
    run(40);
    ck("PORT Reset: INT released", !top->irq);
    wr16(ISCP, 0x0001);
    wr8(ISCP + (LE ? 1 : 0), 0x5A);
    fill(SCB, 4, 0xff);
    ca();
    ck("after PORT Reset a CA initialises again", run_until(init_done, 20000));
    ckv("... and writes the SCB afresh", scb_status(), 0xA000);
    ack_all();
}

// ===========================================================================
// A mode switch: RESET, then an SCP whose SYSBUS names another mode
// (p. 27: the SCP is read again at the first CA after a reset)
// ===========================================================================
static void basic_session(const char *what) {
    // what a host does in whatever mode is current: Configure and IA Setup,
    // a transmit, a received frame, a CRC error and the counter's place
    char w[128];
    clear_wire();
    cb_config(CBL, cfg_default(), 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, 0, CBL + 0x80);
    auto d = payload(40, 0x17);
    cb_send(CBL + 0x80, PEER, d, EL);
    snprintf(w, sizeof w, "%s: the list runs", what);
    ck(w, run_list(CBL));
    snprintf(w, sizeof w, "%s: Configure, IA Setup, Transmit all C, OK", what);
    ck(w, rd16(CBL) == 0xA000 && rd16(CBL + 0x40) == 0xA000 && rd16(CBL + 0x80) == 0xA000);
    snprintf(w, sizeof w, "%s: the frame on the wire", what);
    ck(w, !attempts.empty() && decode(attempts.back()).bytes == wire_frame(PEER, d));
    ack_all();
    zero_counters();
    rfd(RFA, 14, SF | EL, RFA, RBDS);
    rbd_pair(RBDS);
    ru_start(RFA);
    auto f = frame(MYIA, 50, 0x23);
    rx_frame(f);
    rx_drain();
    snprintf(w, sizeof w, "%s: a received frame", what);
    ck(w, rd16(RFA) == 0xA000 && mem_eq(RBUF, sub(f, 14, 50)));
    ack_all();
    rfd(RFA, 14, SF | EL, RFA, RBDS);
    rbd_pair(RBDS);
    ru_start(RFA);
    rx_frame(frame(MYIA, 50, 0x24), false);
    rx_drain();
    snprintf(w, sizeof w, "%s: the CRC error counted where this mode keeps it", what);
    ckv(w, counter(0), 1);
    ack_all();
}
static void test_switch() {
    printf("== mode switch through reset, %s endian\n", LE ? "little" : "big");
    // start in the linear mode, as a 167Bug would
    layout(MLIN);
    mem.clear();
    hw_reset();
    ck("linear: init", init_chip());
    ack_all();
    basic_session("linear");
    ckv("linear: SYSBUS mode bits", top->sysbus & 0x06, 0x04);

    // PORT Reset, then the 32-bit segmented mode at the same SCP
    port(0x0);
    run(40);
    layout(MSEG);
    build_init(SCP, sysbus_of(MSEG));
    ca();
    ck("segmented after a PORT Reset: initialised", run_until(init_done, 20000));
    ckv("segmented: SYSBUS mode bits", top->sysbus & 0x06, 0x02);
    ckv("segmented: status written at base + offset", scb_status(), 0xA000);
    ack_all();
    basic_session("segmented");

    // the SCB's RESET command (bit 23), then the 82586 mode
    wr16(SCB + 2, 0x0080);
    ca();
    run(100);
    ck("RESET command: INT released", !top->irq);
    layout(M86);
    build_init(SCP, sysbus_of(M86));
    ca();
    ck("82586 after an SCB RESET: initialised", run_until(init_done, 20000));
    ckv("82586: SYSBUS mode bits", top->sysbus & 0x06, 0x00);
    ack_all();
    basic_session("82586");

    // the RESET pin: the default SCP, back to linear
    layout(MLIN);
    hw_reset();
    build_init(0x00FFFFF4, sysbus_of(MLIN));
    ca();
    ck("linear after the RESET pin: initialised from the default SCP", run_until(init_done, 20000));
    ack_all();
    basic_session("linear again");
}

static void run_suite(int mode, bool le) {
    LE = le; top->le = le;
    layout(mode);
    mem.clear();
    attempts.clear(); rxq.clear(); rx_state = 0; top->rxd = 1;
    n_acc = n_badbe = 0;
    printf("== %s mode, %s endian\n", mode_name(), le ? "little" : "big");
    test_init();
    test_cu();
    test_tx();
    test_rx();
    test_filter();
    test_addr_len();
    test_dump();
    test_tdr();
    test_port();
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi82596;
    top->le = 1;
    top->ca = 0;
    top->rxd = 1;
    for (int m : {M86, MSEG, MLIN})
        for (bool le : {true, false})
            run_suite(m, le);
    LE = true; top->le = 1;
    test_switch();
    LE = false; top->le = 0;
    test_switch();
    top->final();
    delete top;
    printf("\ntb_i82596_modes: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
