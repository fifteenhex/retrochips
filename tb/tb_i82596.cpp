// tb_i82596.cpp - the 82596 core, checked against the data sheet.
//
//     make check-i82596
//
// Every expectation is derived from the 82596DX/SX data sheet (Intel
// 290219-006, November 1995; page numbers are that document's), from
// the 82586 reference manual (210891-002) where the 82596 keeps the
// 82586's behaviour, or from IEEE 802.3 for the frame format and its
// CRC, and is written out where it is used. A few checks are of things
// no document settles (doc/i82596.md, "Unverified facts"); those say
// UNVERIFIED in their comment and check the model's own convention.
//
// The world around the chip is C++:
//   * a memory: a sparse byte array behind the chip's request/acknowledge
//     port, with the byte lanes the LE/BE pin selects (p. 10, 12), and a
//     latency that can be turned up to starve the chip;
//   * the shared memory structures (SCP, ISCP, SCB, command blocks,
//     RFDs, RBDs, TBDs) built byte by byte from the data sheet's figures;
//   * a wire: TxC and RxC, an Ethernet transceiver that echoes carrier
//     sense while the chip transmits, a capture of TxD, a frame injector
//     on RxD with carrier sense, and collision detect on demand.
// The frame check sequence is computed here bit by bit, MSB-first on
// bit-reversed bytes, a different formulation from the core's.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi82596.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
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

// ---- timing -----------------------------------------------------------
static const int DIV = 2;     // model clocks per 82596 CLK
static const int TXP = 10;    // model clocks per TxC period (and RxC)

// ---- memory -----------------------------------------------------------
static std::unordered_map<uint32_t, uint8_t> mem;
static bool LE = true;        // the LE/BE pin
static bool BE32 = false;     // SYSBUS bit 7, as the structures are built
static int lat = 1;           // clocks from request to acknowledge
static int lat_left = -1;
static int n_acc, n_wr, n_locked, n_unaligned, n_badbe;
static std::vector<uint32_t> acc_log;   // addresses, writes with bit 0 set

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
// a 32-bit address pointer: with SYSBUS bit 7 in big endian, a true dword
static void wrptr(uint32_t a, uint32_t v) {
    if (LE || !BE32) wrw2(a, v);
    else { wr8(a, v >> 24); wr8(a + 1, v >> 16); wr8(a + 2, v >> 8); wr8(a + 3, v); }
}
static uint32_t rdptr(uint32_t a) {
    if (LE || !BE32) return rdw2(a);
    return (uint32_t)rd8(a) << 24 | rd8(a + 1) << 16 | rd8(a + 2) << 8 | rd8(a + 3);
}
static void fill(uint32_t a, int n, uint8_t v) { for (int i = 0; i < n; i++) wr8(a + i, v); }

// the bus: lane i is D(8i+7:8i); little endian puts address 4n+k on lane
// k, big endian on lane 3-k (p. 10 BE3-0, p. 12 LE/BE)
static int lane_of(int k) { return LE ? k : 3 - k; }

static void mem_service() {
    top->mem_ack = 0;
    top->mem_err = 0;
    if (!top->mem_req) { lat_left = -1; return; }
    if (lat_left < 0) lat_left = lat;
    if (lat_left > 0) { lat_left--; return; }
    uint32_t a = top->mem_addr;
    if (a & 3) n_unaligned++;
    if (top->mem_be == 0) n_badbe++;
    n_acc++;
    if (top->mem_lock) n_locked++;
    acc_log.push_back(a | (top->mem_we ? 1 : 0));
    if (top->mem_we) {
        n_wr++;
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
static bool echo = true;          // transceiver returns carrier while we send
static bool cts = true;           // CTS asserted
static bool ext_crs = false;      // somebody else's carrier
static int cdt_from = -1, cdt_to = -1;   // CDT asserted for these TxC bits of an attempt
static int cdt_attempts = 0;      // ... on this many attempts
static bool cdt_ifs = false;      // CDT during the spacing after a frame
static int tx_bit_no = -1;        // bit index within the current attempt
static std::vector<std::vector<int>> attempts;   // TxD bits per RTS assertion
static std::vector<uint64_t> rts_rise, rts_fall; // cycles RTS went low / high
static bool rts_prev = true;
static bool lpbk_seen = false;
static bool txd_low_seen = false;   // TxD was ever low

// frames to put on RxD: each a list of bits; carrier up for the list
static std::vector<std::vector<int>> rxq;
static size_t rx_pos;
static int rx_state;              // 0 idle, 1 sending, 2 trailing
static int rx_gap = 0;            // bit times of silence before the next frame
static bool rx_cdt_mid = false;   // collision on the wire during the next received frame

static void wire_comb() {
    int ph = cyc % TXP;
    top->txc = ph < TXP / 2;
    top->rxc = ph < TXP / 2;
    bool sending = !top->rts_n;
    bool crs = ext_crs || (echo && sending) || rx_state == 1;
    top->crs_n = !crs;
    top->cts_n = !cts;
    bool cdt = false;
    if (sending && cdt_attempts > 0 && tx_bit_no >= cdt_from && tx_bit_no < cdt_to) cdt = true;
    if (cdt_ifs && !sending && !attempts.empty()) cdt = true;
    if (rx_cdt_mid && rx_state == 1 && rx_pos > 200) cdt = true;
    top->cdt_n = !cdt;
}

// called at each model clock before the edge
static void wire_clock() {
    int ph = cyc % TXP;
    bool rts = !top->rts_n;
    if (!top->lpbk_n) lpbk_seen = true;
    if (!top->txd) txd_low_seen = true;
    if (rts && rts_prev) {
        // RTS just went low (asserted)
        attempts.push_back({});
        rts_rise.push_back(cyc);
        tx_bit_no = 0;
    }
    if (!rts && !rts_prev) {
        rts_fall.push_back(cyc);
        if (cdt_attempts > 0 && tx_bit_no > cdt_from) cdt_attempts--;
        tx_bit_no = -1;
    }
    rts_prev = !rts;
    if (ph == 0) {
        // rising edge of TxC: the bit on TxD is stable (it changed after the fall)
        if (rts && !attempts.empty()) {
            attempts.back().push_back(top->txd);
            tx_bit_no++;
        }
        // RxD changes on RxC rising; the chip samples on the fall
        if (rx_state == 0 && !rxq.empty()) {
            if (rx_gap > 0) rx_gap--;
            else { rx_state = 1; rx_pos = 0; }
        }
        if (rx_state == 1) {
            if (rx_pos < rxq.front().size()) top->rxd = rxq.front()[rx_pos++];
            else { rx_state = 0; top->rxd = 1; rxq.erase(rxq.begin()); rx_gap = 120; rx_cdt_mid = false; }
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

// ---- the CRC, computed here independently --------------------------------
// MSB-first register on the polynomial 04C11DB7, each byte entered least
// significant bit first (IEEE 802.3 3.2.9); the FCS is the complement of
// the register, sent from its x^31 term down.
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
// the four FCS bytes as they appear on the wire, first byte first
static std::vector<uint8_t> fcs(const std::vector<uint8_t> &f) {
    uint32_t c = ~crc_be(f.data(), f.size());
    std::vector<uint8_t> out(4, 0);
    // bit j of the wire (j = 0..31) is register bit 31-j
    for (int j = 0; j < 32; j++)
        if (c >> (31 - j) & 1) out[j / 8] |= 1 << (j % 8);
    return out;
}
// the multicast hash index: six bits of the CRC register after the
// address. UNVERIFIED: no document here says which; doc/i82596.md
static int hash_of(const uint8_t *a, int n) { return (crc_be(a, n) >> 2) & 0x3f; }

// ---- frames on the wire -----------------------------------------------------
static std::vector<int> bits_of(const std::vector<uint8_t> &b) {
    std::vector<int> v;
    for (uint8_t x : b) for (int i = 0; i < 8; i++) v.push_back(x >> i & 1);
    return v;
}
// a received frame: 7 bytes of 55, D5, the bytes, their FCS (unless bad)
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

// decode one transmit attempt: preamble bytes, SFD, then the bytes.
// TxD idles high, so the attempt may start with idle ones before the
// preamble's first 1; the preamble alternates 1010... and the SFD ends
// ...011 (p. 20: "the start frame delimiter is 10101011").
struct TxFrame { int pre_bits; std::vector<uint8_t> bytes; int tail_bits; bool sfd; };
static TxFrame decode(const std::vector<int> &b) {
    TxFrame t{0, {}, 0, false};
    size_t z = 0;
    while (z < b.size() && b[z] == 1) z++;
    size_t lead = z > 0 ? z - 1 : 0;     // idle ones before the preamble's first bit
    size_t i = z;
    for (; i < b.size(); i++) {
        if (i >= 2 && b[i] == 1 && b[i - 1] == 1 && b[i - 2] == 0) { t.sfd = true; i++; break; }
    }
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
    // two strobes: the even word of the bus, then the odd word (p. 27);
    // a 32-bit processor writes the same dword both times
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

// ---- the shared memory structures (linear mode) --------------------------
static const uint32_t SCP = 0x00010010, ISCP = 0x00010100, SCB = 0x00010200;
static const uint32_t CBL = 0x00020000;   // command blocks from here
static const uint32_t RFA = 0x00030000;   // RFDs
static const uint32_t RBDS = 0x00038000;  // RBDs
static const uint32_t BUFS = 0x00040000;  // buffers
static const uint32_t I596_NULL = 0xffffffff;

enum { CX = 0x8000, FR = 0x4000, CNA = 0x2000, RNR = 0x1000 };
enum { C_BIT = 0x8000, B_BIT = 0x4000, OK_BIT = 0x2000, A_BIT = 0x1000 };
enum { EL = 0x8000, SUS = 0x4000, INTR = 0x2000 };

static uint16_t scb_status() { return rd16(SCB); }
static uint16_t scb_cmd() { return rd16(SCB + 2); }
static int cus_of(uint16_t s) { return s >> 8 & 7; }
static int rus_of(uint16_t s) { return s >> 4 & 15; }
static uint32_t counter(int k) { return rdw2(SCB + 12 + 4 * k); }   // fig. 20

static void hw_reset() {
    top->rst = 1; run(12);
    top->rst = 0; run(8);
}
// SCP, ISCP and SCB as figures 15, 17 and 20 draw them
static void build_init(uint32_t scp, uint8_t sysbus) {
    fill(scp, 12, 0);
    wr16(scp + 2, sysbus);                 // SYSBUS: odd word, low byte (fig. 15)
    wrptr(scp + 8, ISCP);
    wr16(ISCP, 0x0001);                    // BUSY
    wrw2(ISCP + 4, SCB);                   // SCB absolute address
    fill(SCB, 40, 0);
}
// initialise: PORT the SCP address, CA, wait for BUSY to clear
static bool init_chip(uint8_t sysbus = 0x44) {
    BE32 = sysbus & 0x80;
    build_init(SCP, sysbus);
    port(SCP | 2);
    ca();
    return run_until([] { return rd16(ISCP) == 0 && top->irq; }, 20000);
}
// issue an SCB command and wait for the chip to clear it
static bool scb_command(uint16_t cmd, uint32_t cbl = 0, uint32_t rfa = 0) {
    wr16(SCB + 2, cmd);
    if (cbl) wrptr(SCB + 4, cbl);
    if (rfa) wrptr(SCB + 8, rfa);
    ca();
    return run_until([] { return scb_cmd() == 0; }, 20000);
}
static void ack_all() {
    scb_command(scb_status() & 0xf000);
    run(50);
}

// a command block: status 0, command word, link (figure 21)
static void cb(uint32_t a, uint16_t cmd, uint32_t link) {
    wr16(a, 0);
    wr16(a + 2, cmd);
    wrptr(a + 4, link);
}
static bool wait_cu_idle(int max = 400000) {
    return run_until([] { return top->cus == 0; }, max) && (run(200), true);
}
// configure bytes: the reset defaults (table 4) with changes
static std::vector<uint8_t> cfg_default() {
    return {0x0E, 0xC8, 0x40, 0x26, 0x00, 0x60, 0x00, 0xF2, 0x00, 0x00, 0x40, 0xFF, 0x00, 0x3F};
}
static void cb_config(uint32_t a, const std::vector<uint8_t> &c, uint16_t flags, uint32_t link) {
    cb(a, flags | 2, link);
    for (size_t i = 0; i < c.size(); i++) wr8(a + 8 + i, c[i]);     // fig. 25
}
static void cb_ia(uint32_t a, const uint8_t *ia, int n, uint16_t flags, uint32_t link) {
    cb(a, flags | 1, link);
    for (int i = 0; i < n; i++) wr8(a + 8 + i, ia[i]);             // fig. 22
}
// run a list from CBL and wait for the CU to go idle
static bool run_list(uint32_t first) {
    return scb_command(0x0100, first) && wait_cu_idle();
}

static const uint8_t MYIA[6] = {0x02, 0x60, 0x8c, 0x12, 0x34, 0x56};
static const uint8_t PEER[6] = {0x08, 0x00, 0x3e, 0xaa, 0xbb, 0xcc};

// bring the chip up: init, Configure (cfg), IA Setup
static bool bring_up(const std::vector<uint8_t> &cfg, uint8_t sysbus = 0x44) {
    hw_reset();
    if (!init_chip(sysbus)) return false;
    ack_all();
    cb_config(CBL, cfg, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, EL, I596_NULL);
    bool ok = run_list(CBL);
    ack_all();
    return ok;
}

// ===========================================================================
// PORT, Channel Attention and initialisation (pp. 24-27)
// ===========================================================================
static void test_init() {
    printf("init and PORT\n");
    hw_reset();
    ck("INT low after reset", !top->irq);
    ck("RTS high after reset (p. 13)", top->rts_n);
    ck("TxD high when not transmitting (p. 12)", top->txd);
    build_init(SCP, 0x44);
    wr8(ISCP + 1, 0x5A);                 // the BUSY word's other byte
    port(SCP | 2);                        // PORT: alternative SCP (table 2)
    ckv("PORT alone starts nothing", n_acc, 0);
    ca();
    bool ok = run_until([] { return rd16(ISCP) == 0x5A00 && top->irq; }, 20000);
    ck("first CA after reset initialises from the PORT's SCP", ok);
    ckv("BUSY cleared (p. 26)", rd8(ISCP), 0);
    ckv("the BUSY word's most significant byte not modified (p. 26)", rd8(ISCP + 1), 0x5A);
    ckv("SCB status: CX and CNA, CU idle, RU idle (p. 27)", scb_status(), 0xA000);
    ckv("SCB command word cleared (p. 27)", scb_cmd(), 0);
    ck("INT asserted (p. 27)", top->irq);
    ck("INT pin active high with SYSBUS bit 5 clear (fig. 15)", top->int_pin);
    ckv("SYSBUS taken: linear mode, bit 6 (fig. 15)", top->sysbus & 0x46, 0x44);
    ckv("every access dword aligned", n_unaligned, 0);
    // ACK the two events (p. 32: bits 31, 29)
    ck("ACK accepted", scb_command(CX | CNA));
    run(50);
    ckv("ACK clears CX and CNA", scb_status() & 0xf000, 0);
    ck("INT drops when nothing is left to acknowledge", !top->irq);

    // the default SCP address (p. 24: 00FFFFF4h) when no PORT came first
    hw_reset();
    build_init(0x00FFFFF4, 0x44);
    ca();
    ck("default SCP at 00FFFFF4h", run_until([] { return rd16(ISCP) == 0 && top->irq; }, 20000));

    // interrupt polarity: SYSBUS bit 5 = 1, active low (fig. 15)
    hw_reset();
    ck("init with SYSBUS 64h", init_chip(0x64));
    ck("INT pin low while the interrupt is asserted", top->irq && !top->int_pin);
    ack_all();
    ck("INT pin high once acknowledged", !top->irq && top->int_pin);

    // PORT Reset (table 2, function 0): the next CA initialises again (p. 27)
    port(0x0);
    run(40);
    ck("PORT Reset: INT released", !top->irq);
    wr16(ISCP, 0x0001);
    fill(SCB, 4, 0xff);
    ca();
    ck("after PORT Reset a CA initialises again",
       run_until([] { return rd16(ISCP) == 0 && top->irq; }, 20000));
    ckv("... and writes the SCB afresh", scb_status(), 0xA000);
    ack_all();

    // PORT Self-test (function 1): results written at the 16-byte aligned
    // address. UNVERIFIED: the format is not in the data sheet; the model
    // writes a signature (parameter SELFTEST_SIG) and a zero result.
    fill(0x5000, 8, 0xee);
    port(0x5000 | 1);
    run(400);
    ckv("self-test signature (UNVERIFIED format)", rdw2(0x5000), 0xFFC00000);
    ckv("self-test result 0 = passed (UNVERIFIED format)", rdw2(0x5004), 0);

    // PORT Dump (function 3): the dump area (fig. 35) and the extra
    // status word with C and OK set (p. 49)
    fill(0x6000, 0x140, 0xee);
    port(0x6000 | 3);
    run(4000);
    ckv("dump: configure bytes 2..5 at 00h = reset defaults 40 26 00 60 (table 4)",
        rdw2(0x6000), 0x60002640);
    ckv("dump: configure bytes 6..9 at 04h = 00 F2 00 00", rdw2(0x6004), 0x0000F200);
    ckv("dump: configure bytes 10..13 at 08h = 40 FF 00 3F", rdw2(0x6008), 0x3F00FF40);
    ckv("dump: IA bytes 2..5 at 10h = broadcast before IA Setup (p. 36)", rdw2(0x6010), 0xffffffff);
    ckv("dump: 304 bytes, then the status word C|OK, command code 6 (p. 49; 167Bug expects A006)", rd16(0x6130), 0xA006);
    ckv("dump wrote nothing past the extra word", rd8(0x6132), 0xee);
}

// ===========================================================================
// The command unit: NOP, the EL S I bits, CU control (pp. 29, 32, 35-36)
// ===========================================================================
static void test_cu() {
    printf("command unit\n");
    hw_reset();
    init_chip();
    ack_all();
    // three NOPs; the middle one has I; the last has EL
    cb(CBL, 0, CBL + 0x20);
    cb(CBL + 0x20, INTR, CBL + 0x40);
    cb(CBL + 0x40, EL, I596_NULL);
    n_acc = 0;
    ck("CU Start accepted", scb_command(0x0100, CBL));
    ck("the list runs to EL", wait_cu_idle());
    ckv("NOP 1 status C, OK (p. 36)", rd16(CBL), 0xA000);
    ckv("NOP 2 status C, OK", rd16(CBL + 0x20), 0xA000);
    ckv("NOP 3 status C, OK", rd16(CBL + 0x40), 0xA000);
    ckv("CX (an I bit) and CNA (left Active) set, CU idle", scb_status(), 0xA000);
    ck("INT asserted", top->irq);
    // B: "set to one when execution begins" -- a write before the status
    int st_writes = 0;
    for (auto a : acc_log) if (a == (CBL | 1)) st_writes++;
    ckv("each block's status written twice: B, then C (p. 36)", st_writes >= 2, 1);
    ack_all();

    // I clear: no CX (p. 36)
    cb(CBL, EL, I596_NULL);
    scb_command(0x0100, CBL);
    wait_cu_idle();
    ckv("without I, CX stays clear; CNA set", scb_status() & 0xf000, CNA);
    ack_all();

    // S: suspend after the block (p. 36); then Resume (CUC 2, p. 32)
    cb(CBL, SUS, CBL + 0x20);
    cb(CBL + 0x20, EL | INTR, I596_NULL);
    scb_command(0x0100, CBL);
    run_until([] { return top->cus == 1; }, 20000);
    run(200);
    ckv("S bit: CU suspended (CUS 1)", cus_of(scb_status()), 1);
    ck("... with CNA", scb_status() & CNA);
    ckv("... the next block not executed", rd16(CBL + 0x20), 0);
    ack_all();
    scb_command(0x0200);
    wait_cu_idle();
    ckv("Resume runs the next block", rd16(CBL + 0x20), 0xA000);
    ckv("... CX from its I bit, CNA at EL", scb_status() & 0xf000, CX | CNA);
    ack_all();

    // CU Suspend (CUC 3) during a long list: the current block completes
    const int N = 60;
    for (int i = 0; i < N; i++)
        cb(CBL + 0x10 * i, i == N - 1 ? EL : 0, CBL + 0x10 * (i + 1));
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run(60);
    wr16(SCB + 2, 0x0300); ca();
    run_until([] { return top->cus == 1; }, 40000);
    run(300);
    int done = 0;
    for (int i = 0; i < N; i++) if (rd16(CBL + 0x10 * i) == 0xA000) done++;
    ck("CU Suspend: suspended part way", top->cus == 1 && done > 0 && done < N);
    ckv("... the blocks done form a prefix", rd16(CBL + 0x10 * done), 0);
    ack_all();
    scb_command(0x0200);
    wait_cu_idle();
    int done2 = 0;
    for (int i = 0; i < N; i++) if (rd16(CBL + 0x10 * i) == 0xA000) done2++;
    ckv("... Resume finishes the list", done2, N);
    ack_all();

    // CU Start while active: the current block completes, then the new list
    for (int i = 0; i < N; i++)
        cb(CBL + 0x10 * i, i == N - 1 ? EL : 0, CBL + 0x10 * (i + 1));
    cb(CBL + 0x1000, EL | INTR, I596_NULL);
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run(60);
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL + 0x1000); ca();
    wait_cu_idle();
    done = 0;
    for (int i = 0; i < N; i++) if (rd16(CBL + 0x10 * i) == 0xA000) done++;
    ck("CU Start while active: the old list stops after its current block", done > 0 && done < N);
    ckv("... and the new list runs", rd16(CBL + 0x1000), 0xA000);
    ack_all();

    // CU Abort (CUC 4) when idle does nothing; when suspended goes idle
    cb(CBL, SUS, CBL + 0x20);
    cb(CBL + 0x20, EL, I596_NULL);
    scb_command(0x0100, CBL);
    run_until([] { return top->cus == 1; }, 20000);
    ack_all();
    scb_command(0x0400);
    run(100);
    ckv("CU Abort while suspended: idle", cus_of(scb_status()), 0);
    ckv("... the next block not run", rd16(CBL + 0x20), 0);
    ack_all();
}
// ===========================================================================
// Configure, IA Setup and Dump (pp. 36-42, 49-51)
// ===========================================================================
static void test_config() {
    printf("configure, IA setup, dump\n");
    hw_reset();
    init_chip();
    ack_all();
    std::vector<uint8_t> c = {0x0E, 0xC5, 0xC0, 0x1E, 0x12, 0x50, 0x34, 0x83,
                              0x09, 0x21, 0x30, 0xF7, 0x40, 0x7F};
    cb_config(CBL, c, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, 0, CBL + 0x80);
    cb(CBL + 0x80, EL | 6, I596_NULL);          // Dump (fig. 33)
    wrptr(CBL + 0x88, 0x7000);
    fill(0x7000, 0x140, 0xee);
    ck("Configure, IA Setup, Dump", run_list(CBL));
    ckv("Configure status C OK", rd16(CBL), 0xA000);
    ckv("IA Setup status C OK", rd16(CBL + 0x40), 0xA000);
    ckv("Dump status C OK (p. 49)", rd16(CBL + 0x80), 0xA000);
    ckv("dump 00h: configure bytes 5,4,3,2 (fig. 35)", rdw2(0x7000), 0x50121EC0);
    ckv("dump 04h: configure bytes 9,8,7,6", rdw2(0x7004), 0x21098334);
    ckv("dump 08h: configure bytes 13,12,11,10", rdw2(0x7008), 0x7F40F730);
    ckv("dump 0Ch: IA bytes 1,0 in the odd word", rdw2(0x700C) >> 16, MYIA[1] << 8 | MYIA[0]);
    ckv("dump 10h: IA bytes 5..2", rdw2(0x7010),
        (uint32_t)MYIA[5] << 24 | MYIA[4] << 16 | MYIA[3] << 8 | MYIA[2]);
    ckv("a Dump command writes no extra word (p. 49)", rd8(0x7130), 0xee);

    // a short byte count changes only the bytes it covers (p. 37)
    std::vector<uint8_t> c2 = {0x06, 0xC8, 0x40, 0x26, 0x00, 0x77};
    cb_config(CBL, c2, 0, CBL + 0x80);
    ck("Configure with 6 bytes", run_list(CBL));
    ckv("byte 5 changed", rdw2(0x7000) >> 24, 0x77);
    ckv("bytes 6..9 kept", rdw2(0x7004), 0x21098334);
    // a byte count below 4 reads as 4 (the 82586 rule, p. 37)
    std::vector<uint8_t> c3 = {0x01, 0xC8, 0x40, 0x16, 0x99, 0x99};
    cb_config(CBL, c3, 0, CBL + 0x80);
    ck("Configure with byte count 1", run_list(CBL));
    // bytes 2, 3 from this command (40, 16); 4 and 5 from the last one (00, 77)
    ckv("count 1 taken as 4: bytes 1-3 changed, 4 and 5 kept", rdw2(0x7000), 0x77001640);
    ack_all();
}

// ===========================================================================
// Transmit (pp. 20, 44-47)
// ===========================================================================
static std::vector<uint8_t> payload(int n, uint8_t seed) {
    std::vector<uint8_t> v;
    for (int i = 0; i < n; i++) v.push_back((uint8_t)(seed + 7 * i));
    return v;
}
// a simplified-structure transmit block: TCB COUNT bytes from +16 (fig. 30)
static void cb_tx_simple(uint32_t a, const std::vector<uint8_t> &bytes, uint16_t flags, uint32_t link) {
    cb(a, flags | 4, link);
    wrptr(a + 8, I596_NULL);
    wr16(a + 12, 0x8000 | bytes.size());     // EOF, TCB COUNT
    for (size_t i = 0; i < bytes.size(); i++) wr8(a + 16 + i, bytes[i]);
}
static void clear_wire() {
    attempts.clear(); rts_rise.clear(); rts_fall.clear();
}
static bool tx_once(uint32_t a) {
    clear_wire();
    return scb_command(0x0100, a) && wait_cu_idle(2000000);
}

static void test_tx() {
    printf("transmit\n");
    auto cfg = cfg_default();
    ck("bring up with the default configuration", bring_up(cfg));
    // simplified, source address inserted (byte 3 bit 3 clear, p. 46 note 2)
    std::vector<uint8_t> hdr(PEER, PEER + 6);
    hdr.push_back(0x00); hdr.push_back(0x2e);
    auto data = payload(46, 0x11);
    std::vector<uint8_t> tcb = hdr; tcb.insert(tcb.end(), data.begin(), data.end());
    cb_tx_simple(CBL, tcb, EL | INTR, I596_NULL);
    ck("transmit runs", tx_once(CBL));
    ckv("one attempt", attempts.size(), 1);
    ckv("status C, OK, no collisions (p. 45)", rd16(CBL), 0xA000);
    ck("CX and CNA", (scb_status() & 0xf000) == (CX | CNA));
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ck("SFD found", t.sfd);
        ckv("preamble with SFD: 8 bytes by default (table 4: 7 bytes of preamble)", t.pre_bits, 64);
        std::vector<uint8_t> want(PEER, PEER + 6);
        want.insert(want.end(), MYIA, MYIA + 6);
        want.push_back(0x00); want.push_back(0x2e);
        want.insert(want.end(), data.begin(), data.end());
        auto f = fcs(want);
        auto w2 = want; w2.insert(w2.end(), f.begin(), f.end());
        ckv("frame length: DA SA LEN data FCS", t.bytes.size(), w2.size());
        ck("destination, inserted source, length, data, FCS", t.bytes == w2);
        ckv("no stray bits after the FCS", t.tail_bits, 0);
    }
    ack_all();

    // no source insertion (byte 3 = 2Eh, as Linux configures): the TCB as is
    cfg[3] = 0x2E;
    bring_up(cfg);
    std::vector<uint8_t> raw(PEER, PEER + 6);
    raw.insert(raw.end(), MYIA, MYIA + 6);
    raw.push_back(0x08); raw.push_back(0x00);
    auto d2 = payload(47, 0x40);
    raw.insert(raw.end(), d2.begin(), d2.end());
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        auto w2 = raw; auto f = fcs(raw); w2.insert(w2.end(), f.begin(), f.end());
        ck("no source insertion: the bytes as given, odd length, then FCS", t.bytes == w2);
    }
    ckv("status OK", rd16(CBL), 0xA000);

    // flexible: TCB COUNT 0, three TBDs, byte-aligned buffers (fig. 31)
    const uint32_t T = 0x50000;
    std::vector<uint8_t> b1 = payload(17, 0x21), b2 = payload(1, 0x99), b3 = payload(45, 0x50);
    cb(CBL, EL | 4 | 0x0008, I596_NULL);          // SF in command bit 19
    wrptr(CBL + 8, T);
    wr16(CBL + 12, 0x0000);                        // TCB COUNT 0, EOF clear
    uint32_t buf[3] = {0x51001, 0x52003, 0x53000};
    std::vector<uint8_t> *bs[3] = {&b1, &b2, &b3};
    for (int i = 0; i < 3; i++) {
        uint32_t d = T + 16 * i;
        wr16(d, (i == 2 ? 0x8000 : 0) | bs[i]->size());
        wr16(d + 2, 0);
        wrptr(d + 4, d + 16);
        wrptr(d + 8, buf[i]);
        for (size_t k = 0; k < bs[i]->size(); k++) wr8(buf[i] + k, (*bs[i])[k]);
    }
    tx_once(CBL);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        std::vector<uint8_t> want = b1; want.insert(want.end(), b2.begin(), b2.end());
        want.insert(want.end(), b3.begin(), b3.end());
        auto f = fcs(want); want.insert(want.end(), f.begin(), f.end());
        ck("flexible: the TBD buffers in order, then FCS", t.bytes == want);
    }
    ckv("flexible status OK", rd16(CBL), 0xA000);

    // flexible with bytes in the TCB too: TCB first, then the TBDs
    cb(CBL, EL | 4 | 0x0008, I596_NULL);
    wrptr(CBL + 8, T + 32);                        // just the last TBD
    wr16(CBL + 12, 14);
    for (int i = 0; i < 14; i++) wr8(CBL + 16 + i, raw[i]);
    tx_once(CBL);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        std::vector<uint8_t> want(raw.begin(), raw.begin() + 14);
        want.insert(want.end(), b3.begin(), b3.end());
        auto f = fcs(want); want.insert(want.end(), f.begin(), f.end());
        ck("flexible: TCB COUNT bytes from +16, then the TBD's", t.bytes == want);
    }

    // flexible with EOF in the TCB: "the whole frame is kept in the
    // Transmit Command Block" (p. 45), the TBD pointer notwithstanding
    cb(CBL, EL | 4 | 0x0008, I596_NULL);
    wrptr(CBL + 8, T);
    wr16(CBL + 12, 0x8000 | 20);
    for (int i = 0; i < 20; i++) wr8(CBL + 16 + i, raw[i]);
    tx_once(CBL);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        std::vector<uint8_t> want(raw.begin(), raw.begin() + 20);
        auto f = fcs(want); want.insert(want.end(), f.begin(), f.end());
        ck("flexible with TCB EOF: the TCB's bytes only", t.bytes == want);
    }

    // NC (command bit 20): no CRC (fig. 30 note)
    cb_tx_simple(CBL, raw, EL | 0x0010, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ck("NC: the frame without an FCS", t.bytes == raw);
    }
    // Configure byte 8 bit 4: no CRC insertion for every frame
    cfg[8] = 0x10;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) ck("NOCRC INS: no FCS", decode(attempts[0]).bytes == raw);
    cfg[8] = 0x00;

    // preamble length (byte 3 bits 5:4): 00 = 2 bytes with SFD (210891 3.2)
    cfg[3] = 0x0E;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) ckv("preamble length 00: 16 bits", decode(attempts[0]).pre_bits, 16);
    cfg[3] = 0x3E;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) ckv("preamble length 11: 128 bits", decode(attempts[0]).pre_bits, 128);
    cfg[3] = 0x2E;

    // deferral: carrier on the wire when the frame is queued (p. 45 bit 7)
    // and transmission only an interframe spacing after it goes (byte 5)
    cfg[5] = 0x40;                                  // 64 bit times
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    clear_wire();
    ext_crs = true;
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run(3000);
    ckv("no RTS while carrier is up", attempts.size(), 0);
    uint64_t drop = cyc;
    ext_crs = false;
    run_until([] { return !top->rts_n; }, 20000);
    uint64_t start = cyc;
    wait_cu_idle();
    ck("RTS only after the interframe spacing (64 bit times)", start - drop >= 64 * TXP);
    ck("... and not much later", start - drop <= 64 * TXP + 3 * TXP);
    ckv("status: deferred (bit 7), OK", rd16(CBL), 0xA080);
    // not deferred when the wire was quiet
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("quiet wire: not deferred", rd16(CBL), 0xA000);
    // carrier that comes after the frame is queued, while the chip waits
    // out the spacing after its last frame, defers it too
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    clear_wire();
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run(20 * TXP);
    ck("... queued, not yet sending", top->rts_n && top->cus == 2);
    ext_crs = true;
    run(30 * TXP);
    ext_crs = false;
    wait_cu_idle();
    ckv("carrier during the wait: deferred", rd16(CBL), 0xA080);
    ack_all();
}
// ===========================================================================
// Transmit errors: collisions, backoff, CTS, CRS, underrun, heartbeat
// (p. 45 status bits; 210891 3.2 and 7.2.1)
// ===========================================================================
static int trailing_ones(const std::vector<int> &b) {
    int n = 0;
    for (auto i = b.rbegin(); i != b.rend() && *i == 1; ++i) n++;
    return n;
}
static void test_tx_errors() {
    printf("transmit errors\n");
    auto cfg = cfg_default();
    cfg[3] = 0x2E;
    std::vector<uint8_t> raw(PEER, PEER + 6);
    raw.insert(raw.end(), MYIA, MYIA + 6);
    raw.push_back(0x08); raw.push_back(0x00);
    auto d = payload(60, 0x33);
    raw.insert(raw.end(), d.begin(), d.end());

    // one collision, then success
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_from = 100; cdt_to = 104; cdt_attempts = 1;
    tx_once(CBL);
    ckv("collision: two attempts", attempts.size(), 2);
    ckv("status C, OK, one collision (p. 45 bits 3-0)", rd16(CBL), 0xA001);
    if (attempts.size() == 2) {
        ck("the first attempt ends in a jam of at least 32 ones (210891 7.2.1)",
           trailing_ones(attempts[0]) >= 32);
        ck("the first attempt was cut short", attempts[0].size() < 64 + 8 * 80);
        auto t = decode(attempts[1]);
        auto w2 = raw; auto f = fcs(raw); w2.insert(w2.end(), f.begin(), f.end());
        ck("the retransmission is the whole frame again", t.bytes == w2);
        uint64_t gap = rts_rise[1] - rts_fall[0];
        // r in {0, 1} slot times for the first collision (802.3 backoff,
        // 210891 3.2: 0 <= r < 2^min(N+EP,10)); never before the spacing
        ck("retransmission no sooner than the interframe spacing", gap >= 96 * TXP);
        ck("retransmission within one slot time and the spacing", gap <= (512 + 96 + 4) * TXP);
    }
    cdt_attempts = 0;
    // the first backoff is 0 or 1 slot times, every time (2^min(1,10))
    int over = 0, ones = 0;
    for (int k = 0; k < 8; k++) {
        cb_tx_simple(CBL, raw, EL, I596_NULL);
        cdt_from = 100; cdt_to = 104; cdt_attempts = 1;
        tx_once(CBL);
        if (attempts.size() == 2) {
            uint64_t gap = rts_rise[1] - rts_fall[0];
            if (gap > (512 + 96 + 4) * TXP) over++;
            if (gap > (96 + 8) * TXP) ones++;
        } else over++;
    }
    cdt_attempts = 0;
    ckv("eight first backoffs, none longer than one slot time", over, 0);
    ck("... and some of them one slot time (r is not always 0)", ones > 0 && ones < 8);

    // too many collisions: retries 1 (byte 7 bits 7:4), backoff disabled
    cfg[7] = 0x12; cfg[13] = 0xBF;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_from = 90; cdt_to = 94; cdt_attempts = 100;
    tx_once(CBL);
    ckv("retry 1: two attempts", attempts.size(), 2);
    ckv("status: C, not OK, too many collisions (bit 5), 2 collisions", rd16(CBL), 0x8022);
    // sixteen: "Max Col = 0 plus S5 = 1 indicates 16 collisions" (p. 45)
    cfg[7] = 0xF2;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_attempts = 100;
    tx_once(CBL);
    ckv("retries 15: sixteen attempts", attempts.size(), 16);
    ckv("status: C, bit 5, MAXCOLL 0", rd16(CBL), 0x8020);
    cdt_attempts = 0;
    if (attempts.size() >= 2) {
        uint64_t gap = rts_rise[1] - rts_fall[0];
        ck("DISBOF: retransmission right after the spacing", gap <= (96 + 4) * TXP);
    }

    // backoff grows: after the second collision r < 4 slot times
    cfg[13] = 0x3F; cfg[6] = 0x40; cfg[7] = 0x30;    // slot 64, retries 3
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_from = 100; cdt_to = 104; cdt_attempts = 3;
    tx_once(CBL);
    ckv("three collisions, then the frame", rd16(CBL), 0xA803);
    if (attempts.size() == 4) {
        // bit 11: a collision after the slot time (64 bits) -- this one is
        // at bit 100 of each attempt (p. 45)
        uint64_t g3 = rts_rise[3] - rts_fall[2];
        ck("third backoff below 8 slot times (2^3)", g3 <= (8 * 64 + 96 + 4) * TXP);
    }
    cdt_attempts = 0;
    // and a collision inside the slot time is not late
    cfg[6] = 0x00; cfg[7] = 0xF2;
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_from = 100; cdt_to = 104; cdt_attempts = 1;
    tx_once(CBL);
    ckv("a collision 100 bits in, slot 512: not late", rd16(CBL), 0xA001);
    cdt_attempts = 0;
    // a collision in the preamble: jamming waits for the preamble's end
    // ("Jamming will not start before completion of preamble", p. 46)
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    cdt_from = 10; cdt_to = 12; cdt_attempts = 1;
    tx_once(CBL);
    if (!attempts.empty()) {
        auto &a = attempts[0];
        auto t = decode(a);
        ck("preamble collision: the full preamble and SFD went out", t.sfd && t.pre_bits == 64);
        ckv("... then exactly 32 bits of jam", t.tail_bits + 8 * t.bytes.size(), 32);
    }
    ckv("... and the retry succeeded", rd16(CBL), 0xA001);
    cdt_attempts = 0;

    // lost CTS (p. 45 bit 9; p. 13: RTS inactive within two TxC)
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    clear_wire();
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run_until([] { return !attempts.empty() && attempts[0].size() >= 150; }, 200000);
    cts = false;
    uint64_t t0 = cyc;
    run_until([] { return top->rts_n; }, 2000);
    ck("RTS released within two TxC of CTS going", cyc - t0 <= 2 * TXP + 6);
    wait_cu_idle();
    ckv("status: C, lost CTS (bit 9), not OK", rd16(CBL), 0x8200);
    cts = true;

    // lost carrier sense: no echo from the transceiver (p. 45 bit 10)
    echo = false;
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("no CRS, TONOCRS 0: C, bit 10, not OK", rd16(CBL), 0x8400);
    if (!attempts.empty()) ck("... the attempt jammed", trailing_ones(attempts[0]) >= 32);
    cfg[8] = 0x08;                                   // TONOCRS
    bring_up(cfg);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("no CRS, TONOCRS 1: sent anyway, bit 10 and OK", rd16(CBL), 0xA400);
    if (!attempts.empty()) {
        auto w2 = raw; auto f = fcs(raw); w2.insert(w2.end(), f.begin(), f.end());
        ck("... the whole frame", decode(attempts[0]).bytes == w2);
    }
    echo = true;
    cfg[8] = 0x00;

    // DMA underrun: memory too slow to keep the FIFO fed (p. 45 bit 8)
    bring_up(cfg);
    auto big = raw; auto d3 = payload(300, 0x01); big.insert(big.end(), d3.begin(), d3.end());
    cb_tx_simple(CBL, big, EL, I596_NULL);
    lat = 1500;
    tx_once(CBL);
    lat = 1;
    ckv("underrun: C, bit 8, not OK", rd16(CBL), 0x8100);
    if (!attempts.empty()) ck("... the attempt jammed", trailing_ones(attempts[0]) >= 32);

    // heartbeat: CDT during the spacing after a frame shows in the next
    // frame's status (p. 45 bit 6)
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("first frame: no heartbeat", rd16(CBL), 0xA000);
    cdt_ifs = true;
    run(200 * TXP);
    cdt_ifs = false;
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("second frame: heartbeat seen after the first", rd16(CBL), 0xA040);
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    tx_once(CBL);
    ckv("third frame: none after the second", rd16(CBL), 0xA000);

    // CU Abort during a transmit: A set, C set (p. 45 bit 12)
    cts = false;
    cb_tx_simple(CBL, raw, EL, I596_NULL);
    clear_wire();
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run(3000);
    ck("waiting for CTS", top->cus == 2 && !top->rts_n);
    scb_command(0x0400);
    wait_cu_idle();
    ckv("CU Abort: C and A, not OK", rd16(CBL) & 0xf000, 0x9000);
    ck("... RTS released", top->rts_n);
    ck("... CNA", scb_status() & CNA);
    cts = true;
    ack_all();
}
// ===========================================================================
// Receive (pp. 21, 23, 30, 33-34, 52-59)
// ===========================================================================
// an RFD (fig. 42): status, command (EL S, SF = bit 3), link, RBD, counts
static void rfd(uint32_t a, uint16_t size, uint16_t cmd, uint32_t link, uint32_t rbd = I596_NULL) {
    wr16(a, 0);
    wr16(a + 2, cmd);
    wrptr(a + 4, link);
    wrptr(a + 8, rbd);
    wr16(a + 12, 0);
    wr16(a + 14, size);
    fill(a + 16, 64, 0);
}
// an RBD (fig. 43): count, next, buffer, EL P SIZE
static void rbd(uint32_t a, uint16_t size, bool el, uint32_t next, uint32_t buf) {
    wr16(a, 0); wr16(a + 2, 0);
    wrptr(a + 4, next);
    wrptr(a + 8, buf);
    wr16(a + 12, (el ? 0x8000 : 0) | size);
    wr16(a + 14, 0);
}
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
static void ru_start(uint32_t rfa) {
    scb_command(0x0010, 0, rfa);
    run(100);
}
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static const uint8_t OTHER[6] = {0x02, 0x60, 0x8c, 0x12, 0x34, 0x57};

static void test_rx() {
    printf("receive\n");
    auto cfg = cfg_default();
    cfg[3] = 0x2E;
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, 0, RFA + 0x1000);
    rfd(RFA + 0x1000, 1600, EL, RFA);
    ru_start(RFA);
    ckv("RU Start: RUS Ready (p. 33)", rus_of(scb_status()), 4);
    ack_all();

    auto f1 = frame(MYIA, 50, 0x10);              // 64 bytes with its FCS: 68
    rx_frame(f1);
    rx_drain();
    ckv("frame to our address: C, OK (p. 57)", rd16(RFA), 0xA000);
    ckv("actual count: EOF, F, 64 bytes in the RFD", rd16(RFA + 12), 0xC000 | 64);
    ck("the frame from +16: destination, source, length, data", mem_eq(RFA + 16, f1));
    ckv("the FCS not stored (byte 11 bit 2 set, table 4)", rd8(RFA + 16 + 64), 0);
    ckv("FR set, RU still ready", scb_status() & 0xf0f0, FR | 0x40);
    ck("INT asserted", top->irq);
    ack_all();

    auto f2 = frame(BCAST, 50, 0x20);
    rx_frame(f2);
    rx_drain();
    ckv("broadcast: stored, bit 1 (not our address)", rd16(RFA + 0x800), 0xA002);
    ack_all();

    rx_frame(frame(OTHER, 50, 0x30));
    rx_drain();
    ckv("another station's frame: ignored", rd16(RFA + 0x1000), 0);
    ck("... no FR", !(scb_status() & FR));

    rx_frame(frame(MYIA, 50, 0x40), false);
    rx_drain();
    ckv("CRC error: reclaimed, nothing written", rd16(RFA + 0x1000), 0);
    ckv("CRCERRS = 1 (SCB+12, p. 34)", counter(0), 1);

    rx_frame(frame(MYIA, 16, 0x50));              // 30 + FCS = 34 bytes
    rx_drain();
    ckv("short frame (34 < 64 bytes): not stored", rd16(RFA + 0x1000), 0);
    ckv("SHRTFRM = 1 (SCB+32)", counter(5), 1);

    rx_frame(frame(MYIA, 50, 0x60), false, 3);
    rx_drain();
    ckv("bad CRC and 3 extra bits: ALNERRS = 1 (SCB+16)", counter(1), 1);
    ckv("... and not counted as a CRC error", counter(0), 1);

    auto f3 = frame(MYIA, 50, 0x70);
    rx_frame(f3, true, 5);                        // good CRC on the whole bytes
    rx_drain();
    ckv("good CRC with 5 extra bits: a good frame (p. 34)", rd16(RFA + 0x1000), 0xA000);
    ck("... its bytes", mem_eq(RFA + 0x1016 - 0x6, f3) || mem_eq(RFA + 0x1010, f3));
    ckv("the last RFD had EL: RU No Resources (RUS 2), RNR", scb_status() & 0x10f0, RNR | 0x20);
    ack_all();
    rx_frame(frame(MYIA, 50, 0x80));
    rx_drain();
    ckv("a good frame with no resources: RSCERRS = 1 (SCB+20)", counter(2), 1);
    ckv("... nothing else counted", counter(0) + counter(1) + counter(3) + counter(4), 2);

    // the minimum frame length is a minimum: 64 bytes with the FCS is fine
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(MYIA, 46, 0x4f));              // 60 + FCS = 64 bytes
    rx_drain();
    ckv("a frame of exactly the minimum length (byte 10, 64): taken", rd16(RFA), 0xA000);
    ckv("... SHRTFRM untouched", counter(5), 0);

    // save bad frames (byte 2 bit 7, p. 38)
    cfg[2] = 0xC0;
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, 0, RFA + 0x1000);
    rfd(RFA + 0x1000, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(MYIA, 50, 0x90), false);
    rx_drain();
    ckv("save bad frames: a CRC error stored, C, bit 11, not OK", rd16(RFA), 0x8800);
    ckv("... with its count", rd16(RFA + 12), 0xC000 | 64);
    ckv("... and counted", counter(0), 1);
    rx_frame(frame(MYIA, 16, 0xa0));
    rx_drain();
    ckv("save bad frames: a short frame stored, bit 7", rd16(RFA + 0x800), 0x8080);
    rx_frame(frame(MYIA, 50, 0xb0), false, 2);
    rx_drain();
    ckv("save bad frames: alignment error, bit 10", rd16(RFA + 0x1000), 0x8400);
    cfg[2] = 0x40;

    // promiscuous, broadcast disable (byte 8 bits 0, 1)
    cfg[8] = 0x01;
    bring_up(cfg);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(OTHER, 50, 0xc0));
    rx_drain();
    ckv("promiscuous: another station's frame stored, bit 1", rd16(RFA), 0xA002);
    cfg[8] = 0x02;
    bring_up(cfg);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(BCAST, 50, 0xd0));
    rx_drain();
    ckv("broadcast disabled: not stored", rd16(RFA), 0);
    rx_frame(frame(MYIA, 50, 0xd8));
    rx_drain();
    ckv("... our own still taken", rd16(RFA), 0xA000);
    cfg[8] = 0x00;

    // multicast: MC Setup (fig. 27), the hash filter
    uint8_t m1[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x01}, m2[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x02};
    while (hash_of(m2, 6) == hash_of(m1, 6)) m2[5]++;
    uint8_t u1[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
    bring_up(cfg);
    cb(CBL, EL | 3, I596_NULL);
    wr16(CBL + 8, 6);                              // MC COUNT
    for (int i = 0; i < 6; i++) wr8(CBL + 10 + i, m1[i]);
    run_list(CBL);
    ckv("MC Setup: C OK", rd16(CBL), 0xA000);
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(m2, 50, 0x01));
    rx_drain();
    ckv("a multicast address whose hash is not set: rejected", rd16(RFA), 0);
    rx_frame(frame(m1, 50, 0x02));
    rx_drain();
    ckv("the multicast address set up: taken, bit 1", rd16(RFA), 0xA002);
    // the dump shows the hash register (fig. 35: bytes 1,0 at 24h, 5..2 at 28h, 7,6 at 2Ch)
    cb(CBL, EL | 6, I596_NULL);
    wrptr(CBL + 8, 0x7000);
    run_list(CBL);
    uint64_t h = (uint64_t)(rdw2(0x7024) >> 16) | (uint64_t)rdw2(0x7028) << 16 |
                 (uint64_t)(rdw2(0x702C) & 0xffff) << 48;
    ckv("dump: the hash register has the one bit (UNVERIFIED hash function)", h,
        1ull << hash_of(m1, 6));
    // MC COUNT 0 resets the table (p. 43)
    cb(CBL, EL | 3, I596_NULL);
    wr16(CBL + 8, 0);
    run_list(CBL);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(m1, 50, 0x03));
    rx_drain();
    ckv("MC COUNT 0: the filter emptied, m1 rejected", rd16(RFA), 0);
    // a count not a multiple of the address length is cut down (p. 43)
    cb(CBL, EL | 3, I596_NULL);
    wr16(CBL + 8, 11);
    for (int i = 0; i < 6; i++) { wr8(CBL + 10 + i, m2[i]); wr8(CBL + 16 + i, m1[i]); }
    run_list(CBL);
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(m1, 50, 0x04));
    rx_drain();
    ckv("MC COUNT 11 = one address: the second (partial) ignored", rd16(RFA), 0);
    rx_frame(frame(m2, 50, 0x05));
    rx_drain();
    ckv("... the first taken", rd16(RFA), 0xA002);
    // MC ALL (byte 11 bit 5 clear: table 4 gives 1 = disabled)
    cfg[11] = 0xDF;
    bring_up(cfg);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(m1, 50, 0x06));
    rx_drain();
    ckv("MC ALL: every multicast frame taken", rd16(RFA), 0xA002);
    cfg[11] = 0xFF;
    // Multi-IA (byte 13 bit 6): MC Setup loads individual addresses too
    cfg[13] = 0x7F;
    bring_up(cfg);
    cb(CBL, EL | 3, I596_NULL);
    wr16(CBL + 8, 6);
    for (int i = 0; i < 6; i++) wr8(CBL + 10 + i, u1[i]);
    run_list(CBL);
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(u1, 50, 0x07));
    rx_drain();
    ckv("Multi-IA: an individual address in the table taken (bit 1: not THE address)",
        rd16(RFA), 0xA002);
    rx_frame(frame(MYIA, 50, 0x08));
    rx_drain();
    ckv("... and our own address still taken", rd16(RFA + 0x800), 0xA000);
    cfg[13] = 0x3F;

    // CRC in memory (byte 11 bit 2 clear)
    cfg[11] = 0xFB;
    bring_up(cfg);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    auto f4 = frame(MYIA, 50, 0x0a);
    rx_frame(f4);
    rx_drain();
    auto f4c = f4; auto c4 = fcs(f4); f4c.insert(f4c.end(), c4.begin(), c4.end());
    ckv("CRC in memory: count includes the 4 FCS bytes", rd16(RFA + 12), 0xC000 | 68);
    ck("... and they follow the data", mem_eq(RFA + 16, f4c));
    cfg[11] = 0xFF;

    // receive collision (p. 57 bit 0; RCVCDT, p. 34)
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    rx_cdt_mid = true;
    rx_frame(frame(MYIA, 50, 0x0b));
    rx_drain();
    ckv("a collision after the address: bit 0", rd16(RFA) & 0x0001, 1);
    ckv("RCVCDT = 1 (SCB+28)", counter(4), 1);
    ack_all();
}

static void test_rx_struct() {
    printf("receive structures\n");
    auto cfg = cfg_default();
    cfg[3] = 0x2E;
    cfg[0] = 0x8E;                                  // P: mark prefetched RBDs
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    // flexible: SF set, SIZE 0, four 32-byte buffers, the last EL
    rfd(RFA, 0, 0x0008, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 0, 0x0008, RFA + 0x200, I596_NULL);
    rfd(RFA + 0x200, 0, 0x0008 | EL, RFA, I596_NULL);
    for (int i = 0; i < 4; i++)
        rbd(RBDS + 16 * i, 32, i == 3, RBDS + 16 * (i + 1), BUFS + 0x100 * i);
    ru_start(RFA);
    auto f = frame(MYIA, 56, 0x31);               // 70 bytes
    rx_frame(f);
    rx_drain();
    ckv("flexible: RFD C, OK", rd16(RFA), 0xA000);
    ckv("RFD actual count: EOF, F, 0 bytes in the RFD", rd16(RFA + 12), 0xC000);
    ckv("RBD 0: F, 32 (p. 59)", rd16(RBDS), 0x4000 | 32);
    ckv("RBD 1: F, 32", rd16(RBDS + 16), 0x4000 | 32);
    ckv("RBD 2: EOF, F, 6", rd16(RBDS + 32), 0xC000 | 6);
    ck("buffer 0", mem_eq(BUFS, std::vector<uint8_t>(f.begin(), f.begin() + 32)));
    ck("buffer 1", mem_eq(BUFS + 0x100, std::vector<uint8_t>(f.begin() + 32, f.begin() + 64)));
    ck("buffer 2", mem_eq(BUFS + 0x200, std::vector<uint8_t>(f.begin() + 64, f.end())));
    ckv("the next RFD gets the next free RBD (p. 55)", rdptr(RFA + 0x108), RBDS + 48);
    ckv("P marked in the RBDs used (p. 59)", rd16(RBDS + 12), 0x4000 | 32);
    ckv("... not in the one not yet used", rd16(RBDS + 60), 0x8000 | 32);
    // the next frame overflows the last (EL) buffer: no resources
    rx_frame(frame(MYIA, 50, 0x32));
    rx_drain();
    ckv("out of buffers mid-frame: reclaimed, RFD untouched", rd16(RFA + 0x100), 0);
    ckv("... RSCERRS (p. 34)", counter(2), 1);
    ckv("... RU: no resources, no more RBDs (Ah, p. 33), RNR", scb_status() & 0x10f0, RNR | 0xA0);
    ack_all();

    // flexible with SIZE 20: the first 20 bytes in the RFD (p. 17)
    bring_up(cfg);
    rfd(RFA, 20, 0x0008 | EL, RFA, RBDS);
    for (int i = 0; i < 4; i++)
        rbd(RBDS + 16 * i, 32, i == 3, RBDS + 16 * (i + 1), BUFS + 0x100 * i);
    ru_start(RFA);
    auto g = frame(MYIA, 50, 0x41);               // 64 bytes
    rx_frame(g);
    rx_drain();
    ckv("SIZE 20: RFD count EOF F 20", rd16(RFA + 12), 0xC000 | 20);
    ck("... the header and 6 data bytes in the RFD", mem_eq(RFA + 16, std::vector<uint8_t>(g.begin(), g.begin() + 20)));
    ckv("... RBD 0 full", rd16(RBDS), 0x4000 | 32);
    ckv("... RBD 1 the last 12", rd16(RBDS + 16), 0xC000 | 12);
    ck("... and the buffers", mem_eq(BUFS, std::vector<uint8_t>(g.begin() + 20, g.begin() + 52)) &&
                             mem_eq(BUFS + 0x100, std::vector<uint8_t>(g.begin() + 52, g.end())));

    // simplified: SIZE smaller than the frame (p. 53)
    cfg[0] = 0x0E;
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 30, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(MYIA, 50, 0x51));
    rx_drain();
    ckv("truncated, not saving bad frames: RFD reused, untouched", rd16(RFA), 0);
    ckv("... the No Resource counter updated (p. 53)", counter(2), 1);
    cfg[2] = 0xC0;
    bring_up(cfg);
    rfd(RFA, 30, EL, RFA);
    ru_start(RFA);
    auto t = frame(MYIA, 50, 0x52);
    rx_frame(t);
    rx_drain();
    ckv("truncated, saving bad frames: C, bit 5 (p. 57)", rd16(RFA), 0x8020);
    ckv("... 30 bytes", rd16(RFA + 12), 0xC000 | 30);
    ck("... the first 30", mem_eq(RFA + 16, std::vector<uint8_t>(t.begin(), t.begin() + 30)));
    ckv("... nothing past them", rd8(RFA + 16 + 30), 0);
    cfg[2] = 0x40;

    // RU suspend by the S bit, resume, abort (pp. 30, 33)
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, SUS, RFA + 0x800);
    rfd(RFA + 0x800, 1600, 0, RFA + 0x1000);
    rfd(RFA + 0x1000, 1600, EL, RFA);
    ru_start(RFA);
    rx_frame(frame(MYIA, 50, 0x61));
    rx_drain();
    ckv("S bit: frame stored", rd16(RFA), 0xA000);
    ckv("... RU suspended (RUS 1), FR and RNR", scb_status() & 0xf0f0, FR | RNR | 0x10);
    ack_all();
    rx_frame(frame(MYIA, 50, 0x62));
    rx_drain();
    ckv("suspended: a frame discarded", rd16(RFA + 0x800), 0);
    ckv("... and not counted as a resource error", counter(2), 0);
    scb_command(0x0020);                           // RU Resume
    run(100);
    ckv("RU Resume: ready", rus_of(scb_status()), 4);
    rx_frame(frame(MYIA, 50, 0x63));
    rx_drain();
    ckv("... the next RFD takes the next frame", rd16(RFA + 0x800), 0xA000);
    ack_all();
    scb_command(0x0030);                           // RU Suspend
    run(100);
    ckv("RU Suspend: suspended, RNR", scb_status() & 0x10f0, RNR | 0x10);
    ack_all();
    scb_command(0x0020);
    scb_command(0x0040);                           // RU Abort
    run(100);
    ckv("RU Abort: idle, RNR", scb_status() & 0x10f0, RNR | 0x00);
    ack_all();
    rx_frame(frame(MYIA, 50, 0x64));
    rx_drain();
    ckv("idle: nothing stored", rd16(RFA + 0x1000), 0);

    // overrun: memory too slow, the 128-byte FIFO fills (p. 57 bit 8)
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    lat = 300;
    rx_frame(frame(MYIA, 400, 0x71));
    rx_drain(2000000);
    run(150000);                                    // the RU empties the FIFO slowly
    lat = 1;
    ckv("overrun: reclaimed", rd16(RFA), 0);
    ckv("... OVRNERRS (SCB+24)", counter(3), 1);
    ack_all();
}
// ===========================================================================
// Loopback (p. 13 LPBK, p. 24; 210891 3.2)
// ===========================================================================
static void test_loopback() {
    printf("loopback\n");
    lpbk_seen = false;
    auto cfg = cfg_default();
    cfg[3] = 0x6E;                                  // internal loopback (bits 7:6 = 01)
    bring_up(cfg);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    auto f = frame(MYIA, 50, 0x5a);
    cb_tx_simple(CBL, f, EL, I596_NULL);
    txd_low_seen = false;
    tx_once(CBL);
    run(2000);
    ckv("internal loopback: transmit OK", rd16(CBL), 0xA000);
    ck("... TxD held high: disconnected from the wire (210891 3.2)", !txd_low_seen);
    ckv("... nothing on the wire: RTS never asserted", attempts.size(), 0);
    ckv("... the frame received", rd16(RFA), 0xA000);
    ck("... byte for byte", mem_eq(RFA + 16, f));
    ck("... LPBK not driven", !lpbk_seen);
    // external loopback with both bits: LPBK (p. 13)
    cfg[3] = 0xEE;
    bring_up(cfg);
    run(100);
    ck("loopback bits 11: LPBK asserted", !top->lpbk_n);
    cfg[3] = 0xAE;
    bring_up(cfg);
    run(100);
    ck("external loopback alone: LPBK not asserted", top->lpbk_n);
    lpbk_seen = false;
}


// 167Bug's LANC ILB: internal loopback, broadcasts off (byte 8 = 02), one
// maximum-size frame (1514 bytes), an RFD with exactly that much room
static void test_loopback_max() {
    printf("loopback of a maximum-size frame\n");
    auto cfg = cfg_default();
    cfg[3] = 0x6E;                                  // internal loopback
    cfg[8] = 0x02;                                  // BC_DIS
    bring_up(cfg);
    const uint32_t R2 = RFA + 0xFE;                 // 167Bug's RFD is 16-bit aligned ($E7FE)
    rfd(R2, 1514, 0, R2 + 0x100);
    rfd(R2 + 0x100, 1514, EL, R2);
    ru_start(R2);
    auto f = frame(MYIA, 1500, 0x11);
    cb_tx_simple(CBL, f, EL, I596_NULL);
    tx_once(CBL);
    run(40000);
    ckv("max loopback: transmit OK", rd16(CBL), 0xA000);
    ckv("... the frame received", rd16(R2), 0xA000);
    ck("... byte for byte", mem_eq(R2 + 16, f));
}


// A 16-bit aligned RFD and RBDs (an odd word: their 32-bit fields straddle
// two dwords), flexible mode, a frame over two buffers; in each byte order
static void misaligned_pass(const char *tag, bool le, uint8_t sysbus) {
    printf("16-bit aligned RFD and RBDs: %s\n", tag);
    LE = le; top->le = le;
    auto cfg = cfg_default();
    cfg[3] = 0x2E;
    ck("bring up", bring_up(cfg, sysbus));
    const uint32_t R = RFA + 2, B = RBDS + 2;
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(R, 0, 0x0008, R + 0x100, B);
    rfd(R + 0x100, 0, 0x0008 | EL, R, I596_NULL);
    rbd(B, 32, false, B + 16, BUFS);
    rbd(B + 16, 1536, false, B + 32, BUFS + 0x800);
    rbd(B + 32, 1536, true, B, BUFS + 0x1000);
    ru_start(R);
    auto g = frame(MYIA, 60, 0x92);                 // 74 bytes
    rx_frame(g);
    rx_drain();
    ckv("RFD status", rd16(R), 0xA000);
    ckv("... its actual count: none in the RFD (EOF F 0)", rd16(R + 12), 0xC000);
    ckv("first RBD: F and 32 bytes", rd16(B), 0x4000 | 32);
    ckv("second RBD: EOF F and the rest", rd16(B + 16), 0xC000 | (g.size() - 32));
    std::vector<uint8_t> g1(g.begin(), g.begin() + 32), g2(g.begin() + 32, g.end());
    ck("the first 32 bytes in the first buffer", mem_eq(BUFS, g1));
    ck("the rest in the second", mem_eq(BUFS + 0x800, g2));
    ckv("the next RFD got the next free RBD", rdptr(R + 0x100 + 8), B + 32);
    ack_all();
}
static void test_misaligned() {
    misaligned_pass("little endian", true, 0x44);
    misaligned_pass("big endian, A1 pointers", false, 0x54);
    misaligned_pass("big endian, SYSBUS bit 7", false, 0xC4);
    BE32 = false;
    LE = true; top->le = 1;
}

// ===========================================================================
// The memory port: lanes, alignment, LOCK (p. 10-12, 34)
// ===========================================================================
static void test_bus() {
    printf("memory port\n");
    auto cfg = cfg_default();
    bring_up(cfg);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    n_locked = 0; n_acc = 0;
    rx_frame(frame(MYIA, 50, 0x01), false);
    rx_drain();
    ckv("a counter update: read and write both locked (p. 34)", n_locked, 2);
    ckv("... CRCERRS = 1", counter(0), 1);
    // SYSBUS bit 4: LOCK disabled (fig. 15)
    bring_up(cfg, 0x54);
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    n_locked = 0;
    rx_frame(frame(MYIA, 50, 0x02), false);
    rx_drain();
    ckv("SYSBUS bit 4: no locked cycles", n_locked, 0);
    ckv("... the counter still updated (the SCB was rebuilt: from 0)", counter(0), 1);
    ckv("no unaligned address, no empty byte enables in the whole run", n_unaligned + n_badbe, 0);
    // a slow memory: every access waits; the chip just takes longer
    lat = 25;
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    auto f = frame(MYIA, 50, 0x03);
    rx_frame(f);
    rx_drain();
    run(60000);
    cb_tx_simple(CBL, f, EL, I596_NULL);
    tx_once(CBL);
    lat = 1;
    ckv("slow memory: receive still OK", rd16(RFA), 0xA000);
    ck("... the bytes", mem_eq(RFA + 16, f));
    ckv("slow memory: transmit OK", rd16(CBL), 0xA000);
    // the receiver does not take the chip's own frame off a transceiver
    // that echoes carrier (no loopback configured)
    rfd(RFA, 1600, EL, RFA);
    ru_start(RFA);
    ack_all();
    uint32_t crc0 = counter(0), aln0 = counter(1);
    cb_tx_simple(CBL, frame(BCAST, 50, 0x04), EL, I596_NULL);
    tx_once(CBL);
    run(2000);
    ckv("transmitting with the RU ready: nothing received", rd16(RFA), 0);
    ck("... and nothing counted", counter(0) == crc0 && counter(1) == aln0 && !(scb_status() & FR));
}

// ===========================================================================
// Big endian (LE/BE low): p. 12, pp. 28-29, fig. 15
// ===========================================================================
static void test_be() {
    printf("big endian\n");
    LE = false; top->le = 0;
    auto cfg = cfg_default();
    cfg[3] = 0x2E;
    // A1-compatible pointers (SYSBUS bit 7 clear): two 16-bit entities;
    // MVME16x Linux uses SYSBUS 54h
    hw_reset();
    build_init(SCP, 0x54);
    ckv("SYSBUS at SCP+3 in big endian (p. 25: 00FFFFF7h for the default)", rd8(SCP + 3), 0x54);
    port(SCP | 2);
    ca();
    ck("big endian: initialised", run_until([] { return rd16(ISCP) == 0 && top->irq; }, 20000));
    ckv("BUSY is the byte at ISCP+1 in big endian", rd8(ISCP + 1), 0);
    ckv("SCB status word, big endian at SCB+0", rd8(SCB) << 8 | rd8(SCB + 1), 0xA000);
    ack_all();
    cb_config(CBL, cfg, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, INTR, CBL + 0x80);
    cb(CBL + 0x80, EL | 6, I596_NULL);
    wrptr(CBL + 0x88, 0x7000);
    run_list(CBL);
    ckv("command blocks: C OK as big endian words", rd8(CBL + 0x40) << 8 | rd8(CBL + 0x41), 0xA000);
    ckv("... dump: IA bytes 5..2 as two words", rdw2(0x7010),
        (uint32_t)MYIA[5] << 24 | MYIA[4] << 16 | MYIA[3] << 8 | MYIA[2]);
    ack_all();
    // transmit, flexible with one TBD
    auto f = frame(PEER, 50, 0x91);
    cb(CBL, EL | 4 | 0x0008, I596_NULL);
    wrptr(CBL + 8, 0x50000);
    wr16(CBL + 12, 0);
    wr16(0x50000, 0x8000 | f.size()); wr16(0x50002, 0);
    wrptr(0x50004, I596_NULL); wrptr(0x50008, 0x51000);
    for (size_t i = 0; i < f.size(); i++) wr8(0x51000 + i, f[i]);
    tx_once(CBL);
    if (!attempts.empty()) {
        auto w2 = f; auto c = fcs(f); w2.insert(w2.end(), c.begin(), c.end());
        ck("big endian transmit: the bytes in address order", decode(attempts[0]).bytes == w2);
    }
    ckv("... status", rd16(CBL), 0xA000);
    // receive, flexible
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 0, 0x0008, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 0, 0x0008 | EL, RFA, I596_NULL);
    rbd(RBDS, 1536, false, RBDS + 16, BUFS);
    rbd(RBDS + 16, 1536, true, RBDS, BUFS + 0x800);
    ru_start(RFA);
    auto g = frame(MYIA, 60, 0x92);
    rx_frame(g);
    rx_drain();
    ckv("big endian receive: RFD status", rd16(RFA), 0xA000);
    ckv("... RBD count", rd16(RBDS), 0xC000 | g.size());
    ck("... the bytes in address order", mem_eq(BUFS, g));
    ckv("... the next RFD's RBD pointer as two words", rdw2(RFA + 0x108), RBDS + 16);
    rx_frame(frame(MYIA, 60, 0x93), false);
    rx_drain();
    ckv("... a counter as two 16-bit entities (p. 29)", rdw2(SCB + 12), 1);
    ack_all();

    // SYSBUS bit 7: pointers are true big endian dwords (p. 29, fig. 15);
    // the SCB address and the counters stay two 16-bit entities
    hw_reset();
    BE32 = true;
    build_init(SCP, 0xC4);
    port(SCP | 2);
    ca();
    ck("SYSBUS C4h: initialised", run_until([] { return rd16(ISCP) == 0 && top->irq; }, 20000));
    ack_all();
    cb_config(CBL, cfg, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, EL, I596_NULL);
    ck("... a list linked by big endian pointers", run_list(CBL));
    ckv("... the second block ran", rd16(CBL + 0x40), 0xA000);
    for (int i = 0; i < 6; i++) wrw2(SCB + 12 + 4 * i, 0);
    rfd(RFA, 0, 0x0008, RFA + 0x100, RBDS);
    rfd(RFA + 0x100, 0, 0x0008 | EL, RFA, I596_NULL);
    rbd(RBDS, 1536, false, RBDS + 16, BUFS);
    rbd(RBDS + 16, 1536, true, RBDS, BUFS + 0x800);
    ru_start(RFA);
    rx_frame(g);
    rx_drain();
    ck("... receive through big endian pointers", rd16(RFA) == 0xA000 && mem_eq(BUFS, g));
    ckv("... the RBD pointer written as a big endian dword", rdptr(RFA + 0x108), RBDS + 16);
    ckv("... its first byte the most significant", rd8(RFA + 0x108), (RBDS + 16) >> 24);
    rx_frame(frame(MYIA, 60, 0x94), false);
    rx_drain();
    ckv("... counters still two 16-bit entities", rdw2(SCB + 12), 1);
    BE32 = false;
    LE = true; top->le = 1;
    ack_all();
}

// ===========================================================================
// What MVME16x Linux does (drivers/net/ethernet/i825xx/82596.c), with the
// Configure bytes read from the Linux tree at test time
// ===========================================================================
static bool linux_setup(std::vector<uint8_t> &c) {
    const char *p = "/workspace/src/linux/drivers/net/ethernet/i825xx/82596.c";
    FILE *fp = fopen(p, "r");
    if (!fp) return false;
    std::string s; char buf[4096]; size_t n;
    while ((n = fread(buf, 1, sizeof buf, fp)) > 0) s.append(buf, n);
    fclose(fp);
    size_t i = s.find("init_setup[] =");
    if (i == std::string::npos) return false;
    i = s.find('{', i);
    size_t e = s.find("};", i);
    std::string body = s.substr(i + 1, e - i - 1);
    // drop comments, then read the numbers
    std::string clean;
    for (size_t k = 0; k < body.size(); k++) {
        if (body.compare(k, 2, "/*") == 0) { k = body.find("*/", k); if (k == std::string::npos) break; k++; continue; }
        clean += body[k];
    }
    c.clear();
    for (size_t k = 0; k < clean.size();) {
        if (isxdigit((unsigned char)clean[k])) {
            size_t used; long v = std::stol(clean.substr(k), &used, 0);
            c.push_back((uint8_t)v); k += used;
        } else k++;
    }
    return c.size() == 14;
}

static void test_linux_mvme() {
    printf("MVME16x Linux's sequence\n");
    std::vector<uint8_t> c;
    if (!linux_setup(c)) { printf("  (Linux tree not found; skipped)\n"); return; }
    LE = false; top->le = 0;
    hw_reset();
    port(0);                                       // PORT_RESET
    run(100);
    build_init(SCP, 0x54);
    port(SCP | 2);                                 // PORT_ALTSCP
    ca();
    ck("Linux: initialisation", run_until([] { return rd16(ISCP) == 0; }, 20000));
    scb_command(0);                                // lp->scb.command = 0, as the driver leaves it
    // CmdConfigure, CmdSASetup, CmdTDR, linked, the last EL|INTR
    cb_config(CBL, c, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 6, 0, CBL + 0x80);
    cb(CBL + 0x80, EL | INTR | 5, I596_NULL);
    wr16(CBL + 8 + 0x80, 0);
    ck("Linux: Configure, SA Setup, TDR", run_list(CBL));
    ckv("... TDR status: link OK (the driver tests bit 15)", rd16(CBL + 0x88) & 0x8000, 0x8000);
    // the receive ring as rebuild_rx_bufs() makes it: FLEX RFDs, one RBD each
    for (int i = 0; i < 4; i++) {
        rfd(RFA + 0x40 * i, 0, 0x0008 | (i == 3 ? EL : 0), RFA + 0x40 * ((i + 1) % 4),
            i == 0 ? RBDS : I596_NULL);
        rbd(RBDS + 16 * i, 1536, i == 3, RBDS + 16 * ((i + 1) % 4), BUFS + 0x800 * i);
    }
    scb_command(0x0010, 0, RFA);                   // RX_START
    ckv("Linux: RU ready", rus_of(scb_status()), 4);
    ack_all();
    for (int k = 0; k < 3; k++) {
        auto f = frame(MYIA, 100 + k, 0x20 + k);
        rx_frame(f);
        rx_drain();
        // i596_rx: rfd stat C and OK, rbd count & 0x4000 (F), length & 0x3fff
        uint32_t r = rdptr(RFA + 0x40 * k + 8);
        ck("Linux: frame received (stat C|OK)", (rd16(RFA + 0x40 * k) & 0xA000) == 0xA000);
        ckv("... rfd->rbd points at the ring's next RBD", r, RBDS + 16 * k);
        ckv("... rbd->count = F | EOF | length", rd16(r), 0xC000 | f.size());
        ck("... the data in the RBD's buffer", mem_eq(BUFS + 0x800 * k, f));
    }
    LE = true; top->le = 1;
    ack_all();
}

// ===========================================================================
// TDR (pp. 47-48)
// ===========================================================================
static void test_tdr() {
    printf("TDR\n");
    auto cfg = cfg_default();
    bring_up(cfg);
    cb(CBL, EL | 5, I596_NULL);
    wr16(CBL + 8, 0x1234);
    tx_once(CBL);
    ckv("TDR: command C OK", rd16(CBL), 0xA000);
    ckv("an echoing transceiver, nothing wrong: LNK OK, TIME 7FFh", rd16(CBL + 8), 0x87FF);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ckv("the TDR frame: 2048 bits with preamble and FCS (p. 47)",
            t.pre_bits + 8 * t.bytes.size() + t.tail_bits, 2048);
        std::vector<uint8_t> want(MYIA, MYIA + 6);
        want.insert(want.end(), MYIA, MYIA + 6);
        while (want.size() < t.bytes.size() - 4) want.push_back(0x7E);
        auto f = fcs(want); want.insert(want.end(), f.begin(), f.end());
        ck("... source address twice, 7Eh, the inverse CRC", t.bytes == want);
    }
    // no carrier at all: a transceiver problem (XCVR PRB, TIME 7FFh)
    echo = false;
    cb(CBL, EL | 5, I596_NULL);
    tx_once(CBL);
    echo = true;
    ckv("no carrier sense: XCVR PRB, TIME 7FFh", rd16(CBL + 8), 0x47FF);
    if (!attempts.empty()) {
        auto t = decode(attempts[0]);
        ckv("... after the whole 2048-bit frame (\"inactive for 2048-bit-time\", p. 47)",
            t.pre_bits + 8 * t.bytes.size() + t.tail_bits, 2048);
    }
    // collision detect: an open line, timed
    cb(CBL, EL | 5, I596_NULL);
    cdt_from = 300; cdt_to = 2100; cdt_attempts = 1;
    tx_once(CBL);
    cdt_attempts = 0;
    uint16_t r = rd16(CBL + 8);
    ckv("CDT: ET OPN, not LNK OK", r & 0xF000, 0x2000);
    ck("... TIME is when it came (bit 300 of the attempt)", (r & 0x7ff) >= 296 && (r & 0x7ff) <= 302);
    if (!attempts.empty()) ck("... and the frame stopped with a jam", attempts[0].size() < 400);
    // carrier sense dropping: a short
    cb(CBL, EL | 5, I596_NULL);
    clear_wire();
    wr16(SCB + 2, 0x0100); wrptr(SCB + 4, CBL); ca();
    run_until([] { return !attempts.empty() && attempts[0].size() >= 500; }, 200000);
    echo = false;
    wait_cu_idle();
    echo = true;
    r = rd16(CBL + 8);
    ckv("carrier dropped: ET SRT", r & 0xF000, 0x1000);
    ck("... TIME near bit 500", (r & 0x7ff) >= 495 && (r & 0x7ff) <= 503);
    ack_all();
}

// ===========================================================================
// A four-byte address (Configure byte 3 bits 2:0, p. 39)
// ===========================================================================
static void test_addr_len() {
    printf("address length 4\n");
    auto cfg = cfg_default();
    cfg[3] = 0x24;                                  // ADR LEN 4, source inserted
    hw_reset();
    init_chip();
    ack_all();
    cb_config(CBL, cfg, 0, CBL + 0x40);
    cb_ia(CBL + 0x40, MYIA, 4, EL, I596_NULL);      // four bytes (p. 37)
    wr8(CBL + 0x48 + 4, 0xEE); wr8(CBL + 0x48 + 5, 0xEE);
    run_list(CBL);
    ack_all();
    std::vector<uint8_t> tcb(PEER, PEER + 4);
    tcb.push_back(0x00); tcb.push_back(0x30);
    auto d = payload(48, 0x77);
    tcb.insert(tcb.end(), d.begin(), d.end());
    cb_tx_simple(CBL, tcb, EL, I596_NULL);
    tx_once(CBL);
    if (!attempts.empty()) {
        std::vector<uint8_t> want(PEER, PEER + 4);
        want.insert(want.end(), MYIA, MYIA + 4);    // the 4-byte source inserted after 4
        want.push_back(0x00); want.push_back(0x30);
        want.insert(want.end(), d.begin(), d.end());
        auto f = fcs(want); want.insert(want.end(), f.begin(), f.end());
        ck("4-byte addresses: destination 4, our 4-byte address, the rest", decode(attempts[0]).bytes == want);
    }
    rfd(RFA, 1600, 0, RFA + 0x800);
    rfd(RFA + 0x800, 1600, EL, RFA);
    ru_start(RFA);
    std::vector<uint8_t> g(MYIA, MYIA + 4);
    g.push_back(0x11); g.push_back(0x22);           // anything after the address
    auto e = payload(60, 0x12); g.insert(g.end(), e.begin(), e.end());
    rx_frame(g);
    rx_drain();
    ckv("4-byte destination matching the IA: taken", rd16(RFA), 0xA000);
    g[3] ^= 0x01;
    rx_frame(g);
    rx_drain();
    ckv("a different fourth byte: not taken", rd16(RFA + 0x800), 0);
    ack_all();
}

static void run_tests() {
    test_init();
    test_cu();
    test_config();
    test_tx();
    test_tx_errors();
    test_rx();
    test_rx_struct();
    test_loopback();
    test_loopback_max();
    test_misaligned();
    test_bus();
    test_be();
    test_tdr();
    test_addr_len();
    test_linux_mvme();
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi82596;
    top->le = 1;
    top->ca = 0;
    top->rxd = 1;
    run_tests();
    top->final();
    delete top;
    printf("\ntb_i82596: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
