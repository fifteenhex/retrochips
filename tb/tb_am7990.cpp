// tb_am7990.cpp - the Am7990 LANCE core, checked against its documents.
//
//     make check-am7990
//
// Every expectation below is derived from the Am7990 LANCE Technical
// Manual (AMD 1986; "manual x.y" is its section, "p. 1-nn" its page)
// or the Am79C90 data sheet's appendix B (what the Am7990 does
// differently from the C-LANCE), and written out where it is used. None
// was obtained by running the core and copying what it did.
//
// Around the core:
//   * a MEMORY model answering the request/acknowledge port with a
//     settable latency, an error address, and a log of every access;
//   * a WIRE model standing in for the Am7992 SIA and the cable: it
//     collects what TX/TENA send, echoes the carrier (RENA) while we
//     send, raises CLSN for collisions and for the heartbeat, and puts
//     frames on RX/RENA/RCLK bit by bit;
//   * an IEEE 802.3 CRC of its own (bitwise, reflected polynomial
//     0xEDB88320), so no FCS is ever taken from the core.
//
// One TCLK tick is DIV core clocks; RCLK rises on the second clock of a
// tick period, so receive bits do not arrive on the transmit clock.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vam7990.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

static Vam7990 *top;
static int fails, checks;
static const int DIV = 2;
static uint64_t ticks;          // TCLK periods since start

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

// ---------------------------------------------------------------------
// IEEE 802.3 CRC, independent of the core
// ---------------------------------------------------------------------
static uint32_t crc32_raw(const uint8_t *p, size_t n, uint32_t c = 0xffffffffu) {
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++) {
            unsigned bit = (p[i] >> b) & 1;
            c = ((c ^ bit) & 1) ? (c >> 1) ^ 0xedb88320u : c >> 1;
        }
    return c;
}
// the FCS as it goes on the wire: the CRC inverted, low byte first
static void append_fcs(std::vector<uint8_t> &f) {
    uint32_t c = ~crc32_raw(f.data(), f.size());
    for (int i = 0; i < 4; i++) f.push_back((c >> (8 * i)) & 0xff);
}

// ---------------------------------------------------------------------
// memory
// ---------------------------------------------------------------------
struct Access { uint32_t addr; bool wr; unsigned be; uint16_t data; uint64_t tick; };
static std::vector<uint16_t> mem(1 << 19);   // 1 MB of DAL words
static std::vector<Access> alog;
static int mem_lat = 1;                       // clocks before an answer
static int mem_cnt = -1;
static uint32_t err_addr = 0xffffffff;
static bool bus_be = false;                   // byte at an even address on DAL15..8

static uint16_t &w16(uint32_t a) { return mem[(a >> 1) & ((1 << 19) - 1)]; }
static void putb(uint32_t a, uint8_t v) {
    bool hi = (a & 1) ^ bus_be;
    uint16_t &w = w16(a);
    w = hi ? (uint16_t)((w & 0x00ff) | v << 8) : (uint16_t)((w & 0xff00) | v);
}
static uint8_t getb(uint32_t a) {
    bool hi = (a & 1) ^ bus_be;
    return hi ? w16(a) >> 8 : w16(a) & 0xff;
}

static void mem_service() {
    top->mem_done = 0; top->mem_err = 0;
    if (!top->mem_req) { mem_cnt = -1; return; }
    if (mem_cnt < 0) mem_cnt = mem_lat;
    if (mem_cnt > 0) { mem_cnt--; return; }
    uint32_t a = top->mem_addr;
    if (a == err_addr || a >= (1u << 20)) { top->mem_err = 1; mem_cnt = -1; return; }
    uint16_t &w = w16(a);
    Access acc{a, (bool)top->mem_wr, top->mem_be, 0, ticks};
    if (top->mem_wr) {
        if (top->mem_be & 1) w = (w & 0xff00) | (top->mem_wdata & 0x00ff);
        if (top->mem_be & 2) w = (w & 0x00ff) | (top->mem_wdata & 0xff00);
        acc.data = top->mem_wdata;
    } else {
        top->mem_rdata = w;
        acc.data = w;
    }
    alog.push_back(acc);
    top->mem_done = 1;
    mem_cnt = -1;
}

// ---------------------------------------------------------------------
// wire
// ---------------------------------------------------------------------
struct TxFrame { uint64_t start, end; std::vector<uint8_t> bits; };
static std::vector<TxFrame> txf;
static TxFrame cur;
static bool tena_prev;
// The SIA hears our own transmission: RENA follows TENA `echo_delay`
// ticks later and the bits come back on RX (the chip ignores them unless
// it is in external loopback).
static bool echo = true;
static bool echo_data = true;
static int echo_delay = 1;
static std::deque<std::pair<bool, bool>> tena_hist;   // (TENA, TX) per tick
static bool heartbeat = true;     // CLSN pulse after each transmission
static int hb_delay = 6, hb_len = 10, hb_left = -1, hb_on = 0;
static std::vector<int> coll_at;  // per attempt: bit at which CLSN rises (-1 none)
static int attempt;
static bool other_carrier;        // somebody else is sending
static bool force_clsn;           // a collision on the cable while we receive
static std::deque<uint8_t> rxq;   // bits to deliver on RX
static bool rx_active;
static int rx_tail;               // ticks of carrier left after the last bit
static bool echo_rena;

static void wire_inputs() {
    bool coll = false;
    if (top->tena && attempt - 1 < (int)coll_at.size() && coll_at[attempt - 1] >= 0 &&
        (int)cur.bits.size() >= coll_at[attempt - 1])
        coll = true;
    top->clsn = coll || hb_on || force_clsn;
    top->rena = echo_rena || rx_active || other_carrier;
}

static void wire_after_tick() {
    // what the transmitter put out on this tick
    if (top->tena) {
        if (!tena_prev) { cur = TxFrame{ticks, 0, {}}; attempt++; }
        cur.bits.push_back(top->tx);
    } else if (tena_prev) {
        cur.end = ticks;
        txf.push_back(cur);
        if (heartbeat) hb_left = hb_delay;
    }
    tena_hist.push_back({(bool)top->tena, (bool)top->tx});
    while ((int)tena_hist.size() > echo_delay) tena_hist.pop_front();
    echo_rena = echo && tena_hist.front().first;
    if (echo && echo_data && tena_hist.front().first) {
        rxq.push_back(tena_hist.front().second); rx_active = true; rx_tail = 1;
    }
    tena_prev = top->tena;
    if (hb_left > 0) hb_left--;
    else if (hb_left == 0) { hb_on = hb_len; hb_left = -1; }
    else if (hb_on > 0) hb_on--;
    if (rx_active && rxq.empty()) {
        if (rx_tail > 0) rx_tail--;
        else rx_active = false;
    }
}

// one core clock
static void clk1(bool tk, bool rclk) {
    top->tick = tk;
    top->rclk_en = 0;
    if (rclk && rx_active && !rxq.empty()) {
        top->rx = rxq.front(); rxq.pop_front(); top->rclk_en = 1;
    }
    wire_inputs();
    top->clk = 0; top->eval();
    mem_service();
    top->clk = 1; top->eval();
    top->reg_stb = 0; top->reg_cs = 0;
    top->mem_done = 0; top->mem_err = 0;
    if (tk) { ticks++; wire_after_tick(); }
    top->eval();
}
static void run(uint64_t n) {
    for (uint64_t i = 0; i < n; i++) { clk1(true, false); clk1(false, true); }
}

// ---------------------------------------------------------------------
// registers (one clock each; the bus cycle is am7990_bus's)
// ---------------------------------------------------------------------
enum { RDP = 0, RAP = 1 };
static void wr(int adr, uint16_t v) {
    top->reg_cs = 1; top->reg_stb = 1; top->reg_adr = adr; top->reg_read = 0; top->reg_din = v;
    clk1(false, false);
}
static uint16_t rd(int adr) {
    top->reg_cs = 1; top->reg_adr = adr; top->reg_read = 1; top->eval();
    uint16_t v = top->reg_dout;
    top->reg_stb = 1;
    clk1(false, false);
    return v;
}
static void wcsr(int n, uint16_t v) { wr(RAP, n); wr(RDP, v); }
static uint16_t rcsr(int n) { wr(RAP, n); return rd(RDP); }

// CSR0 bits (manual 1.9.2, p. 1-20)
enum { INIT = 1, STRT = 2, STOP = 4, TDMD = 8, TXON = 0x10, RXON = 0x20, INEA = 0x40,
       INTR = 0x80, IDON = 0x100, TINT = 0x200, RINT = 0x400, MERR = 0x800,
       MISS = 0x1000, CERR = 0x2000, BABL = 0x4000, ERR = 0x8000 };
// MODE (manual 1.9.3, p. 1-23)
enum { DRX = 1, DTX = 2, LOOP = 4, DTCR = 8, COLL = 0x10, DRTY = 0x20, INTL = 0x40,
       PROM = 0x8000 };
// TMD1/RMD1 (manual 1.9.4)
enum { OWN = 0x8000, DERR = 0x4000, STP = 0x200, ENP = 0x100,
       T_MORE = 0x1000, T_ONE = 0x800, T_DEF = 0x400,
       R_FRAM = 0x2000, R_OFLO = 0x1000, R_CRC = 0x800, R_BUFF = 0x400 };
// TMD3
enum { T3_BUFF = 0x8000, T3_UFLO = 0x4000, T3_LCOL = 0x1000, T3_LCAR = 0x800,
       T3_RTRY = 0x400 };

// ---------------------------------------------------------------------
// set-up
// ---------------------------------------------------------------------
static const uint32_t IB = 0x1000, TRING = 0x2000, RRING = 0x3000;
static const uint32_t TBUF = 0x10000, RBUF = 0x40000;
static const uint8_t MYADDR[6] = {0x08, 0x00, 0x2b, 0x12, 0x34, 0x56};
static int tlen_log, rlen_log;

static void reset_world() {
    txf.clear(); alog.clear(); rxq.clear();
    rx_active = false; other_carrier = false; force_clsn = false; echo = true; echo_data = true;
    echo_delay = 1; tena_hist.clear();
    heartbeat = true; hb_left = -1; hb_on = 0; coll_at.clear(); attempt = 0;
    mem_lat = 1; err_addr = 0xffffffff; tena_prev = false; echo_rena = false;
    std::fill(mem.begin(), mem.end(), 0);
}
static void hw_reset(uint16_t seed = 0xace1) {
    top->seed = seed;
    top->rst = 1;
    run(3);
    top->rst = 0;
    run(2);
}

static uint32_t tdesc(int i) { return TRING + 8 * i; }
static uint32_t rdesc(int i) { return RRING + 8 * i; }

// Build the initialization block (manual 1.9.3, p. 1-23): MODE, PADR
// with its first byte in bits 7..0, LADRF, the ring pointers with the
// length code in bits 15..13 of the high word.
static void build_ib(uint16_t mode, uint64_t ladrf, int tl, int rl) {
    tlen_log = tl; rlen_log = rl;
    w16(IB + 0) = mode;
    for (int i = 0; i < 3; i++) w16(IB + 2 + 2 * i) = MYADDR[2 * i] | MYADDR[2 * i + 1] << 8;
    for (int i = 0; i < 4; i++) w16(IB + 8 + 2 * i) = (ladrf >> (16 * i)) & 0xffff;
    w16(IB + 16) = RRING & 0xffff;
    w16(IB + 18) = (rl << 13) | (RRING >> 16);
    w16(IB + 20) = TRING & 0xffff;
    w16(IB + 22) = (tl << 13) | (TRING >> 16);
    // every receive descriptor owned by the chip, 256-byte buffers
    for (int i = 0; i < (1 << rl); i++) {
        uint32_t b = RBUF + 0x800 * i;
        w16(rdesc(i) + 0) = b & 0xffff;
        w16(rdesc(i) + 2) = OWN | (b >> 16);
        w16(rdesc(i) + 4) = 0xf000 | ((-256) & 0xfff);
        w16(rdesc(i) + 6) = 0;
    }
    for (int i = 0; i < (1 << tl); i++) {
        w16(tdesc(i) + 0) = 0; w16(tdesc(i) + 2) = 0; w16(tdesc(i) + 4) = 0xf000;
        w16(tdesc(i) + 6) = 0;
    }
}
static void set_rbuf(int i, uint32_t addr, int len, bool own = true) {
    w16(rdesc(i) + 0) = addr & 0xffff;
    w16(rdesc(i) + 2) = (own ? OWN : 0) | (addr >> 16);
    w16(rdesc(i) + 4) = 0xf000 | ((-len) & 0xfff);
    w16(rdesc(i) + 6) = 0;
}
static void set_tbuf(int i, uint32_t addr, const std::vector<uint8_t> &d, uint16_t flags) {
    for (size_t k = 0; k < d.size(); k++) putb(addr + k, d[k]);
    w16(tdesc(i) + 0) = addr & 0xffff;
    w16(tdesc(i) + 4) = 0xf000 | ((-(int)d.size()) & 0xfff);
    w16(tdesc(i) + 6) = 0;
    w16(tdesc(i) + 2) = flags | (addr >> 16);
}

static bool wait_csr0(uint16_t bits, uint64_t limit) {
    for (uint64_t i = 0; i < limit; i++) {
        top->reg_adr = 0; top->eval();
        if (top->reg_dout & bits) return true;
        run(1);
    }
    return false;
}

// STOP, CSR1..3, INIT, wait for IDON, then STRT (the order of
// manual figure 4-1 and of Linux 7990.c).
static bool init_start(uint16_t mode, uint64_t ladrf = 0, int tl = 2, int rl = 2,
                       uint16_t csr3 = 0, bool start = true, bool build = true) {
    if (build) build_ib(mode, ladrf, tl, rl);
    wcsr(0, STOP);
    wcsr(1, IB & 0xffff);
    wcsr(2, IB >> 16);
    wcsr(3, csr3);
    wcsr(0, INIT);
    bool ok = wait_csr0(IDON, 2000);
    if (start) wr(RDP, IDON | INEA | STRT);
    return ok;
}

static std::vector<uint8_t> frame(const uint8_t *dst, int len, uint8_t seed) {
    std::vector<uint8_t> f(len);
    for (int i = 0; i < len; i++) f[i] = (uint8_t)(seed + i * 7 + (i >> 3));
    memcpy(f.data(), dst, 6);
    memcpy(f.data() + 6, MYADDR, 6);
    return f;
}

// Decode what went out on TX: 62 bits of 1010..., then 11, then bytes
// LSB first (manual 1.8.8, p. 1-17).
static bool preamble_ok(const TxFrame &t) {
    if (t.bits.size() < 64) return false;
    for (int i = 0; i < 62; i++) if (t.bits[i] != ((i & 1) ? 0 : 1)) return false;
    return t.bits[62] == 1 && t.bits[63] == 1;
}
static std::vector<uint8_t> tx_bytes(const TxFrame &t) {
    std::vector<uint8_t> out;
    for (size_t i = 64; i + 8 <= t.bits.size(); i += 8) {
        uint8_t b = 0;
        for (int k = 0; k < 8; k++) b |= t.bits[i + k] << k;
        out.push_back(b);
    }
    return out;
}
static bool fcs_ok(const std::vector<uint8_t> &b) {
    // the CRC over data and FCS leaves this residue (Ethernet spec. App. C)
    return b.size() >= 4 && crc32_raw(b.data(), b.size()) == 0xdebb20e3u;
}

// Put a frame on the receive side: carrier, a preamble of `pre` bits of
// 1010..., the sync 11, the bytes LSB first, `dribble` extra bits.
static void send_rx(const std::vector<uint8_t> &f, int dribble = 0, int pre = 62) {
    for (int i = 0; i < pre; i++) rxq.push_back((i & 1) ? 0 : 1);
    rxq.push_back(1); rxq.push_back(1);
    for (uint8_t b : f) for (int k = 0; k < 8; k++) rxq.push_back((b >> k) & 1);
    for (int i = 0; i < dribble; i++) rxq.push_back(i & 1);
    rx_active = true; rx_tail = 1;
}
static void wait_rx_idle(uint64_t extra = 200) {
    for (int i = 0; i < 200000 && rx_active; i++) run(1);
    run(extra);
}
static bool wait_tx_frames(size_t n, uint64_t limit) {
    for (uint64_t i = 0; i < limit && txf.size() < n; i++) run(1);
    return txf.size() >= n;
}

// ---------------------------------------------------------------------
// tests
// ---------------------------------------------------------------------

static void test_registers() {
    printf("registers (manual 1.2, 1.9.1, 1.9.2)\n");
    reset_world();
    hw_reset();
    // RESET: CSR0 cleared but STOP set; CSR3 and RAP cleared (1.2, 1.9.1)
    ckv("CSR0 after RESET is 0004", rd(RDP), 0x0004);
    ckv("RAP after RESET is 0", rd(RAP), 0);
    ckv("CSR3 after RESET is 0", rcsr(3), 0);
    ck("/INTR released after RESET", !top->intr_pull);

    // RAP: bits 1..0 select, 15..2 read zero
    wr(RAP, 0xfffe);
    ckv("RAP keeps only CSR(1:0)", rd(RAP), 2);
    // CSR1: IADR(15:1), bit 0 zero; CSR2: IADR(23:16), 15..8 reserved;
    // CSR3: 15..3 reserved (1.9.2, pp. 1-22)
    wcsr(1, 0xabcd);
    wcsr(2, 0x5a3c);
    wcsr(3, 0xffff);
    ckv("CSR1 holds IADR 15..1, bit 0 reads 0", rcsr(1), 0xabcc);
    ckv("CSR2 holds IADR 23..16 only", rcsr(2), 0x003c);
    ckv("CSR3 holds BSWP ACON BCON only", rcsr(3), 0x0007);
    ck("CSR3 drives the bus layer's BSWP/ACON/BCON",
       top->csr3_bswp && top->csr3_acon && top->csr3_bcon);
    // the RAP latches: the next RDP access goes to the same CSR (1.3)
    ckv("RDP read twice reaches the same CSR", rd(RDP), 0x0007);

    // STOP clears CSR3 (1.9.2 CSR3) and every CSR0 bit but STOP
    wcsr(0, STOP);
    ckv("STOP clears CSR3", rcsr(3), 0);
    ckv("CSR0 after STOP is 0004", rcsr(0), 0x0004);

    // INEA cannot be set while STOP is set (Am79C90 B item 14: the Am7990)
    wcsr(0, INEA);
    ckv("INEA not set while stopped", rcsr(0) & INEA, 0);
    // writing 0 to STOP has no effect (1.9.2 STOP)
    wcsr(0, 0);
    ckv("writing 0 does not clear STOP", rcsr(0) & STOP, STOP);
    // reg_dout_oe is the read decode
    top->reg_cs = 1; top->reg_read = 1; top->eval();
    ck("dout_oe on a selected read", top->reg_dout_oe);
    top->reg_read = 0; top->eval();
    ck("no dout_oe on a write", !top->reg_dout_oe);
    top->reg_cs = 0; top->eval();
}

static void test_init() {
    printf("initialization (manual 1.4, 1.9.3)\n");
    reset_world();
    hw_reset();
    build_ib(0, 0, 2, 2);
    wcsr(0, STOP);
    wcsr(1, IB & 0xffff);
    wcsr(2, IB >> 16);
    alog.clear();
    wcsr(0, INIT);
    bool idon = wait_csr0(IDON, 2000);
    ck("IDON sets after INIT", idon);
    // 12 words, in order, from IADR (1.9.3: IADR+00 .. IADR+22)
    bool order = alog.size() == 12;
    for (size_t i = 0; order && i < 12; i++)
        order = alog[i].addr == IB + 2 * i && !alog[i].wr && alog[i].be == 3;
    ck("the initialization block is read as 12 words from IADR up", order);
    uint16_t c0 = rcsr(0);
    ckv("INIT stays set, STOP cleared, IDON and INTR set", c0 & (INIT | STOP | IDON | INTR),
        INIT | IDON | INTR);
    ckv("not started: TXON and RXON clear", c0 & (TXON | RXON), 0);
    ck("/INTR not pulled without INEA (1.9.2 INEA)", !top->intr_pull);
    // INEA may be set now (STOP is clear)
    wr(RDP, INEA);
    ck("/INTR pulled with INEA and IDON", top->intr_pull);
    // IDON is write-one-to-clear
    wr(RDP, INEA | IDON);
    c0 = rd(RDP);
    ckv("writing IDON clears it, and INTR with it", c0 & (IDON | INTR), 0);
    ck("/INTR released", !top->intr_pull);
    wr(RDP, INEA | STRT);
    c0 = rd(RDP);
    ckv("STRT turns on TXON and RXON with DTX=DRX=0", c0 & (TXON | RXON | STRT),
        TXON | RXON | STRT);
    // CSR1..3 are accessible only while stopped (1.9.1 RDP): a write
    // while running is ignored, so the bus layer's BSWP/ACON/BCON stay
    wcsr(3, 0x0007);
    ck("CSR3 write ignored while running",
       !top->csr3_bswp && !top->csr3_acon && !top->csr3_bcon);
    wcsr(0, STOP);

    // DRX and DTX: RXON/TXON stay off after STRT (1.9.3 MODE)
    ck("init with DRX DTX", init_start(DRX | DTX));
    c0 = rcsr(0);
    ckv("DRX DTX: TXON and RXON stay clear", c0 & (TXON | RXON), 0);
    ck("init with DTX only", init_start(DTX));
    ckv("DTX only: RXON on, TXON off", rcsr(0) & (TXON | RXON), RXON);
    // the write-one-to-clear flags ignore zeros (1.9.2)
    wcsr(0, STOP);
    build_ib(0, 0, 2, 2);
    wcsr(0, INIT);
    wait_csr0(IDON, 2000);
    wr(RDP, 0);
    ckv("writing 0 leaves IDON", rd(RDP) & IDON, IDON);
    // INEA together with INIT is allowed while stopped
    wcsr(0, STOP);
    wcsr(0, INIT | INEA);
    ckv("INEA set in the same write as INIT", rcsr(0) & INEA, INEA);
    wait_csr0(IDON, 2000);
    // INIT and STRT in one write: the block is read, then the chip starts
    // (manual 1.9.3: "INIT ... set before or concurrent with the STRT bit")
    wcsr(0, STOP);
    wcsr(0, INIT | STRT | INEA);
    wait_csr0(IDON, 2000);
    ckv("INIT|STRT together: IDON, then TXON and RXON", rcsr(0) & (IDON | TXON | RXON),
        IDON | TXON | RXON);
    // a second STOP while stopped still clears everything (B item 15)
    wcsr(0, STOP);
    ckv("STOP again: CSR0 0004", rcsr(0), 0x0004);
}

static void test_tx_basic() {
    printf("transmit (manual 1.8.4, 1.8.8)\n");
    reset_world();
    hw_reset();
    init_start(0);
    uint8_t dst[6] = {0x03, 0x11, 0x22, 0x33, 0x44, 0x55};
    auto f = frame(dst, 60, 0x40);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    bool got = wait_tx_frames(1, 4000);
    ck("a frame goes out after TDMD", got);
    if (!got) return;
    const TxFrame &t = txf[0];
    ck("preamble: 62 alternating bits then 11", preamble_ok(t));
    auto b = tx_bytes(t);
    ckv("bytes after the sync: data plus a 4-byte FCS", b.size(), 64);
    ck("the data bytes are the buffer's, in order, LSB first",
       b.size() >= 60 && memcmp(b.data(), f.data(), 60) == 0);
    auto g = f; append_fcs(g);
    ck("the FCS is the inverted CRC of the data", b == g);
    ckv("TENA lasts exactly the bits sent (no dribble)", (t.bits.size() - 64) % 8, 0);
    run(200);
    uint16_t t1 = w16(tdesc(0) + 2);
    ckv("TMD1: OWN cleared, STP ENP HADR kept, no errors", t1, STP | ENP | (TBUF >> 16));
    uint16_t c0 = rcsr(0);
    ckv("TINT set", c0 & TINT, TINT);
    ck("/INTR pulled for TINT with INEA", top->intr_pull);
    ckv("TMD3 not written without an error", w16(tdesc(0) + 6), 0);
    wr(RDP, TINT | INEA);
    ck("TINT write-one-to-clear releases /INTR", !top->intr_pull);
    ckv("no CERR with a heartbeat", rcsr(0) & CERR, 0);

    // half duplex: our own frame, heard back through the SIA while TENA
    // is up, is not received (1.8.8: reception is RENA "while TENA is
    // inactive"), even addressed to us
    reset_world();
    hw_reset();
    init_start(0);
    auto self = frame(MYADDR, 64, 0x44);
    set_tbuf(0, TBUF, self, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(300);
    ckv("own frame to our address: not received", w16(rdesc(0) + 2) & OWN, OWN);
    ckv("... no RINT", rcsr(0) & RINT, 0);
    set_tbuf(1, TBUF + 0x200, f, 0);

    // no TDMD: found by the 1.6 ms poll (1.8.4; 16000 TCLK ticks)
    set_tbuf(1, TBUF + 0x200, f, OWN | STP | ENP);
    txf.clear(); txf.push_back(TxFrame{});
    uint64_t t0 = ticks;
    alog.clear();
    bool got2 = wait_tx_frames(2, 40000);
    ck("without TDMD the frame still goes out", got2);
    if (got2) {
        long dt = (long)(txf[1].start - t0);
        ck("... within one 1.6 ms polling period", dt <= 16000 + 300);
    }
    // the polls are 16000 ticks apart: reads of TMD1 of the empty entry
    alog.clear();
    run(50000);
    std::vector<uint64_t> polls;
    for (auto &a : alog) if (!a.wr && a.addr == tdesc(2) + 2) polls.push_back(a.tick);
    ck("the transmit ring is polled while idle", polls.size() >= 3);
    if (polls.size() >= 3) ckv("polls are 1.6 ms (16000 TCLK) apart", polls[2] - polls[1], 16000);

    // DTCR: no FCS (1.9.3 MODE)
    reset_world();
    hw_reset();
    init_start(DTCR);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    ckv("DTCR: only the data goes out", txf.empty() ? 0 : tx_bytes(txf[0]).size(), 60);
}

static void test_tx_lanes() {
    printf("byte alignment and BSWP (manual 1.8.7, table 1-2)\n");
    for (int sw = 0; sw < 2; sw++) {
        reset_world();
        bus_be = sw;
        hw_reset();
        init_start(0, 0, 2, 2, sw ? 4 : 0);
        uint8_t dst[6] = {0x02, 1, 2, 3, 4, 5};
        auto f = frame(dst, 62, 0x11 + sw);
        // an odd start and an even length: a byte, words, a byte
        set_tbuf(0, TBUF + 1, f, OWN | STP | ENP);
        alog.clear();
        wr(RDP, INEA | TDMD);
        wait_tx_frames(1, 4000);
        auto b = txf.empty() ? std::vector<uint8_t>() : tx_bytes(txf[0]);
        ck(sw ? "BSWP=1: odd buffer sent as written" : "BSWP=0: odd buffer sent as written",
           b.size() == 66 && memcmp(b.data(), f.data(), 62) == 0);
        // the first data access is a byte at the odd address, on the lane
        // table 1-2 gives: DAL15..8 with BSWP=0, DAL7..0 with BSWP=1
        const Access *first = nullptr, *last = nullptr;
        int words = 0;
        for (auto &a : alog)
            if (!a.wr && a.addr >= TBUF && a.addr < TBUF + 0x100) {
                if (!first) first = &a;
                last = &a;
                if (a.be == 3) words++;
            }
        ck("first transfer is the odd byte", first && first->addr == TBUF + 1);
        ckv("... on the lane table 1-2 gives", first ? first->be : 0, sw ? 1 : 2);
        ckv("the 60 bytes between are 30 word transfers", words, 30);
        ck("last transfer is the byte at the even end", last && last->addr == TBUF + 62);
        ckv("... on the lane table 1-2 gives", last ? last->be : 0, sw ? 2 : 1);
    }
    bus_be = false;
}

static void test_tx_chain_skip_ring() {
    printf("transmit chaining, STP skip, ring wrap (1.8.4, 4.5.2)\n");
    reset_world();
    hw_reset();
    init_start(0, 0, 1, 2);       // a two-entry transmit ring
    uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
    auto f = frame(dst, 180, 0x21);
    std::vector<uint8_t> a(f.begin(), f.begin() + 110), b(f.begin() + 110, f.end());
    set_tbuf(1, TBUF + 0x400, b, OWN | ENP);
    set_tbuf(0, TBUF, a, OWN | STP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 8000);
    auto got = txf.empty() ? std::vector<uint8_t>() : tx_bytes(txf[0]);
    auto g = f; append_fcs(g);
    ck("two chained buffers go out as one frame with one FCS", got == g);
    run(300);
    ckv("first buffer handed back: OWN clear, STP kept", w16(tdesc(0) + 2), STP | (TBUF >> 16));
    ckv("last buffer: OWN clear, ENP kept", w16(tdesc(1) + 2), ENP | (TBUF >> 16));
    ckv("TINT", rcsr(0) & TINT, TINT);

    // the ring wraps: entry 0 again
    wr(RDP, TINT | INEA);
    set_tbuf(0, TBUF, a, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    ck("after the last entry the ring wraps to the first", wait_tx_frames(2, 8000));
    run(300);    // its status is written after TENA falls

    // an owned descriptor without STP is handed back, TINT, and skipped
    // (4.5.2), and the next one (with STP) goes
    wr(RDP, TINT | INEA);
    set_tbuf(1, TBUF + 0x400, b, OWN | ENP);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    alog.clear();
    wr(RDP, INEA | TDMD);
    bool g3 = wait_tx_frames(3, 20000);
    ck("a descriptor without STP is skipped and the next frame sent", g3);
    if (g3) ckv("... which is the STP one", tx_bytes(txf[2]).size(), 184);
    run(200);
    ckv("the skipped descriptor's OWN is cleared", w16(tdesc(1) + 2) & OWN, 0);
    ckv("TINT for the skip", rcsr(0) & TINT, TINT);
}

static void test_tx_errors() {
    printf("transmit errors: BUFF, UFLO (1.9.4 TMD3)\n");
    reset_world();
    hw_reset();
    init_start(0);
    uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
    auto f = frame(dst, 120, 0x31);
    // chained, but the next descriptor is not ours: BUFF and UFLO
    set_tbuf(1, TBUF + 0x400, f, ENP);
    set_tbuf(0, TBUF, f, OWN | STP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 8000);
    run(300);
    auto got = txf.empty() ? std::vector<uint8_t>() : tx_bytes(txf[0]);
    ck("BUFF: the first buffer goes out, truncated, without a good FCS",
       got.size() == 120 && memcmp(got.data(), f.data(), 120) == 0 && !fcs_ok(got));
    ckv("TMD3: BUFF and UFLO", w16(tdesc(0) + 6) & (T3_BUFF | T3_UFLO), T3_BUFF | T3_UFLO);
    ckv("TMD1: OWN clear, ERR", w16(tdesc(0) + 2) & (OWN | DERR), DERR);
    uint16_t c0 = rcsr(0);
    ckv("BUFF turns the transmitter off (TXON 0), TINT", c0 & (TXON | TINT), TINT);
    ckv("the receiver stays on", c0 & RXON, RXON);

    // memory too slow for the wire: UFLO
    reset_world();
    hw_reset();
    init_start(0);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(30);
    mem_lat = 40;            // 20 TCLK per transfer: 2 bytes need 16
    wait_tx_frames(1, 30000);
    mem_lat = 1;
    run(3000);
    ckv("UFLO in TMD3 (no BUFF)", w16(tdesc(0) + 6) & (T3_BUFF | T3_UFLO), T3_UFLO);
    ckv("UFLO: TXON off", rcsr(0) & TXON, 0);
    got = txf.empty() ? std::vector<uint8_t>() : tx_bytes(txf[0]);
    ck("the truncated frame has no FCS appended", got.size() < 124 && !fcs_ok(got));
}

static void test_collisions() {
    printf("collisions and backoff (manual 1.8.2)\n");
    reset_world();
    hw_reset();
    init_start(0);
    uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
    auto f = frame(dst, 80, 0x51);
    auto g = f; append_fcs(g);
    // one collision at bit 100 (inside the destination address)
    coll_at = {100};
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    bool two = wait_tx_frames(2, 200000);
    ck("a collision is followed by a second attempt", two);
    if (two) {
        // jam: the current byte is finished, then 32 more bits (1.8.2):
        // collision seen at bit 100 or 101 -> byte ends at bit 104
        size_t n = txf[0].bits.size();
        ck("the collided attempt ends 32 bits after its byte (+1 sync)",
           n >= 64 + 8 * 5 + 32 && n <= 64 + 8 * 5 + 32 + 1);
        ck("the retry is the whole frame again", tx_bytes(txf[1]) == g);
    }
    run(300);
    ckv("TMD1: ONE (exactly one retry), no ERR", w16(tdesc(0) + 2) & (T_ONE | T_MORE | DERR),
        T_ONE);
    ckv("no TMD3 for a success", w16(tdesc(0) + 6), 0);

    // two collisions: MORE
    reset_world();
    hw_reset();
    init_start(0);
    coll_at = {100, 40};          // the second one inside the preamble
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    bool three = wait_tx_frames(3, 400000);
    ck("two collisions, a third attempt", three);
    if (three) {
        // in the preamble: the preamble is finished, then the jam (1.8.2)
        ckv("collision in the preamble: 64 bits then 32 of jam",
            txf[1].bits.size(), 96);
    }
    run(300);
    ckv("TMD1: MORE", w16(tdesc(0) + 2) & (T_ONE | T_MORE), T_MORE);

    // 16 attempts then RTRY (1.8.2); TDR from RENA to CLSN
    reset_world();
    hw_reset();
    init_start(0);
    coll_at.assign(16, 200);
    echo_delay = 20;          // the carrier comes back 2.0 us after TENA
    uint8_t dst2[6] = {0x02, 4, 4, 4, 4, 4};
    auto f2 = frame(dst2, 80, 0x99);
    auto g2 = f2; append_fcs(g2);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    set_tbuf(1, TBUF + 0x400, f2, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(16, 4000000);
    run(400);
    // every one of the 16 is the first frame, cut by a collision
    bool all16 = txf.size() >= 16;
    for (size_t i = 0; all16 && i < 16; i++) {
        auto b = tx_bytes(txf[i]);
        if (txf[i].bits.size() > 300 || b.size() < 12 || memcmp(b.data(), f.data(), 12) != 0)
            all16 = false;
    }
    ck("16 collided attempts of the frame before giving up", all16);
    uint16_t t3 = w16(tdesc(0) + 6);
    ckv("TMD3: RTRY", t3 & T3_RTRY, T3_RTRY);
    // TDR counts from RENA (20 ticks after TENA) to CLSN (bit 200)
    ck("TDR counts TCLK from carrier to collision (about 180)",
       (t3 & 0x3ff) >= 177 && (t3 & 0x3ff) <= 183);
    ckv("TMD1: OWN clear, ERR", w16(tdesc(0) + 2) & (OWN | DERR), DERR);
    ckv("TINT", rcsr(0) & TINT, TINT);
    // the gaps: after the nth collision r slot times (512 bits),
    // r in [0, 2^min(n,10)) (1.8.2); the interpacket gap is the floor
    bool in_range = true, mult = true, nonzero = false;
    for (size_t i = 1; i < txf.size() && i < 16; i++) {
        long gap = (long)(txf[i].start - txf[i - 1].end);
        int k = i < 10 ? (int)i : 10;
        long maxg = ((1L << k) - 1) * 512 + 110;
        if (gap > maxg) in_range = false;
        if (gap > 110) {
            nonzero = true;
            long r = (gap + 256) / 512;
            if (labs(gap - r * 512) > 4) mult = false;
        }
    }
    ck("every backoff is within [0, 2^k) slot times", in_range);
    ck("backoffs longer than the gap are whole slot times", mult);
    ck("the backoff is not always zero", nonzero);
    // the second frame went out after the failure (1.8.2)
    bool g17 = wait_tx_frames(17, 20000);
    ck("after RTRY the next frame in the ring is sent", g17 && tx_bytes(txf[16]) == g2);

    // DRTY: one attempt only (1.9.3 MODE)
    reset_world();
    hw_reset();
    init_start(DRTY);
    coll_at = {150};
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 20000);
    run(2000);
    ckv("DRTY: one attempt", txf.size(), 1);
    ckv("DRTY: RTRY after one collision", w16(tdesc(0) + 6) & T3_RTRY, T3_RTRY);

    // late collision: after 64 bytes, no retry, LCOL (1.8.2)
    reset_world();
    hw_reset();
    init_start(0);
    auto big = frame(dst, 200, 0x61);
    coll_at = {64 + 8 * 100};
    set_tbuf(0, TBUF, big, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 20000);
    run(3000);
    ckv("late collision: one attempt only", txf.size(), 1);
    ckv("TMD3: LCOL", w16(tdesc(0) + 6) & (T3_LCOL | T3_RTRY), T3_LCOL);
    ckv("TMD1: ERR", w16(tdesc(0) + 2) & (OWN | DERR), DERR);
    // just inside the slot: a collision at data bit 500 is retried
    reset_world();
    hw_reset();
    init_start(0);
    coll_at = {64 + 500};
    set_tbuf(0, TBUF, big, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(2, 100000);
    ckv("a collision inside 64 bytes is retried", txf.size(), 2);
}

static void test_first_retry() {
    printf("the first retry waits 0 or 1 slot times (manual 1.8.2, k = 1)\n");
    reset_world();
    hw_reset(0x5a5a);
    init_start(0, 0, 3, 2);
    uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
    auto f = frame(dst, 64, 1);
    int waited = 0, early = 0, done = 0;
    for (int n = 0; n < 8; n++) {
        txf.clear(); attempt = 0; coll_at = {100};
        set_tbuf(n, TBUF + 0x100 * n, f, OWN | STP | ENP);
        wr(RDP, INEA | TDMD);
        if (!wait_tx_frames(2, 20000)) continue;
        done++;
        long gap = (long)(txf[1].start - txf[0].end);
        if (gap > 110 && gap < 512 + 110) waited++;
        if (gap <= 110) early++;
        run(300);
    }
    ckv("eight frames, each retried once", done, 8);
    ck("r = 1 (one slot) happens", waited > 0);
    ck("r = 0 happens", early > 0);
    ckv("r is never more than 1", waited + early, 8);
}

static void test_backoff_seed() {
    printf("backoff generator is seedable\n");
    long first[2];
    for (int s = 0; s < 2; s++) {
        reset_world();
        hw_reset(s ? 0x1234 : 0xbeef);
        init_start(0);
        uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
        auto f = frame(dst, 64, 1);
        coll_at.assign(5, 100);
        set_tbuf(0, TBUF, f, OWN | STP | ENP);
        wr(RDP, INEA | TDMD);
        wait_tx_frames(6, 200000);
        long sum = 0;
        for (size_t i = 1; i < txf.size(); i++) sum = sum * 7 + (long)(txf[i].start - txf[i - 1].end);
        first[s] = sum;
    }
    ck("two seeds give two different backoff sequences", first[0] != first[1]);
}

static void test_tx_line() {
    printf("carrier, heartbeat, babble, gap, deferral (1.8.2, 1.8.8, 1.9.2)\n");
    uint8_t dst[6] = {0x02, 9, 8, 7, 6, 5};
    auto f = frame(dst, 64, 0x71);
    // no carrier echoed: LCAR, not retried (TMD3 LCAR)
    reset_world();
    hw_reset();
    init_start(0);
    echo = false;
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(3000);
    ckv("LCAR: sent once, not retried", txf.size(), 1);
    ckv("TMD3: LCAR", w16(tdesc(0) + 6) & T3_LCAR, T3_LCAR);
    ckv("TMD1: ERR", w16(tdesc(0) + 2) & DERR, DERR);

    // no heartbeat: CERR, which is in ERR but does not interrupt
    reset_world();
    hw_reset();
    init_start(0);
    heartbeat = false;
    wr(RDP, INEA);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(100);
    uint16_t c0 = rcsr(0);
    ckv("no heartbeat: CERR and ERR", c0 & (CERR | ERR), CERR | ERR);
    wr(RDP, TINT | INEA);
    c0 = rd(RDP);
    ckv("CERR alone does not set INTR", c0 & INTR, 0);
    ck("... nor pull /INTR", !top->intr_pull);
    wr(RDP, CERR | INEA);
    ckv("CERR is write-one-to-clear, and ERR with it", rd(RDP) & (CERR | ERR), 0);
    // a heartbeat 15 TCLK after TENA (inside the 2.0 us window) is enough
    reset_world();
    hw_reset();
    init_start(0);
    hb_delay = 15;
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(100);
    ckv("heartbeat 1.5 us after TENA: no CERR", rcsr(0) & CERR, 0);
    hb_delay = 6;

    // babble: 1519 bytes counting the FCS (Am79C90: excluding preamble
    // and SFD); 1518 is the largest legal frame
    for (int n = 1514; n <= 1515; n++) {
        reset_world();
        hw_reset();
        init_start(0);
        auto big = frame(dst, n, 3);
        set_tbuf(0, TBUF, big, OWN | STP | ENP);
        wr(RDP, INEA | TDMD);
        wait_tx_frames(1, 30000);
        run(100);
        c0 = rcsr(0);
        if (n == 1514) ckv("1518 bytes on the wire: no BABL", c0 & BABL, 0);
        else {
            ckv("1519 bytes on the wire: BABL, ERR, INTR", c0 & (BABL | ERR | INTR),
                BABL | ERR | INTR);
            auto b = txf.empty() ? std::vector<uint8_t>() : tx_bytes(txf[0]);
            ck("babble does not stop the frame", b.size() == 1519 && fcs_ok(b));
            wr(RDP, TINT | BABL | INEA);
            ckv("BABL is write-one-to-clear", rd(RDP) & (BABL | ERR), 0);
        }
    }

    // back to back: the interpacket gap is 9.6 to 10.6 us (1.8.8)
    reset_world();
    hw_reset();
    init_start(0);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    set_tbuf(1, TBUF + 0x200, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(2, 10000);
    if (txf.size() >= 2) {
        long gap = (long)(txf[1].start - txf[0].end);
        ck("back-to-back gap is 96 to 106 TCLK", gap >= 96 && gap <= 106);
    } else ck("two back-to-back frames", false);

    // deferral: somebody else's carrier holds us off; then the gap;
    // DEF in TMD1 (1.8.8, 1.9.4)
    reset_world();
    hw_reset();
    init_start(0);
    other_carrier = true;
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(1000);
    ckv("nothing is sent while RENA is up", txf.size(), 0);
    other_carrier = false;
    uint64_t t0 = ticks;
    wait_tx_frames(1, 4000);
    long d0 = txf.empty() ? -1 : (long)(txf[0].start - t0);
    ck("transmission starts 9.6 to 10.6 us after the carrier drops", d0 >= 96 && d0 <= 107);
    run(200);
    ckv("TMD1: DEF", w16(tdesc(0) + 2) & T_DEF, T_DEF);
    // two-part deferral after a receive (Am79C90 B item 7b: the Am7990's
    // part 1 is 4.1 us): carrier in part 1 restarts the gap, in part 2 not
    reset_world();
    hw_reset();
    init_start(0);
    other_carrier = true;
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(500);
    other_carrier = false; run(20);           // 2.0 us: in part 1
    other_carrier = true;  run(10);
    other_carrier = false;
    t0 = ticks;
    wait_tx_frames(1, 4000);
    d0 = txf.empty() ? -1 : (long)(txf[0].start - t0);
    ck("carrier inside part 1 restarts the whole gap", d0 >= 96 && d0 <= 107);
    reset_world();
    hw_reset();
    init_start(0);
    other_carrier = true;
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(500);
    other_carrier = false; run(60);           // 6.0 us: in part 2
    t0 = ticks - 60;
    other_carrier = true;
    wait_tx_frames(1, 4000);
    other_carrier = false;
    d0 = txf.empty() ? -1 : (long)(txf[0].start - t0);
    ck("carrier inside part 2 does not hold off the transmission", d0 >= 96 && d0 <= 107);
}

// ---- receive ----

static int rx_setup(uint16_t mode, uint64_t ladrf = 0, uint16_t csr3 = 0) {
    reset_world();
    bus_be = csr3 & 4;
    hw_reset();
    return init_start(mode, ladrf, 2, 2, csr3);
}

static void test_rx_basic() {
    printf("receive (manual 1.8.4, 1.8.8, 1.9.4)\n");
    rx_setup(0);
    auto f = frame(MYADDR, 70, 0x81);
    append_fcs(f);
    send_rx(f);
    wait_rx_idle(300);
    uint16_t r1 = w16(rdesc(0) + 2);
    ckv("RMD1: OWN clear, STP ENP, no error, HADR kept", r1, STP | ENP | (RBUF >> 16));
    ckv("RMD3: MCNT is the whole frame with its FCS", w16(rdesc(0) + 6), 74);
    bool same = true;
    for (int i = 0; i < 74; i++) if (getb(RBUF + i) != f[i]) same = false;
    ck("the buffer holds the frame and its FCS", same);
    uint16_t c0 = rcsr(0);
    ckv("RINT and INTR", c0 & (RINT | INTR), RINT | INTR);
    ck("/INTR pulled", top->intr_pull);
    ckv("the next descriptor is untouched", w16(rdesc(1) + 2) & OWN, OWN);
    // the second frame goes to the second descriptor
    wr(RDP, RINT | INEA);
    ckv("RINT is write-one-to-clear", rd(RDP) & (RINT | INTR), 0);
    auto f2 = frame(MYADDR, 64, 0x91);
    append_fcs(f2);
    run(200);
    send_rx(f2);
    wait_rx_idle(300);
    ckv("second frame in descriptor 1", w16(rdesc(1) + 2), STP | ENP | (RBUF >> 16));
    ckv("its MCNT", w16(rdesc(1) + 6), 68);
    ck("its data", getb(RBUF + 0x800 + 12) == f2[12] && getb(RBUF + 0x800 + 67) == f2[67]);

    // a bad FCS: CRC and ERR; with dribbling bits FRAM too (1.8.8)
    wr(RDP, RINT | INEA);
    auto f3 = frame(MYADDR, 70, 0xa1);
    append_fcs(f3);
    f3[30] ^= 0x10;
    run(200);
    send_rx(f3);
    wait_rx_idle(300);
    ckv("bad FCS: CRC and ERR, ENP", w16(rdesc(2) + 2) & (DERR | R_CRC | R_FRAM | ENP | OWN),
        DERR | R_CRC | ENP);
    run(200);
    send_rx(f3, 3);
    wait_rx_idle(300);
    ckv("bad FCS and 3 dribbling bits: FRAM as well",
        w16(rdesc(3) + 2) & (DERR | R_CRC | R_FRAM), DERR | R_CRC | R_FRAM);
    // dribbling bits with a good FCS: no error (1.8.8 rule 1)
    rx_setup(0);
    auto f4 = frame(MYADDR, 70, 0xb1);
    append_fcs(f4);
    send_rx(f4, 5);
    wait_rx_idle(300);
    ckv("good FCS and 5 dribbling bits: no FRAM, no CRC",
        w16(rdesc(0) + 2) & (DERR | R_CRC | R_FRAM | ENP), ENP);
    ckv("MCNT counts whole bytes only", w16(rdesc(0) + 6), 74);
}

static void test_rx_filter() {
    printf("address recognition (manual 1.8.1, 1.9.3, appendix B)\n");
    // not ours: nothing written, no RINT
    rx_setup(0);
    uint8_t other[6] = {0x08, 0x00, 0x2b, 0x12, 0x34, 0x57};
    auto f = frame(other, 70, 1); append_fcs(f);
    send_rx(f);
    wait_rx_idle(300);
    ckv("another station's address: descriptor untouched", w16(rdesc(0) + 2) & OWN, OWN);
    ckv("... and no RINT", rcsr(0) & RINT, 0);
    uint8_t other0[6] = {0x0a, 0x00, 0x2b, 0x12, 0x34, 0x56};   // first byte differs
    auto f0 = frame(other0, 70, 1); append_fcs(f0);
    run(100);
    send_rx(f0);
    wait_rx_idle(300);
    ckv("an address differing in its first byte: refused", w16(rdesc(0) + 2) & OWN, OWN);
    // broadcast: always (1.9.3 LADRF), even with an empty filter
    uint8_t bc[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    auto fb = frame(bc, 70, 2); append_fcs(fb);
    run(100);
    send_rx(fb);
    wait_rx_idle(300);
    ckv("broadcast accepted with LADRF all zeroes", w16(rdesc(0) + 2) & (OWN | ENP), ENP);
    // promiscuous
    rx_setup(PROM);
    send_rx(f);
    wait_rx_idle(300);
    ckv("PROM: another station's frame accepted", w16(rdesc(0) + 2) & (OWN | ENP), ENP);

    // the logical address filter: appendix B's table gives, for each of
    // the 64 filter bits, a destination address that hashes to it. The
    // address is printed as 12 hex digits with the first byte on the
    // wire at the right ("0000 0000 0085": first byte 85, then zeroes).
    static const uint8_t tbl[64] = {
        0x85, 0xA5, 0xE5, 0xC5, 0x45, 0x65, 0x25, 0x05, 0x2B, 0x0B, 0x4B, 0x6B, 0xEB, 0xCB, 0x8B, 0xBB,
        0xC7, 0xE7, 0xA7, 0x87, 0x07, 0x27, 0x67, 0x47, 0x69, 0x49, 0x09, 0x29, 0xA9, 0x89, 0xC9, 0xE9,
        0x21, 0x01, 0x41, 0x71, 0xE1, 0xC1, 0x81, 0xA1, 0x8F, 0xBF, 0xEF, 0xCF, 0x4F, 0x6F, 0x2F, 0x0F,
        0x63, 0x43, 0x03, 0x23, 0xA3, 0x83, 0xC3, 0xE3, 0xCD, 0xED, 0xAD, 0x8D, 0x0D, 0x2D, 0x6D, 0x4D};
    // first, the testbench's own CRC agrees with the table (so the table
    // and the hash rule "top 6 bits of the CRC" are read right)
    bool agree = true;
    for (int i = 0; i < 64; i++) {
        uint8_t a[6] = {tbl[i], 0, 0, 0, 0, 0};
        if ((crc32_raw(a, 6) >> 26) != (unsigned)i) agree = false;
    }
    ck("appendix B table matches CRC bits 31..26 of the address", agree);
    int acc_ok = 0, rej_ok = 0;
    for (int i = 0; i < 64; i++) {
        for (int on = 0; on < 2; on++) {
            uint64_t lf = on ? (1ull << i) : ~(1ull << i);
            rx_setup(0, lf);
            uint8_t d[6] = {tbl[i], 0, 0, 0, 0, 0};
            auto fl = frame(d, 64, (uint8_t)i); append_fcs(fl);
            send_rx(fl);
            wait_rx_idle(150);
            bool got = !(w16(rdesc(0) + 2) & OWN);
            if (on && got) acc_ok++;
            if (!on && !got) rej_ok++;
        }
    }
    ckv("each table address is accepted with only its filter bit set", acc_ok, 64);
    ckv("... and refused with every other bit set", rej_ok, 64);
    // a physical (multicast bit 0) address never goes through the filter
    rx_setup(0, ~0ull);
    uint8_t ph[6] = {0x84, 0, 0, 0, 0, 0};
    auto fp = frame(ph, 64, 9); append_fcs(fp);
    send_rx(fp);
    wait_rx_idle(150);
    ckv("an individual address is not hashed", w16(rdesc(0) + 2) & OWN, OWN);
}

static void test_rx_buffers() {
    printf("receive buffers: chaining, BUFF, MISS, runt, OFLO (1.8.4, 1.9.4)\n");
    // chaining: 256-byte buffers, a 400-byte frame
    rx_setup(0);
    auto f = frame(MYADDR, 396, 0x13); append_fcs(f);
    send_rx(f);
    wait_rx_idle(400);
    ckv("first buffer: OWN clear, STP, no ENP, no error", w16(rdesc(0) + 2),
        STP | (RBUF >> 16));
    ckv("second buffer: ENP, no STP", w16(rdesc(1) + 2), ENP | (RBUF >> 16));
    ckv("MCNT in the last descriptor is the whole frame", w16(rdesc(1) + 6), 400);
    bool same = true;
    for (int i = 0; i < 256; i++) if (getb(RBUF + i) != f[i]) same = false;
    for (int i = 256; i < 400; i++) if (getb(RBUF + 0x800 + i - 256) != f[i]) same = false;
    ck("the frame is split across the two buffers", same);
    ckv("one RINT", rcsr(0) & RINT, RINT);

    // chaining needed, the next buffer not ours: BUFF (1.9.4 RMD1)
    rx_setup(0);
    set_rbuf(1, RBUF + 0x800, 256, false);
    send_rx(f);
    wait_rx_idle(400);
    ckv("BUFF and ERR in the first descriptor, OWN clear, STP, no ENP",
        w16(rdesc(0) + 2) & (OWN | DERR | R_BUFF | STP | ENP), DERR | R_BUFF | STP);
    ckv("RINT for the failure", rcsr(0) & RINT, RINT);
    ckv("the unowned descriptor is untouched", w16(rdesc(1) + 2), RBUF >> 16);

    // no buffer at all: MISS (1.9.2), with an interrupt
    reset_world();
    hw_reset();
    build_ib(0, 0, 2, 2);
    for (int i = 0; i < 4; i++) set_rbuf(i, RBUF + 0x800 * i, 256, false);
    init_start(0, 0, 2, 2, 0, true, false);
    auto g = frame(MYADDR, 70, 0x23); append_fcs(g);
    send_rx(g);
    wait_rx_idle(300);
    uint16_t c0 = rcsr(0);
    ckv("MISS, ERR, INTR", c0 & (MISS | ERR | INTR), MISS | ERR | INTR);
    ckv("no RINT", c0 & RINT, 0);
    wr(RDP, MISS | INEA);
    ckv("MISS is write-one-to-clear", rd(RDP) & (MISS | ERR), 0);
    // give a buffer back: the next frame is received
    set_rbuf(0, RBUF, 256, true);
    run(17000);          // one polling period finds it
    send_rx(g);
    wait_rx_idle(300);
    ckv("after the host gives a buffer the next frame lands", w16(rdesc(0) + 2) & (OWN | ENP),
        ENP);

    // runt: under 64 bytes is discarded and the buffer used again (1.8.8)
    rx_setup(0);
    auto r = frame(MYADDR, 50, 0x33); append_fcs(r);     // 54 bytes
    send_rx(r);
    wait_rx_idle(300);
    ckv("runt: descriptor still owned", w16(rdesc(0) + 2) & OWN, OWN);
    ckv("runt: no RINT", rcsr(0) & RINT, 0);
    auto r63 = frame(MYADDR, 59, 0x3b); append_fcs(r63); // 63 bytes: still a runt
    run(100);
    send_rx(r63);
    wait_rx_idle(300);
    ckv("63 bytes with the FCS is a runt too", w16(rdesc(0) + 2) & OWN, OWN);
    auto ok = frame(MYADDR, 60, 0x43); append_fcs(ok);   // 64 bytes: legal
    run(100);
    send_rx(ok);
    wait_rx_idle(300);
    ckv("the next frame (64 bytes) goes in the same buffer", w16(rdesc(0) + 2) & (OWN | ENP), ENP);
    ckv("... MCNT 64", w16(rdesc(0) + 6), 64);
    ck("... overwriting the runt's data", getb(RBUF + 20) == ok[20]);

    // memory too slow: the FIFO overflows, OFLO with ENP clear (1.9.4)
    rx_setup(0);
    mem_lat = 60;
    auto big = frame(MYADDR, 200, 0x53); append_fcs(big);
    send_rx(big);
    wait_rx_idle(4000);
    mem_lat = 1;
    run(5000);
    ckv("OFLO and ERR, ENP clear, OWN clear", w16(rdesc(0) + 2) & (OWN | DERR | R_OFLO | ENP),
        DERR | R_OFLO);
    ckv("RINT", rcsr(0) & RINT, RINT);
}

static void test_rx_ring() {
    printf("receive ring of two entries wraps (manual 1.9.3 RLEN)\n");
    reset_world();
    hw_reset();
    init_start(0, 0, 2, 1);
    for (int n = 0; n < 3; n++) {
        if (n == 2) set_rbuf(0, RBUF + 0x1000, 256);    // the host gives entry 0 back
        auto f = frame(MYADDR, 70, (uint8_t)(0x10 * n)); append_fcs(f);
        send_rx(f);
        wait_rx_idle(300);
        run(17000);
    }
    ckv("the third frame is in entry 0 again", w16(rdesc(0) + 2) & (OWN | ENP), ENP);
    ck("... in the buffer the host gave back", getb(RBUF + 0x1000 + 12) == (uint8_t)(0x20 + 12 * 7 + 1));
    ckv("the word after the ring is not touched", w16(rdesc(2) + 2), 0);
}

static void test_rx_lanes() {
    printf("receive byte alignment (manual 1.8.7, table 1-2)\n");
    for (int sw = 0; sw < 2; sw++) {
        reset_world();
        bus_be = sw;
        hw_reset();
        build_ib(0, 0, 2, 2);
        set_rbuf(0, RBUF + 3, 256);
        init_start(0, 0, 2, 2, sw ? 4 : 0, true, false);
        auto f = frame(MYADDR, 67, 0x63); append_fcs(f);   // 71 bytes
        alog.clear();
        send_rx(f);
        wait_rx_idle(300);
        bool same = true;
        for (int i = 0; i < 71; i++) if (getb(RBUF + 3 + i) != f[i]) same = false;
        ck(sw ? "BSWP=1: odd buffer holds the frame" : "BSWP=0: odd buffer holds the frame",
           same);
        ck("the bytes either side of the buffer are untouched",
           getb(RBUF + 2) == 0 && getb(RBUF + 3 + 71) == 0);
        const Access *first = nullptr;
        for (auto &a : alog) if (a.wr && a.addr >= RBUF && a.addr < RBUF + 0x200) { first = &a; break; }
        ckv("first write is a byte at the odd address on table 1-2's lane",
            first ? (first->addr << 4 | first->be) : 0, ((RBUF + 3) << 4) | (sw ? 1 : 2));
    }
    bus_be = false;
}

static void test_rx_blind() {
    printf("receive blinding (manual 1.8.8; Am79C90 B item 7)\n");
    // a frame whose carrier rises 1.0 us after our TENA falls, with a full
    // preamble: the 4.1 us window passes, the chip looks for the sync 8
    // bit times later and still finds it (manual p. 1-18)
    rx_setup(0);
    uint8_t dst[6] = {0x02, 1, 1, 1, 1, 1};
    auto t = frame(dst, 64, 1);
    set_tbuf(0, TBUF, t, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(10);
    auto f = frame(MYADDR, 70, 0x73); append_fcs(f);
    send_rx(f);
    wait_rx_idle(300);
    ckv("frame starting inside the window after a transmit is received",
        w16(rdesc(0) + 2) & (OWN | ENP | DERR), ENP);
    // after a receive, a carrier inside the 4.1 us window: not received
    wr(RDP, RINT | INEA);
    send_rx(f);
    wait_rx_idle(0);
    run(15);
    send_rx(f);
    wait_rx_idle(300);
    ckv("a frame 1.5 us after a receive is not received",
        w16(rdesc(2) + 2) & OWN, OWN);
    // and one after the window is
    run(50);
    send_rx(f);
    wait_rx_idle(300);
    ckv("... and the next one, after the window, is", w16(rdesc(2) + 2) & (OWN | ENP), ENP);
}

static void test_rx_preamble() {
    printf("start of frame: sync at least 8 bits after RENA (manual 1.8.8)\n");
    rx_setup(0);
    auto f = frame(MYADDR, 70, 0x37); append_fcs(f);
    send_rx(f, 0, 4);          // only 4 bits of preamble before the sync
    wait_rx_idle(300);
    ckv("a sync 4 bits after RENA is not seen: frame lost", w16(rdesc(0) + 2) & OWN, OWN);
    run(100);
    send_rx(f, 0, 10);         // 10 bits: enough
    wait_rx_idle(300);
    ckv("a sync 10 bits after RENA is seen", w16(rdesc(0) + 2) & (OWN | ENP | DERR), ENP);
    // inside the 4.1 us after our transmission: a frame with only 30
    // bits of preamble, starting 1.0 us after TENA, has fewer than 8
    // left after the window, and is lost (manual p. 1-18)
    rx_setup(0);
    uint8_t dst[6] = {0x02, 1, 1, 1, 1, 1};
    auto t = frame(dst, 64, 1);
    set_tbuf(0, TBUF, t, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 4000);
    run(10);
    send_rx(f, 0, 30);
    wait_rx_idle(300);
    ckv("short preamble inside the window after a transmit: lost", w16(rdesc(0) + 2) & OWN, OWN);
}

static void test_rx_collision() {
    printf("collision during reception (manual 1.8.2)\n");
    rx_setup(0);
    auto f = frame(MYADDR, 70, 0x83); append_fcs(f);
    send_rx(f);
    run(64 + 8 * 30);          // 30 bytes in
    force_clsn = true;         // RENA stays up: CLSN is what ends it
    run(4);
    force_clsn = false;
    rxq.clear(); rx_active = false;
    run(500);
    ckv("collision 30 bytes in: discarded as a runt", w16(rdesc(0) + 2) & OWN, OWN);
    ckv("no RINT", rcsr(0) & RINT, 0);
    // after 64 bytes: a truncated frame is written, with a CRC error; the
    // rest of the carrier is not received (manual 1.8.2)
    rx_setup(0);
    set_rbuf(0, RBUF, 256);
    auto g = frame(MYADDR, 196, 0x87); append_fcs(g);
    send_rx(g);
    run(64 + 8 * 100);         // 100 bytes in
    force_clsn = true;
    run(4);
    force_clsn = false;        // the rest of the frame keeps coming
    wait_rx_idle(400);
    uint16_t m = w16(rdesc(0) + 6);
    ck("late receive collision: the frame is cut where CLSN came (about 100 bytes)",
       m >= 99 && m <= 102);
    ckv("... written with ENP and a CRC error", w16(rdesc(0) + 2) & (OWN | ENP | R_CRC | DERR),
        ENP | R_CRC | DERR);
}

static void test_loopback() {
    printf("loopback (manual 1.8.3, 4.3)\n");
    // internal, DTCR=0: the CRC is generated and stored, not checked
    rx_setup(LOOP | INTL);
    auto f = frame(MYADDR, 32, 0x93);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(1500);
    ckv("internal loopback: nothing on TENA", txf.size(), 0);
    ckv("the frame is received: ENP, no error", w16(rdesc(0) + 2) & (OWN | ENP | DERR), ENP);
    ckv("36 bytes stored: data and the generated CRC", w16(rdesc(0) + 6), 36);
    auto g = f; append_fcs(g);
    bool same = true;
    for (int i = 0; i < 36; i++) if (getb(RBUF + i) != g[i]) same = false;
    ck("the stored CRC is the frame's FCS", same);
    ckv("TMD1 returned without error", w16(tdesc(0) + 2) & (OWN | DERR), 0);
    ckv("RINT and TINT", rcsr(0) & (RINT | TINT), RINT | TINT);

    // internal, DTCR=1: the host's CRC goes out and is checked (4.3.3)
    rx_setup(LOOP | INTL | DTCR);
    auto h = frame(MYADDR, 28, 0xa3); append_fcs(h);
    set_tbuf(0, TBUF, h, OWN | STP | ENP);
    auto bad = h; bad[29] ^= 0xff;
    set_tbuf(1, TBUF + 0x100, bad, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(3000);
    ckv("DTCR=1, good host CRC: no CRC error", w16(rdesc(0) + 2) & (OWN | ENP | DERR | R_CRC),
        ENP);
    ckv("... 32 bytes (no CRC added)", w16(rdesc(0) + 6), 32);
    ckv("DTCR=1, bad host CRC: CRC error", w16(rdesc(1) + 2) & (OWN | ENP | DERR | R_CRC),
        ENP | DERR | R_CRC);

    // COLL: a forced collision on every attempt, 16 attempts, RTRY (4.3.4)
    rx_setup(LOOP | INTL | COLL);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    for (int i = 0; i < 4000000 && (w16(tdesc(0) + 2) & OWN); i += 1000) run(1000);
    run(200);
    ckv("COLL: RTRY in TMD3", w16(tdesc(0) + 6) & T3_RTRY, T3_RTRY);
    ckv("COLL: nothing received", w16(rdesc(0) + 2) & OWN, OWN);

    // internal loopback to an address the filter refuses: LCAR, and later
    // frames are handed back with LCAR and not sent (4.3.1)
    rx_setup(LOOP | INTL);
    uint8_t oth[6] = {0x02, 7, 7, 7, 7, 7};
    auto o = frame(oth, 32, 0xb3);
    set_tbuf(0, TBUF, o, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(1500);
    ckv("non-matching internal loopback: LCAR", w16(tdesc(0) + 6) & T3_LCAR, T3_LCAR);
    set_tbuf(1, TBUF + 0x100, f, OWN | STP | ENP);
    alog.clear();
    wr(RDP, INEA | TDMD);
    run(1500);
    ckv("the next frame comes back with LCAR", w16(tdesc(1) + 6) & T3_LCAR, T3_LCAR);
    ckv("... with OWN clear", w16(tdesc(1) + 2) & OWN, 0);
    bool dma = false;
    for (auto &a : alog) if (!a.wr && a.addr >= TBUF && a.addr < TBUF + 0x200) dma = true;
    ck("... and its data never read", !dma);
    ckv("... nor received", w16(rdesc(0) + 2) & OWN, OWN);

    // external loopback: out on TX and back on RX through the cable
    rx_setup(LOOP);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(2000);
    ckv("external loopback: the frame is on TX", txf.size(), 1);
    ckv("... and received, with the generated CRC", w16(rdesc(0) + 2) & (OWN | ENP | DERR), ENP);
    ckv("... 36 bytes", w16(rdesc(0) + 6), 36);
    // multicast in external loopback works only with DTCR=1 (4.3.2):
    // the CRC logic makes the FCS while DTCR=0 and cannot hash
    uint8_t mc[6] = {0x85, 0, 0, 0, 0, 0};          // appendix B: bit 0
    rx_setup(LOOP, 1);
    auto m = frame(mc, 28, 0xc3);
    set_tbuf(0, TBUF, m, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(2000);
    ckv("external loopback, DTCR=0: a multicast frame is not received",
        w16(rdesc(0) + 2) & OWN, OWN);
    rx_setup(LOOP | DTCR, 1);
    append_fcs(m);
    set_tbuf(0, TBUF, m, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    run(2000);
    ckv("external loopback, DTCR=1: it is", w16(rdesc(0) + 2) & (OWN | ENP | DERR), ENP);
}

static void test_merr() {
    printf("memory error (manual 1.9.2 MERR)\n");
    rx_setup(0);
    uint8_t dst[6] = {0x02, 1, 1, 1, 1, 1};
    auto f = frame(dst, 64, 1);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    err_addr = TBUF;
    wr(RDP, INEA | TDMD);
    run(2000);
    uint16_t c0 = rcsr(0);
    ckv("MERR, ERR, INTR", c0 & (MERR | ERR | INTR), MERR | ERR | INTR);
    ckv("transmitter and receiver off", c0 & (TXON | RXON), 0);
    ck("/INTR pulled", top->intr_pull);
    ckv("nothing went out on a frame that could not be read", txf.size(), 0);
    wr(RDP, MERR | INEA);
    ckv("MERR is write-one-to-clear", rd(RDP) & (MERR | ERR | INTR), 0);
    // a failed initialization: no IDON
    reset_world();
    hw_reset();
    build_ib(0, 0, 2, 2);
    err_addr = IB + 6;
    wcsr(0, STOP);
    wcsr(1, IB & 0xffff); wcsr(2, IB >> 16);
    wcsr(0, INIT);
    run(500);
    c0 = rcsr(0);
    ckv("MERR during INIT: MERR set, no IDON", c0 & (MERR | IDON), MERR);
}

static void test_tx_4096() {
    printf("buffer length 0 is 4096 (Am79C90 B item 6: the Am7990)\n");
    reset_world();
    hw_reset();
    init_start(0);
    uint8_t dst[6] = {0x02, 1, 1, 1, 1, 1};
    auto f = frame(dst, 4096, 5);
    set_tbuf(0, TBUF, f, OWN | STP | ENP);
    wr(RDP, INEA | TDMD);
    wait_tx_frames(1, 40000);
    ckv("BCNT 0 sends 4096 bytes (and the FCS)", txf.empty() ? 0 : tx_bytes(txf[0]).size(), 4100);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vam7990;
    top->reg_cs = 0; top->reg_stb = 0; top->mem_done = 0; top->mem_err = 0;
    test_registers();
    test_init();
    test_tx_basic();
    test_tx_lanes();
    test_tx_chain_skip_ring();
    test_tx_errors();
    test_collisions();
    test_first_retry();
    test_backoff_seed();
    test_tx_line();
    test_rx_basic();
    test_rx_filter();
    test_rx_buffers();
    test_rx_ring();
    test_rx_lanes();
    test_rx_blind();
    test_rx_preamble();
    test_rx_collision();
    test_loopback();
    test_merr();
    test_tx_4096();
    printf("tb_am7990: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
