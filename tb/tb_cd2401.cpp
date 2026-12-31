// tb_cd2401.cpp - the CL-CD2401 core, checked against the data sheet.
//
//     make check-cd2401
//
// Source: Intel order number 227-04631-0 (May 2001), "CD2401
// Multi-Protocol Communications Controller", cited [DS] with its section
// or table. The MVME166/167/187 Programmer's Reference Guide [PRG] for
// the board's numbers (20 MHz CLK, the PILR values $01/$02/$03). Every
// expected value is derived from those statements and written out where
// it is used; none was taken from a run of the core. Where the data sheet
// is silent and the core makes a choice, the check says "(model)" and the
// choice is in doc/cd2401.md's unverified list.
//
// Time is counted in CLK periods. DIV clks make one CLK. A register
// access takes clks but no CLK time (the bus is asynchronous to CLK,
// [DS] 5.1), so the chip's clocks do not move during one.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vcd2401.h"
#include "verilated.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

static Vcd2401 *top;
static int fails, checks;
static const int DIV = 2;            // clk per CLK
static const int INIT = 1024;        // the core's INIT_CLKS default
static const int CMD = 32;           // the core's CMD_CLKS default

static uint64_t clks;                // CLK periods so far
static int ext_rxd[4] = {1, 1, 1, 1}, ext_cts[4] = {1, 1, 1, 1};
static int ext_dcd[4] = {1, 1, 1, 1}, ext_dsr[4] = {1, 1, 1, 1};
static std::deque<std::pair<int, uint64_t>> rxq[4];       // (level, CLKs)
static std::vector<uint8_t> txlog[4];                      // TxD per CLK
static std::vector<std::pair<uint64_t, int>> txc[4];       // (CLK, char)
static int offer[4] = {-1, -1, -1, -1};                    // rx_char offered
static int xclk_half;                                      // TXCIN/RXCIN half period, CLKs (0: off)
static uint64_t taken_at[4];

// ---- the DMA bus: a 64 KiB memory behind dma_*, with a latency and bus errors --
static uint8_t dmem[1 << 16];
static int dm_lat = 3;                       // clks from dma_req to the ack
static int dm_cnt = -1;                      // countdown of the cycle in flight
static bool dm_ack_now, dm_err_now;
static unsigned dm_data;
static long dm_nerr;                         // bus errors still to give (-1: always)
static uint32_t dm_err_lo = 1, dm_err_hi;    // ... for addresses in this range
struct DmCyc { int we, sz; uint32_t addr; unsigned data; };
static std::vector<DmCyc> dmlog;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}
static void ckr(const char *w, long got, long lo, long hi) {
    checks++;
    if (got >= lo && got <= hi) printf("  ok   %s (%ld)\n", w, got);
    else { printf("  FAIL %s: got %ld want %ld..%ld\n", w, got, lo, hi); fails++; }
}

static void drive() {
    unsigned r = 0, c = 0, d = 0, s = 0, v = 0, ch = 0;
    for (int i = 0; i < 4; i++) {
        r |= ext_rxd[i] << i; c |= ext_cts[i] << i; d |= ext_dcd[i] << i;
        s |= ext_dsr[i] << i; v |= (offer[i] >= 0) << i;
        ch |= (unsigned)(offer[i] >= 0 ? offer[i] : 0) << (8 * i);
    }
    top->rx_char = ch;
    top->rxd = r; top->cts_n = c; top->dcd_n = d; top->dsr_n = s;
    top->rx_char_valid = v;
    unsigned x = (xclk_half && (clks / xclk_half) % 2) ? 0xf : 0x0;
    top->txcin = x; top->rxcin = x;
}

static void tick1(bool en) {
    top->clk_en = en;
    drive();
    top->dma_ack = dm_ack_now; top->dma_err = dm_err_now; top->dma_rdata = dm_data;
    top->clk = 0; top->eval();
    unsigned took = top->rx_char_valid & top->rx_char_ready;
    top->clk = 1; top->eval();
    dm_ack_now = dm_err_now = false;
    if (dm_cnt >= 0) {
        if (dm_cnt-- == 0) {
            uint32_t a = top->dma_addr;
            int we = top->dma_we, sz = top->dma_sz;
            unsigned wd = top->dma_wdata;
            if (dm_nerr != 0 && a >= dm_err_lo && a <= dm_err_hi) {
                if (dm_nerr > 0) dm_nerr--;
                dm_err_now = true;
                dmlog.push_back({we, sz, a, 0xdead0000u});
            } else {
                unsigned rv = 0;
                for (int i = 0; i <= sz; i++) {
                    uint8_t &m = dmem[(a + i) & 0xffff];
                    if (we) m = (wd >> (8 * (sz - i))) & 0xff;
                    rv |= (unsigned)m << (8 * (sz - i));
                }
                dm_data = rv;
                dm_ack_now = true;
                dmlog.push_back({we, sz, a, we ? wd : rv});
            }
            dm_cnt = -1;
        }
    } else if (top->dma_req) dm_cnt = dm_lat;
    for (int c = 0; c < 4; c++) {
        if (took >> c & 1) { offer[c] = -1; taken_at[c] = clks; }
        if (top->tx_char_valid >> c & 1) txc[c].push_back({clks, (int)(top->tx_char >> (8 * c) & 0xff)});
    }
    top->clk_en = 0;
}

static void clkp(uint64_t n = 1) {
    for (uint64_t i = 0; i < n; i++) {
        for (int c = 0; c < 4; c++) {
            if (!rxq[c].empty()) {
                ext_rxd[c] = rxq[c].front().first;
                if (--rxq[c].front().second == 0) rxq[c].pop_front();
            }
        }
        tick1(true);
        for (int j = 1; j < DIV; j++) tick1(false);
        for (int c = 0; c < 4; c++) txlog[c].push_back(top->txd >> c & 1);
        clks++;
    }
}

// ---- the host port: req held until ack ------------------------------------
static int last_lat;                 // clks from req to ack
static unsigned access(int we, int wide, int a, unsigned d) {
    top->req = 1; top->we = we; top->wide = wide; top->addr = a; top->wdata = d;
    int n = 0;
    do { tick1(false); n++; } while (!top->ack && n < 20);
    last_lat = n;
    unsigned v = top->rdata;
    top->req = 0;
    tick1(false);
    return v;
}
static unsigned rd(int a) { return access(0, 0, a, 0) & 0xff; }
static void wr(int a, unsigned v) { access(1, 0, a, v & 0xff); }
static unsigned rdw(int a) { return access(0, 1, a, 0); }
static void wrw(int a, unsigned v) { access(1, 1, a, v); }
static int iack_hit;
static unsigned iack(int level) {
    top->iack_req = 1; top->iack_addr = level;
    int n = 0;
    do { tick1(false); n++; } while (!top->iack_ack && n < 20);
    last_lat = n;
    iack_hit = top->iack_hit;
    unsigned v = top->iack_vec;
    top->iack_req = 0;
    tick1(false);
    return v;
}

// ---- register offsets: [DS] chapter 4, Motorola column ([PRG] table 1-11) --
enum {
    COR7 = 0x07, LIVR = 0x09, COR1 = 0x10, IER = 0x11, STCR = 0x12, CCR = 0x13,
    COR5 = 0x14, COR4 = 0x15, COR3 = 0x16, COR2 = 0x17, COR6 = 0x18,
    DMABSTS = 0x19, CSR = 0x1a, CMR = 0x1b, SCHR4 = 0x1c, SCHR3 = 0x1d,
    SCHR2 = 0x1e, SCHR1 = 0x1f, SCRH = 0x22, SCRL = 0x23, RTPRH = 0x24,
    RTPRL = 0x25, LICR = 0x26, TTR = 0x29, GT1H = 0x2a, GT1L = 0x2b, LNXT = 0x2e,
    RFOC = 0x30, TCBADRU = 0x38, TCBADRL = 0x3a, RCBADRU = 0x3c, RCBADRL = 0x3e,
    ARBADRU = 0x40, ARBADRL = 0x42, BRBADRU = 0x44, BRBADRL = 0x46, BRBCNT = 0x48,
    ARBCNT = 0x4a, BRBSTS = 0x4e, ARBSTS = 0x4f,
    ATBADRU = 0x50, ATBADRL = 0x52, BTBADRU = 0x54, BTBADRL = 0x56, BTBCNT = 0x58,
    ATBCNT = 0x5a, BTBSTS = 0x5e, ATBSTS = 0x5f,
    TFTC = 0x80, GFRCR = 0x81, REOIR = 0x84, TEOIR = 0x85, MEOIR = 0x86,
    RISRH = 0x88, RISRL = 0x89, TISR = 0x8a, MISR = 0x8b, BERCNT = 0x8e,
    TCOR = 0xc0, TBPR = 0xc3, RCOR = 0xc8, RBPR = 0xcb, CPSR = 0xd6, TPR = 0xda,
    MSVR_RTS = 0xde, MSVR_DTR = 0xdf, TPILR = 0xe0, RPILR = 0xe1, STK = 0xe2,
    MPILR = 0xe3, TIR = 0xec, RIR = 0xed, CAR = 0xee, MIR = 0xef, DMR = 0xf6,
    RDR = 0xf8, TDR = 0xf8,
};
// CCR commands, [DS] 8.4.1
enum { CLRCH = 0x40, INITCH = 0x20, RSTALL = 0x10, ENTX = 0x08, DISTX = 0x04,
       ENRX = 0x02, DISRX = 0x01 };
// the internal clocks, [DS] 5.5: Clk0..Clk4 = CLK / 8, 32, 128, 512, 2048
static const int CLKDIV[5] = {8, 32, 128, 512, 2048};
static long bitclk(int sel, int bpr) { return (long)CLKDIV[sel] * (bpr + 1); }

static void cmd(int c) {            // [DS] 7.1: wait for the CCR to clear
    int n = 0;
    while (rd(CCR) != 0 && n++ < 1000) clkp(1);
    wr(CCR, c);
    n = 0;
    while (rd(CCR) != 0 && n++ < 1000) clkp(1);
}

static void reset() {
    top->rst = 1;
    for (int i = 0; i < 4; i++) clkp();
    top->rst = 0;
    dm_cnt = -1; dm_ack_now = dm_err_now = false; dm_nerr = 0; dmlog.clear();
    for (int c = 0; c < 4; c++) {
        rxq[c].clear(); ext_rxd[c] = 1; ext_cts[c] = 1; ext_dcd[c] = 1;
        ext_dsr[c] = 1; offer[c] = -1;
    }
    clkp(INIT + 8);
}

// an asynchronous character on RxD: start, nd data bits LSB first, a
// parity bit (par >= 0), and the stop bit (0 = framing error)
static void rx_send(int ch, unsigned d, int nd, int par, long bit, int stop = 1) {
    rxq[ch].push_back({0, (uint64_t)bit});
    for (int i = 0; i < nd; i++) rxq[ch].push_back({(int)(d >> i & 1), (uint64_t)bit});
    if (par >= 0) rxq[ch].push_back({par, (uint64_t)bit});
    rxq[ch].push_back({stop, (uint64_t)bit});
    if (!stop) rxq[ch].push_back({1, (uint64_t)bit});
}
static void rx_wait(int ch) { while (!rxq[ch].empty()) clkp(); }
// a break: RxD spacing for `len` CLK, then marking again
static void rx_break(int ch, long len, long bit) {
    rxq[ch].push_back({0, (uint64_t)len});
    rxq[ch].push_back({1, (uint64_t)bit});
}

// the frame decoded from TxD, starting at or after CLK `from`
struct Frame { long start, len_bits; unsigned bits; bool ok; };
static Frame tx_frame(int ch, size_t from, long bit, int nbits) {
    Frame f{0, 0, 0, false};
    auto &L = txlog[ch];
    size_t s = from;
    while (s + 1 < L.size() && !(L[s] == 1 && L[s + 1] == 0)) s++;
    if (s + 1 >= L.size()) return f;
    s++;
    f.start = (long)s;
    for (int i = 0; i < nbits; i++) {
        size_t m = s + (size_t)(bit * i + bit / 2);
        if (m >= L.size()) return f;
        f.bits |= (unsigned)L[m] << i;
    }
    f.ok = true;
    return f;
}
// how long TxD stays at `lvl` from CLK `at`
static long run_len(int ch, size_t at) {
    auto &L = txlog[ch];
    size_t e = at;
    while (e < L.size() && L[e] == L[at]) e++;
    return (long)(e - at);
}

// a channel set up for asynchronous use, as [DS] 7.2 does it
static void async_setup(int ch, int sel, int bpr, int cor1, int cor3 = 0x02) {
    wr(CAR, ch);
    wr(CMR, 0x02);                  // async, interrupt transfers ([DS] 8.2.1)
    wr(COR1, cor1); wr(COR2, 0); wr(COR3, cor3); wr(COR4, 0); wr(COR5, 0);
    wr(COR6, 0); wr(COR7, 0);
    wr(TCOR, sel << 5); wr(TBPR, bpr);   // [DS] 8.3.2.2: ClkSel in bits 7:5
    wr(RCOR, sel);      wr(RBPR, bpr);   // [DS] 8.3.1.2: ClkSel in bits 2:0
    wr(LIVR, 0x40 | ch << 3);
    cmd(INITCH | ENTX | ENRX);
}
static void pilrs(int r, int t, int m) { wr(RPILR, r); wr(TPILR, t); wr(MPILR, m); }

// a transmit service on `ch` writing `s`: wait for IREQ2, acknowledge at
// level 2, write up to TFTC bytes, TEOIR = 0 ([DS] 7.5)
static int tx_service(int ch, const char *s, int n, int lim = 200000) {
    int sent = 0;
    while (sent < n) {
        int k = 0;
        while (!top->irq_tx && k++ < lim) clkp(1);
        if (!top->irq_tx) return sent;
        iack(2);
        if (!iack_hit) return sent;
        int got = rd(TIR) & 3;
        int room = rd(TFTC);
        if (got != ch) { wr(TEOIR, 0x08); continue; }
        int w = 0;
        while (w < room && sent < n) { wr(TDR, (uint8_t)s[sent++]); w++; }
        wr(TEOIR, w ? 0 : 0x08);
    }
    return sent;
}

// =========================================================================

static void test_reset() {
    printf("reset, GFRCR, defaults ([DS] 8.1.1, 8.1.2, chapter 8 defaults)\n");
    top->rst = 1;
    clkp(4);
    top->rst = 0;
    clkp(2);
    ckv("GFRCR is zero while the firmware initialises (8.1.1)", rd(GFRCR), 0x00);
    clkp(INIT + 4);
    ckv("then holds the revision code, nonzero (8.1.1; 0x0D = revision M)", rd(GFRCR), 0x0d);
    ckv("CAR default x03 (8.1.2)", rd(CAR), 0x03);
    ckv("CMR default x02 (8.2.1)", rd(CMR), 0x02);
    ckv("COR1 default 00 (8.2.2)", rd(COR1), 0x00);
    ckv("RBPR default x81 (8.3.1.1)", rd(RBPR), 0x81);
    ckv("TBPR default x81 (8.3.2.1)", rd(TBPR), 0x81);
    ckv("TPR default xFF (8.7.1)", rd(TPR), 0xff);
    ckv("CSR default 00 (8.4.3)", rd(CSR), 0x00);
    ckv("STK default 00: no interrupt active (8.5.1.4)", rd(STK), 0x00);
    ckv("RIR default 00 (8.5.2.2)", rd(RIR), 0x00);
    ckv("MIR default 00 (8.5.4.2)", rd(MIR), 0x00);
    for (int c = 0; c < 4; c++) {
        wr(CAR, c);
        char b[96];
        snprintf(b, sizeof b, "LICR of channel %d holds its number in bits 3:2 (8.5.1.3)", c);
        ckv(b, rd(LICR), (unsigned)c << 2);
    }
    ckv("RTS* and DTR* high: MSVR defaults 00 (8.4.4)", top->rts_n & top->dtr_n, 0xf);
    ckv("TxD marks", top->txd, 0xf);
    // PILR bit 7 always reads back 0 (8.5.2.1, 8.5.3.1, 8.5.4.1)
    pilrs(0xff, 0x82, 0x81);
    ckv("RPILR bit 7 reads 0 (8.5.2.1)", rd(RPILR), 0x7f);
    ckv("TPILR bit 7 reads 0 (8.5.3.1)", rd(TPILR), 0x02);
    ckv("MPILR bit 7 reads 0 (8.5.4.1)", rd(MPILR), 0x01);

    // Reset All (8.4.1, 7.1): all channel and global parameters to their
    // power-on condition; GFRCR zeroed, then the revision; the CCR clears
    // long before the reset is complete
    wr(CAR, 2); wr(COR1, 0x07); wr(CMR, 0x00);
    wr(TPR, 0x40);
    wr(GFRCR, 0x00);
    ckv("GFRCR is writable (R/W, 4.1.1); the host clears it (7.1)", rd(GFRCR), 0x00);
    wr(GFRCR, 0x5a);
    wr(CCR, RSTALL);
    clkp(CMD + 4);
    ckv("Reset All: GFRCR zero during the initialisation (8.1.1)", rd(GFRCR), 0x00);
    ckv("... the CCR already clear (7.1)", rd(CCR), 0x00);
    clkp(INIT + 4);
    ckv("... and the revision when done (8.4.1)", rd(GFRCR), 0x0d);
    ckv("... TPR back to xFF", rd(TPR), 0xff);
    ckv("... CAR back to 3", rd(CAR), 0x03);
    wr(CAR, 2);
    ckv("... channel 2's COR1 back to 00", rd(COR1), 0x00);
    ckv("... and its CMR to 02", rd(CMR), 0x02);
    ckv("RPILR back to 00", rd(RPILR), 0x00);
}

static void test_map() {
    printf("register map and banking ([DS] 4.1, 5.2.1, 8.1.2)\n");
    reset();
    // per-channel registers: one set per channel, selected by CAR
    static const int per[] = {COR7, LIVR, COR1, IER, COR5, COR4, COR3, COR2, COR6,
                              CMR, SCHR4, SCHR3, SCHR2, SCHR1, SCRH, SCRL, RTPRH, RTPRL,
                              LICR, GT1H, GT1L, LNXT, TCOR, TBPR, RCOR, RBPR, CPSR};
    for (int c = 0; c < 4; c++) {
        wr(CAR, c);
        for (int r : per) wr(r, (r * 7 + c * 0x31 + 1) & 0xff);
    }
    int bad = 0;
    for (int c = 0; c < 4; c++) {
        wr(CAR, c);
        for (int r : per) {
            unsigned want = (r * 7 + c * 0x31 + 1) & 0xff;
            if (r == RCOR) want &= 0x7f, want |= 0x80;   // bit 7 is TLVal: TxD marks
            if (rd(r) != want) { bad++; printf("    ch %d reg %02x: %02x want %02x\n", c, r, rd(r), want); }
        }
    }
    ckv("every R/W per-channel register keeps its own value per channel", bad, 0);
    // RCOR bit 7 is the transmit line's value (8.3.1.2)
    wr(CAR, 0);
    ckv("RCOR TLVal reflects TxD (marking: 1) (8.3.1.2)", rd(RCOR) >> 7, 1);
    // global registers: one set
    wr(CAR, 0); wr(TPR, 0x33); wr(BERCNT, 0x5a);
    wr(CAR, 3);
    ckv("TPR is global: the same whatever CAR says", rd(TPR), 0x33);
    ckv("BERCNT is global (4.1.6)", rd(BERCNT), 0x5a);
    // a word is the even byte high, the odd byte low (5.1.2, Motorola)
    wr(CAR, 1);
    wrw(RTPRH, 0x1234);
    ckv("RTPR word at x24: RTPRh at x24 is the high byte (4.1.7)", rd(RTPRH), 0x12);
    ckv("... RTPRl at x25 the low byte", rd(RTPRL), 0x34);
    ckv("... and the word reads back", rdw(RTPRH), 0x1234);
    wrw(ARBADRL, 0xbeef);
    ckv("ARBADRL is a word register (4.1.6.1)", rdw(ARBADRL), 0xbeef);
    wrw(ARBADRU, 0x0123);
    ckv("ARBADRU", rdw(ARBADRU), 0x0123);
    wr(ARBSTS, 0x01);
    ckv("ARBSTS is a byte register (4.1.6.1)", rd(ARBSTS), 0x01);
    wr(BTBSTS, 0x41);
    ckv("BTBSTS", rd(BTBSTS), 0x41);
    wr(CAR, 0);
    ckv("DMA registers are per channel: channel 0's ARBADRL is not channel 1's", rdw(ARBADRL), 0x0000);
    ckv("DMABSTS reads 00: buffer A next, none busy (8.6.3)", rd(DMABSTS), 0x00);
    // MSVR: each write register controls one output (8.4.4.2)
    wr(CAR, 2);
    wr(COR5, 0x00);                 // no DTR* flow control (8.2.6)
    wr(MSVR_RTS, 0x01);
    ckv("MSVR-RTS bit 0 drives RTS* low (8.4.4)", top->rts_n >> 2 & 1, 0);
    ckv("... and not DTR*", top->dtr_n >> 2 & 1, 1);
    wr(MSVR_DTR, 0x03);
    ckv("MSVR-DTR bit 1 drives DTR* low", top->dtr_n >> 2 & 1, 0);
    wr(MSVR_DTR, 0x00);
    ckv("a write to MSVR-DTR only affects DTR*: RTS* still low", top->rts_n >> 2 & 1, 0);
    ckv("MSVR reads RTS 1, DTR 0, inputs high: 01", rd(MSVR_RTS) & 0x13, 0x01);
    wr(MSVR_RTS, 0x00);
    ckv("RTS* back high", top->rts_n >> 2 & 1, 1);
    ckv("channel 0's RTS* was never touched", top->rts_n & 1, 1);

    // the port's handshake: a byte in one clk, a word in two, and an
    // acknowledge in one (the core's contract, doc/cd2401.md)
    rd(GFRCR);
    ckv("a byte access is acknowledged one clk after req (model)", last_lat, 1);
    rdw(RTPRH);
    ckv("a word access two clks after req (model)", last_lat, 2);
    iack(0x7f);
    ckv("an acknowledge one clk after iack_req (model)", last_lat, 1);
    ckv("... with nothing pending, not answered (5.2.5.1 rule 1)", iack_hit, 0);
}

static void test_bitrate() {
    printf("bit rates and the character format ([DS] 5.5, tables 5, 8.2.2, 8.2.4)\n");
    reset();
    pilrs(3, 2, 1);
    // 9600 at CLK = 20 MHz: Clk1 (CLK/32), divisor x40 (table 5); one
    // bit is (divisor + 1) source clocks (5.5): 65 x 32 = 2080 CLK
    struct { int sel, bpr; const char *name; } rates[] = {
        {1, 0x40, "9600: Clk1, x40 (table 5)"},
        {0, 0x81, "19200: Clk0, x81"},
        {0, 0x40, "38400: Clk0, x40"},
        {2, 0x81, "1200: Clk2, x81"},
    };
    for (auto &r : rates) {
        async_setup(0, r.sel, r.bpr, 0x17);        // 8 bits, no parity, 1 stop
        wr(IER, 0x01);
        size_t from = txlog[0].size();
        size_t n0 = txc[0].size();
        tx_service(0, "\xa5", 1);
        long bit = bitclk(r.sel, r.bpr);
        clkp(bit * 11);
        wr(IER, 0);
        Frame f = tx_frame(0, from, bit, 10);
        char b[128];
        snprintf(b, sizeof b, "%s: start, xA5 LSB first, stop", r.name);
        ckv(b, f.bits, (0xa5 << 1) | 0x200);
        snprintf(b, sizeof b, "%s: the start bit lasts one bit, %ld CLK", r.name, bit);
        ckr(b, run_len(0, (size_t)f.start), bit, bit);
        bool one = txc[0].size() == n0 + 1;
        snprintf(b, sizeof b, "%s: tx_char_valid once, with xA5", r.name);
        ck(b, one && txc[0].back().second == 0xa5);
        snprintf(b, sizeof b, "%s: ... when the stop bit has left: 10 bits after the start", r.name);
        if (one) ckr(b, (long)txc[0].back().first - f.start, 10 * bit, 10 * bit);
        else ck(b, false);
    }
    // Clk3 and Clk4: one bit measured (300 and 150 bit/s, table 5)
    for (int sel = 3; sel <= 4; sel++) {
        int bpr = sel == 3 ? 0x81 : 0x40;
        async_setup(0, sel, bpr, 0x17);
        wr(IER, 0x01);
        size_t from = txlog[0].size();
        tx_service(0, "\x01", 1);
        long bit = bitclk(sel, bpr);
        clkp(bit * 2 + bit / 2);
        wr(IER, 0);
        Frame f = tx_frame(0, from, bit, 2);
        char b[96];
        snprintf(b, sizeof b, "Clk%d (CLK/%d), divisor %02x: a bit is %ld CLK", sel, CLKDIV[sel], bpr, bit);
        ckr(b, run_len(0, (size_t)f.start), bit, bit);
        ckv("... then data bit 0 = 1", f.bits, 0x2);
        cmd(CLRCH);
        clkp(10);
    }

    // character lengths and parity (8.2.2): COR1 Chl 4..7 = 5..8 bits;
    // ParM 10 normal, 01 force, Parity 1 odd
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    struct { int cor1, nd, pmode; const char *name; } fm[] = {
        {0x04, 5, 0, "5 bits, no parity"},
        {0x05, 6, 0, "6 bits"},
        {0x06, 7, 0, "7 bits"},
        {0x46, 7, 1, "7 bits, even parity"},
        {0xc6, 7, 2, "7 bits, odd parity"},
        {0xa7, 8, 3, "8 bits, parity forced odd = 1"},
        {0x27, 8, 4, "8 bits, parity forced even = 0"},
    };
    unsigned dat = 0xb5;     // 1011 0101
    for (auto &x : fm) {
        async_setup(1, sel, bpr, x.cor1);
        wr(IER, 0x01);
        size_t from = txlog[1].size();
        size_t n0 = txc[1].size();
        tx_service(1, (const char *)&dat, 1);
        int nb = 1 + x.nd + (x.pmode ? 1 : 0) + 1;
        clkp(bit * (nb + 2));
        wr(IER, 0);
        unsigned d = dat & ((1u << x.nd) - 1);
        int ones = __builtin_popcount(d);
        unsigned want = d << 1;
        int p = -1;
        if (x.pmode == 1) p = ones & 1;          // even: total ones even
        if (x.pmode == 2) p = !(ones & 1);       // odd
        if (x.pmode == 3) p = 1;
        if (x.pmode == 4) p = 0;
        int sb = 1 + x.nd;
        if (p >= 0) { want |= (unsigned)p << sb; sb++; }
        want |= 1u << sb;
        Frame f = tx_frame(1, from, bit, nb);
        char b[96];
        snprintf(b, sizeof b, "%s: the frame on TxD", x.name);
        ckv(b, f.bits, want);
        snprintf(b, sizeof b, "%s: tx_char is the data bits sent", x.name);
        ck(b, txc[1].size() == n0 + 1 && (unsigned)txc[1].back().second == d);
        snprintf(b, sizeof b, "%s: the character is %d bits long", x.name, nb);
        if (txc[1].size() == n0 + 1) ckr(b, (long)txc[1].back().first - f.start, nb * bit, nb * bit);
        else ck(b, false);
    }
    // stop bits (8.2.4, COR3 async): 010 = 1, 011 = 1.5, 100 = 2
    struct { int cor3; double stop; } sb[] = {{0x02, 1.0}, {0x03, 1.5}, {0x04, 2.0}};
    for (auto &x : sb) {
        async_setup(1, sel, bpr, 0x17, x.cor3);
        wr(IER, 0x01);
        size_t from = txlog[1].size();
        size_t n0 = txc[1].size();
        tx_service(1, "\xff\x00", 2);
        clkp(bit * 24);
        wr(IER, 0);
        Frame f = tx_frame(1, from, bit, 1);
        long len = (long)(bit * (9 + x.stop));
        // a half bit is (divisor + 1) / 2 source clocks, rounded either
        // way: 1.5 stop bits may be one source clock (8 CLK) off
        long tol = x.cor3 == 0x03 ? CLKDIV[sel] : 0;
        char b[96];
        snprintf(b, sizeof b, "COR3 %02x: %.1f stop bits, the first character takes %ld CLK", x.cor3, x.stop, len);
        if (txc[1].size() >= n0 + 1) ckr(b, (long)txc[1][n0].first - f.start, len - tol, len + tol);
        else ck(b, false);
        // the second character, x00, starts when the first one's stop ends:
        // TxD high for exactly the stop length after the 8 data bits of xFF
        snprintf(b, sizeof b, "COR3 %02x: TxD marks %.1f bits between them", x.cor3, x.stop);
        ckr(b, run_len(1, (size_t)(f.start + bit)), (long)(bit * (8 + x.stop)) - tol, (long)(bit * (8 + x.stop)) + tol);
    }
}

static void test_tx_int() {
    printf("transmit interrupts and service ([DS] 5.2, 5.3.2, 8.5.3)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(2, sel, bpr, 0x17);
    wr(CAR, 2);
    wr(LIVR, 0xa8);
    ck("no transmit request with IER zero", !top->irq_tx);
    wr(IER, 0x01);                       // TxD
    clkp(2);
    ck("IER TxD with an empty FIFO: IREQ2* asserted (5.3.2: room above the threshold)", top->irq_tx);
    // TIR before the acknowledge: Ten, Tact, vector 10, channel 2 (8.5.3.2)
    ckv("TIR = Ten Tact, Tvct 10, Tcn 2: xCA (8.5.3.2)", rd(TIR), 0xca);
    unsigned v = iack(2);
    ck("acknowledge at TPILR's level is answered (5.2.4)", iack_hit);
    ckv("vector: LIVR bits 7:2, then 10 for transmit (5.2.3)", v, 0xaa);
    ckv("TIR after it: Ten clear, Tact set: x4A (8.5.3.2 table)", rd(TIR), 0x4a);
    ck("IREQ2* released once acknowledged (8.5.3.2: only 110 is 'asserted')", !top->irq_tx);
    ckv("STK: CLvl 10, transmit service (8.5.1.4)", rd(STK), 0x80);
    ckv("TFTC: sixteen places free (8.5.3.4)", rd(TFTC), 16);
    ckv("TISR: TxEmpty and TxDat (8.5.3.3)", rd(TISR), 0x03);
    ckv("LICR in the service: the interrupting channel, 2, in bits 3:2 (8.5.1.3)", rd(LICR), 0x08);
    ckv("LIVR in the service: bits 1:0 give the type, 10 (8.5.1.1)", rd(LIVR), 0xaa);
    // the context, not CAR, selects the per-channel registers (5.2.1)
    wr(CAR, 0);
    ckv("CAR = 0 has no effect in the service: IER read is channel 2's (5.2.1)", rd(IER), 0x01);
    ckv("CAR itself still reads 0 (8.1.2)", rd(CAR), 0x00);
    size_t from = txlog[2].size();
    size_t n0 = txc[2].size();
    wr(TDR, 'O'); wr(TDR, 'K');
    wr(IER, 0x00);                       // so that nothing re-requests at once
    wr(TEOIR, 0x00);
    ckv("TEOIR ends it: STK back to 00 (5.2.1)", rd(STK), 0x00);
    ckv("TIR: Teoi only, x2A (8.5.3.2: service routine complete)", rd(TIR) & 0xe0, 0x20);
    clkp(bit * 22);
    ckv("two characters out", (unsigned)(txc[2].size() - n0), 2);
    if (txc[2].size() >= n0 + 2) {
        ckv("... first O", txc[2][n0].second, 'O');
        ckv("... then K", txc[2][n0 + 1].second, 'K');
        ckr("... back to back: ten bits apart", (long)(txc[2][n0 + 1].first - txc[2][n0].first), 10 * bit, 10 * bit);
    }
    Frame f = tx_frame(2, from, bit, 10);
    ckv("TxD carries O", f.bits, ('O' << 1) | 0x200);

    // more TDR writes than TFTC allows are not taken (TXD observation 4)
    wr(CAR, 2);
    wr(IER, 0x01);
    clkp(2);
    iack(2);
    ckv("TFTC 16 with an empty FIFO", rd(TFTC), 16);
    size_t n1 = txc[2].size();
    for (int i = 0; i < 17; i++) wr(TDR, 'a' + i);
    wr(IER, 0);
    wr(TEOIR, 0);
    clkp(bit * 10 * 18);
    ckv("seventeen written, sixteen sent (model)", (unsigned)(txc[2].size() - n1), 16);
    if (txc[2].size() >= n1 + 16) ckv("... the last is the sixteenth", txc[2][n1 + 15].second, 'a' + 15);
    n0 += 16;

    // virtual registers belong to the service (5.2.2)
    ckv("TFTC outside a service reads 0 (model)", rd(TFTC), 0);
    wr(CAR, 2);
    wr(IER, 0);
    clkp(2);

    // the threshold (COR4 bits 3:0): a request while the empty places
    // are more than the threshold (5.3.2, 8.2.5)
    wr(COR4, 0x08);
    wr(IER, 0x01);
    clkp(2);
    tx_service(2, "ABCDEFGHIJKL", 12);    // 12 in: 1 shifting, 1 held, 10 waiting
    clkp(2);
    wr(CAR, 2);
    // the FIFO now has at most 11 bytes: 16 - 11 = 5 places, not above 8
    ck("COR4 threshold 8: no TxD request with the FIFO filled (8.2.5)", !top->irq_tx);
    // it re-asserts when places > 8, i.e. fewer than 8 characters left
    long t0 = (long)clks;
    int k = 0;
    while (!top->irq_tx && k++ < 400000) clkp(1);
    size_t done = 0;
    for (auto &e : txc[2]) if ((long)e.first <= (long)clks && (long)e.first >= t0) done++;
    // 12 written: the request comes back when the FIFO holds 7. Two have
    // left the FIFO for the shift and holding registers at once, so
    // 12 - 2 - 7 = 3 characters must have finished first
    ckr("... and returns when 9 places are free: after the third character", (long)done, 3, 3);
    iack(2);
    ckv("... TFTC then 9 (8.5.3.4)", rd(TFTC), 9);
    ckv("... TISR TxDat, not TxEmpty (8.5.3.3)", rd(TISR), 0x01);
    wr(TEOIR, 0x08);
    wr(IER, 0x02);                         // TxMpty only
    clkp(2);
    ck("TxMpty: no request while characters remain (8.5.1.2)", !top->irq_tx);
    k = 0;
    while (!top->irq_tx && k++ < 400000) clkp(1);
    ckv("TxMpty request after the twelfth character", (unsigned)(txc[2].size() - n0), 14);
    if (!txc[2].empty()) ckr("... when its stop bit has gone", (long)clks - (long)txc[2].back().first, 0, 3);
    iack(2);
    ckv("TISR TxEmpty (8.5.3.3)", rd(TISR) & 0x02, 0x02);
    wr(TEOIR, 0x08);
    wr(IER, 0);
    wr(COR4, 0);
}

static void rx_good(int ch, const char *what, unsigned want_vec, const std::vector<unsigned> &want) {
    // acknowledge a receive interrupt and read RFOC characters
    unsigned v = iack(3);
    char b[128];
    snprintf(b, sizeof b, "%s: answered at RPILR's level", what);
    ck(b, iack_hit);
    snprintf(b, sizeof b, "%s: vector type", what);
    ckv(b, v & 3, want_vec);
    snprintf(b, sizeof b, "%s: RIR channel", what);
    ckv(b, rd(RIR) & 3, ch);
    unsigned n = rd(RFOC);
    snprintf(b, sizeof b, "%s: RFOC", what);
    ckv(b, n, (unsigned)want.size());
    int bad = 0;
    for (unsigned i = 0; i < n && i < want.size(); i++) if (rd(RDR) != want[i]) bad++;
    snprintf(b, sizeof b, "%s: the characters", what);
    ckv(b, bad, 0);
    wr(REOIR, n ? 0 : 0x08);
}

static void test_rx() {
    printf("receiver, interrupts, FIFO, errors ([DS] 5.3.1, 6.2, 8.5.2)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 1, bpr = 0x40;           // 9600
    const long bit = bitclk(sel, bpr);
    async_setup(1, sel, bpr, 0x17);
    wr(CAR, 1);
    wr(LIVR, 0x50);
    wr(IER, 0x08);                            // RxD
    long t0 = (long)clks;
    rx_send(1, 'A', 8, -1, bit);
    int k = 0;
    while (!top->irq_rx && k++ < 40000) clkp(1);
    // the character is complete at the middle of its stop bit
    ckr("IREQ3* when the character is in: mid stop bit, 9.5 bits after its start",
        (long)clks - t0, (long)(9.5 * bit) - bit / 8, (long)(9.5 * bit) + bit / 8);
    ckv("RIR: Ren Ract, Rvct 11 good data, channel 1: xCD (8.5.2.2)", rd(RIR), 0xcd);
    unsigned v = iack(3);
    ckv("vector LIVR | 11 (5.2.3: receive good data)", v, 0x53);
    ckv("RIR: x4D, acknowledged (8.5.2.2 table)", rd(RIR), 0x4d);
    ckv("STK: CLvl 11 (8.5.1.4)", rd(STK), 0x81);
    ckv("RFOC 1 (8.5.2.5)", rd(RFOC), 1);
    ckv("RISRl 00: no error", rd(RISRL), 0x00);
    ckv("RISR word: RISRh then RISRl, 0000 (4.1.5.1)", rdw(RISRH), 0x0000);
    ckv("RDR: A", rd(RDR), 'A');
    wr(REOIR, 0x00);
    ckv("RIR: Reoi, x2D (8.5.2.2)", rd(RIR) & 0xe0, 0x20);
    ckv("STK 00", rd(STK), 0x00);
    clkp(10);
    ck("nothing more: no request", !top->irq_rx);
    // a low pulse shorter than half a bit is not a start bit: it is
    // checked again at its middle (model)
    rxq[1].push_back({0, (uint64_t)(bit / 4)});
    rxq[1].push_back({1, (uint64_t)(bit * 12)});
    rx_wait(1);
    ck("a quarter-bit low pulse is not a character (model)", !top->irq_rx);

    // the threshold: good data when more than COR4 bits 3:0 (5.3.1, 8.2.5)
    wr(COR4, 0x03);
    for (int i = 0; i < 3; i++) rx_send(1, 'a' + i, 8, -1, bit);
    rx_wait(1);
    clkp(bit);
    ck("threshold 3: three characters, no request (5.3.1)", !top->irq_rx);
    rx_send(1, 'd', 8, -1, bit);
    rx_wait(1);
    clkp(bit);
    ck("... the fourth makes it", top->irq_rx);
    rx_good(1, "four at threshold 3", 3, {'a', 'b', 'c', 'd'});
    wr(COR4, 0x00);
    wr(IER, 0x00);
    for (int i = 0; i < 3; i++) rx_send(1, 'w' + i, 8, -1, bit);
    rx_wait(1); clkp(bit);
    wr(IER, 0x08);
    clkp(2);
    iack(3);
    ckv("three waiting: RFOC 3", rd(RFOC), 3);
    ckv("RDR w", rd(RDR), 'w');
    ckv("RFOC counts the characters left in the service: 2 (model)", rd(RFOC), 2);
    rd(RDR); rd(RDR);
    ckv("... 0 when they are read", rd(RFOC), 0);
    ckv("an RDR read past RFOC returns 0 (model)", rd(RDR), 0x00);
    wr(REOIR, 0);
    clkp(4);
    ck("... and took nothing: none left, no request", !top->irq_rx);

    // errors: an exception interrupt per character (table 2, 8.5.2.3)
    async_setup(1, sel, bpr, 0x47);          // 8 bits, even parity
    wr(CAR, 1); wr(IER, 0x08);
    rx_send(1, 0x31, 8, 0, bit);              // 0x31 has three ones: even wants 1
    rx_wait(1); clkp(bit);
    v = iack(3);
    ckv("parity error: exception vector 00 (5.2.3)", v & 3, 0);
    ckv("RIR Rvct 00 (8.5.2.2)", rd(RIR) & 0x0c, 0x00);
    ckv("RISRl PE (bit 2) (8.5.2.3)", rd(RISRL), 0x04);
    ckv("RFOC 1: the character with the error (model)", rd(RFOC), 1);
    ckv("RDR: the character", rd(RDR), 0x31);
    wr(REOIR, 0);
    rx_send(1, 0x31, 8, 1, bit);              // right parity
    rx_wait(1); clkp(bit);
    v = iack(3);
    ckv("good parity: good data", v & 3, 3);
    ckv("... RDR", rd(RDR), 0x31);
    wr(REOIR, 0);
    async_setup(1, sel, bpr, 0x57);          // parity, Ignore set
    wr(CAR, 1); wr(IER, 0x08);
    rx_send(1, 0x31, 8, 0, bit);
    rx_wait(1); clkp(bit);
    v = iack(3);
    ckv("COR1 Ignore: wrong parity not evaluated (8.2.2)", v & 3, 3);
    rd(RDR); wr(REOIR, 0);
    async_setup(1, sel, bpr, 0x17);
    wr(CAR, 1); wr(IER, 0x08);
    rx_send(1, 0x55, 8, -1, bit, 0);          // stop bit spacing
    rx_wait(1); clkp(bit);
    v = iack(3);
    ckv("framing error: exception", v & 3, 0);
    ckv("RISRl FE (bit 1) (8.5.2.3)", rd(RISRL), 0x02);
    ckv("RDR the character", rd(RDR), 0x55);
    wr(REOIR, 0);
    // a break: RxD all zeros for a whole character (6.2.4)
    rx_break(1, bit * 12, bit);
    rx_wait(1); clkp(bit);
    v = iack(3);
    ckv("break: exception (6.2.4)", v & 3, 0);
    ckv("RISRl Break (bit 0)", rd(RISRL), 0x01);
    ckv("... a NUL with it (model)", rd(RDR), 0x00);
    wr(REOIR, 0);
    clkp(bit * 2);
    ck("one break, one exception", !top->irq_rx);

    // overrun (8.5.2.3): flagged on the last character received before
    // it; the new character is lost
    for (int i = 0; i < 17; i++) rx_send(1, 0x40 + i, 8, -1, bit);
    wr(IER, 0x00);
    rx_wait(1); clkp(bit);
    wr(IER, 0x08);
    clkp(2);
    std::vector<unsigned> first15;
    for (int i = 0; i < 15; i++) first15.push_back(0x40 + i);
    rx_good(1, "overrun: the fifteen before the flagged one", 3, first15);
    clkp(2);
    v = iack(3);
    ckv("... then an exception", v & 3, 0);
    ckv("... OE (bit 3)", rd(RISRL), 0x08);
    ckv("... on the sixteenth character", rd(RDR), 0x4f);
    wr(REOIR, 0);
    clkp(2);
    ck("... the seventeenth is lost", !top->irq_rx);

    // good characters ahead of an exception, fewer than the threshold:
    // delivered first, then the exception (model)
    async_setup(1, sel, bpr, 0x47);
    wr(CAR, 1); wr(IER, 0x08); wr(COR4, 0x08);
    rx_send(1, 0x33, 8, 0, bit);              // 0x33: four ones, even parity 0: good
    rx_send(1, 0x35, 8, 0, bit);              // 0x35: four ones: good
    rx_send(1, 0x31, 8, 0, bit);              // 0x31: three ones: parity error
    rx_wait(1); clkp(bit);
    rx_good(1, "two good before a parity error, threshold 8: delivered (model)", 3, {0x33, 0x35});
    v = iack(3);
    ckv("... then the exception", v & 3, 0);
    ckv("... PE", rd(RISRL), 0x04);
    rd(RDR); wr(REOIR, 0);
    wr(COR4, 0x00);
    async_setup(1, sel, bpr, 0x17);
    wr(CAR, 1); wr(IER, 0x08);

    // receiver disabled: nothing is received (8.4.1, 8.4.3)
    cmd(DISRX);
    ckv("DisRx clears CSR RxEn (8.4.3)", rd(CSR) & 0x80, 0x00);
    rx_send(1, 'z', 8, -1, bit);
    rx_wait(1); clkp(bit);
    ck("... and a character sent then is not received", !top->irq_rx);
    cmd(ENRX);
    ckv("EnRx sets RxEn (8.4.1)", rd(CSR) & 0x80, 0x80);
    // 5-bit characters (8.2.2)
    async_setup(1, sel, bpr, 0x04);
    wr(CAR, 1); wr(IER, 0x08);
    rx_send(1, 0x15, 5, -1, bit);
    rx_wait(1); clkp(bit);
    rx_good(1, "a 5-bit character", 3, {0x15});
}

static void test_cor6_7() {
    printf("receive character processing ([DS] 6.2.6-6.2.8, 8.2.7, 8.2.8, 8.2.11)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    auto setup = [&](int cor1, int cor3, int cor6, int cor7) {
        async_setup(3, sel, bpr, cor1, cor3);
        wr(CAR, 3); wr(COR6, cor6); wr(COR7, cor7); wr(IER, 0x08);
    };
    auto send8 = [&](std::vector<int> cs) {
        for (int c : cs) rx_send(3, c, 8, -1, bit);
        rx_wait(3); clkp(bit);
    };
    // break options, COR6 bits 4:3 (8.2.7)
    setup(0x17, 0x02, 0x08, 0);                   // NBrkInt: translate to NULL
    rx_break(3, bit * 12, bit);
    rx_wait(3); clkp(bit);
    rx_good(3, "break with COR6 01: a NULL as good data (8.2.7)", 3, {0x00});
    setup(0x17, 0x02, 0x18, 0);                   // IgnBrk NBrkInt: discard
    rx_break(3, bit * 12, bit);
    rx_wait(3); clkp(bit * 2);
    ck("break with COR6 11: discarded (8.2.7)", !top->irq_rx);
    // parity/framing options, bits 2:0
    setup(0x47, 0x02, 0x01, 0);                   // ParInt: NULL
    rx_send(3, 0x31, 8, 0, bit); rx_wait(3); clkp(bit);
    rx_good(3, "parity error, COR6 001: a NULL (8.2.7)", 3, {0x00});
    setup(0x47, 0x02, 0x02, 0);                   // INPCK: ignore
    rx_send(3, 0x31, 8, 0, bit); rx_wait(3); clkp(bit);
    rx_good(3, "parity error, COR6 010: passed as good data", 3, {0x31});
    setup(0x47, 0x02, 0x03, 0);                   // discard
    rx_send(3, 0x31, 8, 0, bit); rx_wait(3); clkp(bit * 2);
    ck("parity error, COR6 011: discarded", !top->irq_rx);
    setup(0x47, 0x02, 0x05, 0);                   // ParMrk ParInt
    rx_send(3, 0x31, 8, 0, bit); rx_wait(3); clkp(bit);
    rx_good(3, "parity error, COR6 101: FF 00 and the character", 3, {0xff, 0x00, 0x31});
    rx_send(3, 0xff, 8, 0, bit); rx_wait(3); clkp(bit);   // xFF has even ones: parity 0 right
    rx_good(3, "... and a good xFF is doubled (8.2.7 note 1)", 3, {0xff, 0xff});
    // CR/NL, bits 7:5 (8.2.7)
    setup(0x17, 0x02, 0x80, 0);
    send8({0x0d, 'x'});
    rx_good(3, "IgnCR: CR discarded", 3, {'x'});
    setup(0x17, 0x02, 0x40, 0);
    send8({0x0d});
    rx_good(3, "ICRNL: CR becomes NL", 3, {0x0a});
    setup(0x17, 0x02, 0x20, 0);
    send8({0x0a});
    rx_good(3, "INLCR: NL becomes CR", 3, {0x0d});
    setup(0x17, 0x02, 0xa0, 0);
    send8({0x0d, 0x0a});
    rx_good(3, "IgnCR and INLCR: CR gone, NL becomes CR (8.2.7 table)", 3, {0x0d});
    // IStrip (8.2.8)
    setup(0x17, 0x02, 0, 0x80);
    send8({0xc1});
    rx_good(3, "IStrip: bit 7 stripped (8.2.8)", 3, {0x41});

    // special characters (6.2.6, table 15, 8.5.2.3)
    setup(0x17, 0x12, 0, 0);                      // SCDE, 1 stop
    wr(SCHR1, 0x11); wr(SCHR2, 0x13); wr(SCHR3, 0x03); wr(SCHR4, 0x1a);
    wr(SCRL, 0x00); wr(SCRH, 0x1f);
    send8({0x11});
    unsigned v = iack(3);
    ckv("SCHR1 matched: an exception (6.2.6)", v & 3, 0);
    ckv("... SCdet 001 (table 15)", rd(RISRL), 0x10);
    ckv("... the character", rd(RDR), 0x11);
    wr(REOIR, 0);
    send8({0x13});
    v = iack(3);
    ckv("SCHR2: SCdet 010", rd(RISRL), 0x20);
    rd(RDR); wr(REOIR, 0);
    send8({0x03});
    rx_good(3, "SCHR3 with ESCDE clear: ordinary data (8.2.4)", 3, {0x03});
    wr(COR3, 0x92);                               // ESCDE, SCDE
    send8({0x03});
    v = iack(3);
    ckv("SCHR3 with ESCDE: SCdet 011", rd(RISRL), 0x30);
    rd(RDR); wr(REOIR, 0);
    send8({0x1a});
    v = iack(3);
    ckv("SCHR4: SCdet 100", rd(RISRL), 0x40);
    rd(RDR); wr(REOIR, 0);
    wr(COR3, 0x42);                               // RngDE
    send8({0x07});
    v = iack(3);
    ckv("RngDE, x07 in x00..x1F: SCdet 111 (6.2.7)", rd(RISRL), 0x70);
    rd(RDR); wr(REOIR, 0);
    send8({0x1f});
    v = iack(3);
    ckv("x1F = SCRh is inside: the range is inclusive (6.2.7)", rd(RISRL), 0x70);
    rd(RDR); wr(REOIR, 0);
    send8({0x20});
    rx_good(3, "x20 is outside the range", 3, {0x20});
    // FCT without TxIBE: no effect (8.2.4 bit 5)
    wr(COR3, 0x32); wr(COR2, 0x00);
    send8({0x11});
    v = iack(3);
    ckv("FCT with TxIBE clear: SCHR1 still passed, as an exception (8.2.4)", rd(RISRL), 0x10);
    rd(RDR); wr(REOIR, 0);
    // LNext (8.2.11): the character after LNXT is not matched
    wr(COR3, 0x12); wr(COR7, 0x40); wr(LNXT, 0x16);
    send8({0x16, 0x11, 0x11});
    rx_good(3, "LNXT then SCHR1: both passed as data (8.2.11)", 3, {0x16, 0x11});
    v = iack(3);
    ckv("... the second SCHR1 is special again", rd(RISRL), 0x10);
    rd(RDR); wr(REOIR, 0);
    // special character I-strip, COR3 bit 3 (8.2.4)
    wr(COR3, 0x1a); wr(COR7, 0);
    send8({0x91});
    v = iack(3);
    ckv("COR3 bit 3: x91 matches SCHR1 x11 (8.2.4)", rd(RISRL), 0x10);
    ckv("... but the host gets x91 unaffected", rd(RDR), 0x91);
    wr(REOIR, 0);
}

static void test_flow() {
    printf("flow control ([DS] 6.2.1-6.2.3, 8.2.3, 8.4.3)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(0, sel, bpr, 0x17, 0x12);         // SCDE
    wr(CAR, 0);
    wr(SCHR1, 0x11); wr(SCHR2, 0x13);
    wr(COR2, 0x40);                               // TxIBE
    wr(COR3, 0x32);                               // FCT, SCDE
    wr(IER, 0x08);
    // an XOFF arrives; transmission stops after what is in the shift and
    // holding registers (8.2.3: no more than two characters after it)
    rx_send(0, 0x13, 8, -1, bit);
    rx_wait(0); clkp(bit);
    ckv("XOFF received: CSR TxFloff (bit 2) (6.2.1)", rd(CSR) & 0x06, 0x04);
    ck("FCT: the XOFF is not passed to the host (6.2.1)", !top->irq_rx);
    wr(IER, 0x09);
    size_t n0 = txc[0].size();
    tx_service(0, "123456", 6);
    clkp(bit * 40);
    ckr("... at most two characters go (8.2.3)", (long)(txc[0].size() - n0), 0, 2);
    size_t stopped = txc[0].size();
    // hold the transmitter on CTS* so that it cannot resume at once
    wr(COR2, 0x42);
    rx_send(0, 0x11, 8, -1, bit);
    rx_wait(0); clkp(bit);
    ckv("XON: TxFloff clear, TxFlon set (6.2.1)", rd(CSR) & 0x06, 0x02);
    ext_cts[0] = 0;
    clkp(bit * 70);
    ckv("... and the rest goes", (unsigned)(txc[0].size() - n0), 6);
    ckv("TxFlon clears once transmission resumed (6.2.1)", rd(CSR) & 0x06, 0x00);
    ck("(it had stopped)", stopped < n0 + 6);
    ext_cts[0] = 1;
    // implied XON (IXM): any character restarts
    wr(COR2, 0xc0);
    rx_send(0, 0x13, 8, -1, bit);
    rx_wait(0); clkp(bit);
    tx_service(0, "ab", 2);
    clkp(bit * 30);
    size_t m0 = txc[0].size();
    ckv("IXM: XOFF stops it as before", (unsigned)(txc[0].size() - n0), 6);
    rx_send(0, 'q', 8, -1, bit);
    rx_wait(0); clkp(bit * 30);
    ckv("IXM: an ordinary character restarts transmission (8.2.3)", (unsigned)(txc[0].size() - m0), 2);
    rx_good(0, "... and is itself data", 3, {'q'});
    // an enable command clears the flow state (8.4.1)
    rx_send(0, 0x13, 8, -1, bit);
    rx_wait(0); clkp(bit);
    ckv("XOFF again", rd(CSR) & 0x04, 0x04);
    cmd(ENTX);
    ckv("EnTx clears TxFloff (8.4.1)", rd(CSR) & 0x06, 0x00);
    // FCT clear: flow characters passed as exceptions (6.2.1)
    wr(COR3, 0x12);
    rx_send(0, 0x13, 8, -1, bit);
    rx_wait(0); clkp(bit);
    unsigned v = iack(3);
    ckv("FCT clear: the XOFF arrives as an exception", v & 3, 0);
    ckv("... SCdet 010", rd(RISRL), 0x20);
    rd(RDR); wr(REOIR, 0);
    ckv("... and still acted on", rd(CSR) & 0x04, 0x04);
    cmd(ENTX);
    wr(IER, 0);
    wr(COR2, 0); wr(COR3, 0x02);

    // CTS* automatic enable (8.2.3 bit 1, 6.2.3)
    async_setup(1, sel, bpr, 0x17);
    wr(CAR, 1);
    wr(COR2, 0x02);
    wr(IER, 0x01);
    n0 = txc[1].size();
    tx_service(1, "xy", 2);
    wr(IER, 0);
    clkp(bit * 30);
    ckv("CtsAE with CTS* high: nothing sent (8.2.3)", (unsigned)(txc[1].size() - n0), 0);
    ext_cts[1] = 0;
    clkp(bit * 25);
    ckv("CTS* low: both go", (unsigned)(txc[1].size() - n0), 2);
    ckv("MSVR CTS bit 5 reads 1 with CTS* low (8.4.4: positive-true)", rd(MSVR_RTS) & 0x20, 0x20);
    ext_cts[1] = 1;
    // RTS* automatic output (8.2.3 bit 2)
    wr(COR2, 0x04);
    clkp(4);
    ckv("RtsAO, nothing to send: RTS* high", top->rts_n >> 1 & 1, 1);
    wr(IER, 0x01);
    tx_service(1, "r", 1);
    wr(IER, 0);
    clkp(bit / 2);
    ckv("... RTS* low while a character is going (8.2.3)", top->rts_n >> 1 & 1, 0);
    clkp(bit * 12);
    ckv("... and high again after", top->rts_n >> 1 & 1, 1);
    wr(COR2, 0);
    // DTR* flow control from the receive FIFO (8.2.6, 6.2.3)
    wr(COR5, 0x02);
    clkp(4);
    ckv("COR5 threshold 2, FIFO empty: DTR* asserted (8.2.6)", top->dtr_n >> 1 & 1, 0);
    for (int i = 0; i < 3; i++) rx_send(1, 'd', 8, -1, bit);
    rx_wait(1); clkp(bit);
    ckv("... three characters, more than 2: DTR* deasserted", top->dtr_n >> 1 & 1, 1);
    wr(IER, 0x08);
    clkp(2);
    iack(3);
    rd(RDR);
    ckv("... two left: asserted again", top->dtr_n >> 1 & 1, 0);
    rd(RDR); rd(RDR);
    wr(REOIR, 0);
    wr(COR5, 0);
    // DSR* automatic enable (8.2.3 bit 0)
    wr(COR2, 0x01);
    rx_send(1, 'e', 8, -1, bit);
    rx_wait(1); clkp(bit * 2);
    ck("DsrAE with DSR* high: the receiver is disabled (8.2.3)", !top->irq_rx);
    ext_dsr[1] = 0;
    clkp(4);
    rx_send(1, 'f', 8, -1, bit);
    rx_wait(1); clkp(bit);
    rx_good(1, "DSR* low: received", 3, {'f'});
    ext_dsr[1] = 1;
    wr(COR2, 0); wr(IER, 0);
}

static void test_timeout() {
    printf("receive timeout ([DS] 5.3.3, 5.3.5, 8.7.1, 8.7.2)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(0, sel, bpr, 0x17);
    wr(CAR, 0);
    // the tick is TPR periods of CLK/2048 (8.7.1)
    wr(TPR, 2);
    const long tick = 2 * 2048;
    wrw(RTPRH, 4);                     // four ticks (8.7.2)
    wr(COR4, 0x08);
    wr(IER, 0x28);                     // RET, RxD
    for (int i = 0; i < 3; i++) rx_send(0, 'm' + i, 8, -1, bit);
    rx_wait(0);
    long t0 = (long)clks - bit / 2;    // the last one went in at its mid stop bit
    int k = 0;
    while (!top->irq_rx && k++ < 200000) clkp(1);
    // reloaded when the character entered the FIFO; expires on the 4th
    // tick after, the first of which may come at once
    ckr("below the threshold, the timer makes a good data request (5.3.5)",
        (long)clks - t0, 3 * tick, 4 * tick + 4);
    rx_good(0, "... the three characters", 3, {'m', 'n', 'o'});
    t0 = (long)clks;
    k = 0;
    while (!top->irq_rx && k++ < 200000) clkp(1);
    ckr("then, the FIFO empty, a timeout exception (5.3.5)", (long)clks - t0, 3 * tick, 4 * tick + 4);
    wr(IER, 0x08);
    clkp(2);
    ck("RET cleared: the timeout request goes with its enable (8.5.1.2) (model)", !top->irq_rx);
    wr(IER, 0x28);
    clkp(2);
    ck("... and comes back with it", top->irq_rx);
    unsigned v = iack(3);
    ckv("... vector 00", v & 3, 0);
    ckv("... RISRl Timeout (bit 7) (8.5.2.3)", rd(RISRL), 0x80);
    ckv("... no data: RFOC 0", rd(RFOC), 0);
    wr(REOIR, 0x08);
    clkp(tick * 8);
    ck("... once: the timer is restarted only by a character or a read (5.3.5)", !top->irq_rx);
    // RET clear: no timeout (5.3.5)
    wr(IER, 0x08);
    rx_send(0, 'p', 8, -1, bit);
    rx_wait(0);
    clkp(tick * 8);
    ck("RET clear: a character below the threshold waits (5.3.5)", !top->irq_rx);
    wr(IER, 0x28);
    rx_send(0, 'q', 8, -1, bit);
    rx_wait(0);
    k = 0;
    while (!top->irq_rx && k++ < 200000) clkp(1);
    rx_good(0, "RET again: both delivered", 3, {'p', 'q'});
    // RTPR zero disables it (5.3.5)
    wrw(RTPRH, 0);
    k = 0;
    clkp(tick * 8);
    ck("RTPR 0: no timeout exception (5.3.5)", !top->irq_rx);
    // the end of a break (8.2.7 note): a timeout exception after the break exception
    wrw(RTPRH, 0);
    wr(COR4, 0);
    rx_break(0, bit * 12, bit);
    rx_wait(0); clkp(bit);
    v = iack(3);
    ckv("break exception", rd(RISRL), 0x01);
    rd(RDR); wr(REOIR, 0);
    clkp(4);
    v = iack(3);
    ck("end of break with RET: a receive exception (8.2.7)", iack_hit);
    ckv("... with Timeout set", rd(RISRL), 0x80);
    wr(REOIR, 0x08);
    wr(IER, 0);
}

static void test_iack() {
    printf("acknowledge, priorities, nesting ([DS] 5.2.1, 5.2.4, 5.2.5.1, 8.5.1.4)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(0, sel, bpr, 0x17);
    wr(CAR, 0);
    wr(IER, 0x08);
    rx_send(0, 'r', 8, -1, bit);
    rx_wait(0); clkp(bit);
    ck("receive pending", top->irq_rx);
    iack(2);
    ck("acknowledge at the transmit level with only receive pending: not answered (5.2.5.1 rule 2)", !iack_hit);
    iack(1);
    ck("... nor at the modem level", !iack_hit);
    ck("... and the request is still there", top->irq_rx);
    ckv("... STK untouched", rd(STK), 0x00);
    iack(0x83);
    ck("A7 is not compared: x83 is level 3 (5.2.4)", iack_hit);
    rd(RDR); wr(REOIR, 0);
    // equal PILRs: receive, then transmit, then modem (5.2.4.1)
    pilrs(5, 5, 5);
    wr(COR4, 0x80);                 // DSRzd
    wr(IER, 0x89);                  // Mdm, RxD, TxD
    ext_dsr[0] = 0;
    rx_send(0, 's', 8, -1, bit);
    rx_wait(0); clkp(bit);
    ck("all three requests up", top->irq_rx && top->irq_tx && top->irq_mdm);
    unsigned v = iack(5);
    ckv("equal PILRs: receive first (5.2.4.1)", v & 3, 3);
    // nesting: a second acknowledge inside the service (5.2.1)
    v = iack(5);
    ckv("acknowledged inside it: transmit next", v & 3, 2);
    ckv("STK: CLvl 10 transmit, MLvl 11 receive: xC2 (8.5.1.4)", rd(STK), 0xc2);
    v = iack(5);
    ckv("then modem", v & 3, 1);
    ckv("STK: CLvl 01, MLvl 10, TLvl 11: x65 (8.5.1.4)", rd(STK), 0x65);
    ckv("MISR in the modem service: DSR changed (8.5.4.3)", rd(MISR), 0x80);
    ckv("TFTC is not readable outside its own context (model)", rd(TFTC), 0);
    wr(MEOIR, 0);
    ckv("MEOIR pops: CLvl 10 again", rd(STK), 0xc2);
    ckv("TFTC readable again in the transmit service", rd(TFTC), 16);
    wr(TEOIR, 0x08);
    ckv("TEOIR pops: CLvl 11", rd(STK), 0x81);
    wr(TEOIR, 0x08);
    ckv("a TEOIR in the receive service is not its EOIR: STK still x81 (model)", rd(STK), 0x81);
    ckv("RDR of the receive service", rd(RDR), 's');
    wr(REOIR, 0);
    ckv("REOIR: no interrupt active", rd(STK), 0x00);
    ext_dsr[0] = 1;
    wr(IER, 0);
    clkp(4);
    // an EOIR outside a context does nothing (model)
    wr(TEOIR, 0);
    ckv("an EOIR with nothing active leaves STK at 00 (model)", rd(STK), 0x00);
}

static void test_modem() {
    printf("modem inputs and interrupts ([DS] 8.2.5, 8.2.6, 8.4.4, 8.5.4)\n");
    reset();
    pilrs(3, 2, 1);
    wr(CAR, 3);
    wr(LIVR, 0x30);
    ckv("MSVR, every input high: DSR CD CTS read 0 (8.4.4)", rd(MSVR_DTR) & 0xe0, 0x00);
    ext_dsr[3] = 0; ext_dcd[3] = 0; ext_cts[3] = 0;
    clkp(4);
    ckv("MSVR, every input low: 1 1 1 (positive-true)", rd(MSVR_DTR) & 0xe0, 0xe0);
    ext_dsr[3] = 1; ext_dcd[3] = 1; ext_cts[3] = 1;
    clkp(4);
    wr(COR4, 0x20);                 // CTSzd: CTS* one to zero
    wr(IER, 0x80);
    clkp(4);
    ck("no change, no request", !top->irq_mdm);
    ext_cts[3] = 0;
    clkp(4);
    ck("CTS* falls with CTSzd: IREQ1* (8.2.5, 8.5.1.2)", top->irq_mdm);
    ckv("MIR: Men Mact, Mvct 01, channel 3: xC7 (8.5.4.2)", rd(MIR), 0xc7);
    unsigned v = iack(1);
    ck("answered at MPILR's level", iack_hit);
    ckv("vector LIVR | 01 (5.2.3)", v, 0x31);
    ckv("MISR CTSChg (bit 5) (8.5.4.3)", rd(MISR), 0x20);
    wr(MEOIR, 0);
    ckv("MIR Meoi (8.5.4.2)", rd(MIR) & 0xe0, 0x20);
    ext_cts[3] = 1;
    clkp(4);
    ck("CTS* rises: not selected in COR5, no request", !top->irq_mdm);
    wr(COR5, 0x20);                 // CTSod
    ext_cts[3] = 0; clkp(4);
    ck("falls: CTSzd gives a request", top->irq_mdm);
    iack(1); wr(MEOIR, 0);
    ext_cts[3] = 1; clkp(4);
    ck("rises: CTSod gives one too (8.2.6)", top->irq_mdm);
    iack(1);
    ckv("... MISR CTSChg", rd(MISR), 0x20);
    wr(MEOIR, 0);
    wr(COR4, 0xc0); wr(COR5, 0x00);
    ext_dsr[3] = 0; ext_dcd[3] = 0; clkp(4);
    iack(1);
    ckv("DSR* and CD* fall: DSRChg and CDChg (bits 7, 6)", rd(MISR), 0xc0);
    wr(MEOIR, 0);
    ext_dsr[3] = 1; ext_dcd[3] = 1; clkp(4);
    ck("rises not selected", !top->irq_mdm);
    wr(IER, 0x00);
    ext_dsr[3] = 0; clkp(4);
    wr(IER, 0x80); clkp(4);
    ck("a change while IER Mdm was clear is not reported (model)", !top->irq_mdm);
    ext_dsr[3] = 1;
    wr(IER, 0);
}

static void test_ccr() {
    printf("channel commands, special characters ([DS] 6.2.5, 8.4.1, 8.4.2)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    wr(CAR, 0);
    wr(CCR, ENTX);
    ckv("a command reads back until it is accepted (8.4.1)", rd(CCR), ENTX);
    clkp(CMD / 2);
    ckv("... still there half way through its CMD_CLKS (model)", rd(CCR), ENTX);
    int k = 0;
    while (rd(CCR) && k++ < 1000) clkp(1);
    ckv("... then the CCR reads 0", rd(CCR), 0);
    ckv("EnTx sets CSR TxEn (bit 3)", rd(CSR), 0x08);
    wr(CCR, DISTX);
    wr(CCR, ENRX);                   // while DisTx is pending (8.4.1: wait for 0 first)
    k = 0;
    while (rd(CCR) && k++ < 1000) clkp(1);
    ckv("a command written while one is pending is ignored (model)", rd(CSR), 0x00);
    cmd(ENTX);
    cmd(DISTX);
    ckv("DisTx clears it", rd(CSR), 0x00);
    cmd(ENRX | DISRX);
    ckv("EnRx and DisRx together: disable is processed after enable (8.4.1)", rd(CSR) & 0x80, 0x00);
    // Clear Channel: FIFOs cleared, transmitter and receiver disabled
    async_setup(0, sel, bpr, 0x17);
    wr(CAR, 0);
    cmd(DISTX);
    wr(IER, 0x01);
    tx_service(0, "lost", 4);
    wr(CAR, 0); wr(IER, 0);
    cmd(CLRCH);
    ckv("ClrCh disables both (8.4.1)", rd(CSR), 0x00);
    size_t n0 = txc[0].size();
    cmd(ENTX);
    clkp(bit * 50);
    ckv("... the transmit FIFO was cleared: nothing goes", (unsigned)(txc[0].size() - n0), 0);
    // NetBSD's open: Clear | EnRx | EnTx in one command
    cmd(CLRCH | ENRX | ENTX);
    ckv("Clear with both enables: enabled after (8.4.1 order)", rd(CSR), 0x88);
    // ClrRcv (mode 2): the receive FIFO, not RxEn (8.4.1)
    wr(IER, 0x08); wr(COR4, 0x05);
    rx_send(0, 'k', 8, -1, bit);
    rx_wait(0); clkp(bit);
    cmd(0x80 | 0x10);
    ckv("ClrRcv keeps RxEn (8.4.1)", rd(CSR) & 0x80, 0x80);
    wr(COR4, 0x00);
    clkp(4);
    ck("... and the character is gone", !top->irq_rx);
    wr(IER, 0);

    // the transmitter disabled mid-stream: the current character ends,
    // nothing more goes until it is enabled (6.2)
    wr(IER, 0x01);
    n0 = txc[0].size();
    tx_service(0, "WXYZ", 4);
    wr(CAR, 0); wr(IER, 0);
    clkp(bit * 3);                   // W is going, X waits in the holding register
    cmd(DISTX);
    clkp(bit * 40);
    ckv("DisTx while sending: the current character finishes, no more (6.2)", (unsigned)(txc[0].size() - n0), 1);
    cmd(ENTX);
    clkp(bit * 40);
    ckv("... EnTx: the other three follow", (unsigned)(txc[0].size() - n0), 4);
    if (txc[0].size() >= n0 + 4) ckv("... X next", txc[0][n0 + 1].second, 'X');

    // Send Special Character (6.2.5, 8.4.2): sent even with the
    // transmitter disabled; STCR clears when accepted
    cmd(DISTX);
    wr(SCHR4, 'S');
    n0 = txc[0].size();
    size_t from = txlog[0].size();
    wr(STCR, 0x0c);                  // SndSpc, special character 4
    k = 0;
    while (rd(STCR) && k++ < 100000) clkp(1);
    ckv("STCR cleared once the special character is accepted (8.4.2)", rd(STCR), 0);
    clkp(bit * 11);
    ckv("SCHR4 sent although the transmitter is disabled (6.2.5)", (unsigned)(txc[0].size() - n0), 1);
    if (txc[0].size() > n0) ckv("... the character", txc[0].back().second, 'S');
    Frame f = tx_frame(0, from, bit, 10);
    ckv("... on TxD", f.bits, ('S' << 1) | 0x200);
    // NetBSD's console putc: SCHR4 + STCR, wait for STCR 0, again
    const char *msg = "hi!";
    n0 = txc[0].size();
    for (int i = 0; i < 3; i++) {
        wr(SCHR4, msg[i]);
        wr(STCR, 0x0c);
        k = 0;
        while (rd(STCR) && k++ < 100000) clkp(1);
    }
    clkp(bit * 12);
    ckv("three special characters back to back", (unsigned)(txc[0].size() - n0), 3);
    if (txc[0].size() >= n0 + 3) {
        ck("... in order", txc[0][n0].second == 'h' && txc[0][n0 + 1].second == 'i' && txc[0][n0 + 2].second == '!');
        ckr("... ten bits apart", (long)(txc[0][n0 + 2].first - txc[0][n0 + 1].first), 10 * bit, 10 * bit);
    }
    wr(SCHR3, 0x33);
    n0 = txc[0].size();
    wr(STCR, 0x0b);                  // special character 3
    k = 0;
    while (rd(STCR) && k++ < 100000) clkp(1);
    clkp(bit * 11);
    ck("SSPC 3 sends SCHR3 (table 14)", txc[0].size() == n0 + 1 && txc[0].back().second == 0x33);
    wr(SCHR2, 0x13);
    wr(STCR, 0x0a);
    k = 0;
    while (rd(STCR) && k++ < 100000) clkp(1);
    ckv("sending SCHR2 (XOFF): CSR RxFloff (bit 6) (6.2.2)", rd(CSR) & 0x60, 0x40);
    wr(SCHR1, 0x11);
    wr(STCR, 0x09);
    k = 0;
    while (rd(STCR) && k++ < 100000) clkp(1);
    ckv("sending SCHR1 (XON): RxFlon (bit 5), RxFloff clear", rd(CSR) & 0x60, 0x20);
    cmd(ENRX);
    ckv("EnRx clears both (8.4.1)", rd(CSR) & 0x60, 0x00);
    clkp(bit * 12);
}

static void test_etc() {
    printf("embedded transmit commands and CR/NL ([DS] 6.2.4, table 13, 8.2.3, 8.2.8)\n");
    reset();
    pilrs(3, 2, 1);
    const int sel = 0, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(2, sel, bpr, 0x17);
    wr(CAR, 2);
    wr(TPR, 1);
    const long tick = 2048;
    wr(COR2, 0x20);                         // ETC
    wr(IER, 0x01);
    size_t n0 = txc[2].size();
    size_t from = txlog[2].size();
    // 167Bug's BREAK: 00 81, 00 82 xx, 00 83
    tx_service(2, "\x00\x81\x00\x82\x10\x00\x83" "A", 8);
    wr(CAR, 2); wr(IER, 0);
    clkp(tick * 24 + bit * 12);
    size_t s = from;
    auto &L = txlog[2];
    while (s < L.size() && L[s] == 1) s++;
    long low = run_len(2, s);
    ckr("send break, delay x10, stop break: TxD low for the delay (table 13)", low, 15 * tick, 17 * tick + 2 * bit);
    ckv("one character, A, after it; the commands are not characters", (unsigned)(txc[2].size() - n0), 1);
    if (txc[2].size() > n0) ckv("... A", txc[2].back().second, 'A');
    // send break, stop break: at least one character time (table 13)
    wr(IER, 0x01);
    from = txlog[2].size();
    tx_service(2, "\x00\x81\x00\x83", 4);
    wr(CAR, 2); wr(IER, 0);
    clkp(bit * 24);
    s = from;
    while (s < L.size() && L[s] == 1) s++;
    low = run_len(2, s);
    ckr("send break then stop break: low one character time (10 bits) (6.2.4)", low, 10 * bit, 10 * bit + bit);
    // a delay without a break holds the line marking (table 13)
    wr(IER, 0x01);
    n0 = txc[2].size();
    tx_service(2, "B\x00\x82\x08" "C", 5);
    wr(CAR, 2); wr(IER, 0);
    clkp(tick * 12 + bit * 24);
    ckv("B, delay, C: two characters", (unsigned)(txc[2].size() - n0), 2);
    if (txc[2].size() >= n0 + 2)
        ckr("... C starts the delay after B ends", (long)(txc[2][n0 + 1].first - txc[2][n0].first),
            7 * tick + 10 * bit, 8 * tick + 10 * bit + bit);
    // 00 00 sends one NUL (table 13)
    wr(IER, 0x01);
    n0 = txc[2].size();
    tx_service(2, "\x00\x00", 2);
    wr(CAR, 2); wr(IER, 0);
    clkp(bit * 12);
    ckv("00 00: one NUL", (unsigned)(txc[2].size() - n0), 1);
    if (txc[2].size() > n0) ckv("... x00", txc[2].back().second, 0x00);
    // ETC clear: x00 is data
    wr(COR2, 0x00);
    wr(IER, 0x01);
    n0 = txc[2].size();
    tx_service(2, "\x00\x81", 2);
    wr(CAR, 2); wr(IER, 0);
    clkp(bit * 22);
    ckv("ETC clear: 00 81 is two characters (8.2.3)", (unsigned)(txc[2].size() - n0), 2);
    // ONLCR, OCRNL (8.2.8)
    wr(COR7, 0x02);
    wr(IER, 0x01);
    n0 = txc[2].size();
    tx_service(2, "a\n", 2);
    wr(CAR, 2); wr(IER, 0);
    clkp(bit * 34);
    ckv("ONLCR: NL sent as CR NL (8.2.8)", (unsigned)(txc[2].size() - n0), 3);
    if (txc[2].size() >= n0 + 3)
        ck("... a CR NL", txc[2][n0].second == 'a' && txc[2][n0 + 1].second == 0x0d && txc[2][n0 + 2].second == 0x0a);
    wr(COR7, 0x01);
    wr(IER, 0x01);
    n0 = txc[2].size();
    tx_service(2, "\r", 1);
    wr(CAR, 2); wr(IER, 0);
    clkp(bit * 12);
    ck("OCRNL: CR sent as NL", txc[2].size() == n0 + 1 && txc[2].back().second == 0x0a);
    wr(COR7, 0);
}

static void test_loop_host() {
    printf("loopback, the host character port ([DS] 8.2.3, 8.3.2.2)\n");
    reset();
    pilrs(3, 2, 1);
    {
        // TXCIN/RXCIN as an n-times clock (5.5, table 4: ClkSel 110):
        // a 20-CLK clock and divisor 3 make a bit of 4 x 20 = 80 CLK
        xclk_half = 10;
        async_setup(1, 6, 3, 0x17);
        wr(CAR, 1);
        wr(TCOR, (6 << 5) | 0x02);           // external clock, LLM
        wr(IER, 0x09);
        size_t from = txlog[1].size();
        tx_service(1, "E", 1);
        wr(CAR, 1); wr(IER, 0x08);
        int k = 0;
        while (!top->irq_rx && k++ < 40000) clkp(1);
        Frame f = tx_frame(1, from, 80, 10);
        ckr("external clock: a bit is (divisor + 1) TXCIN periods (5.5)", run_len(1, (size_t)f.start), 79, 81);
        ckv("... the frame", f.bits, ('E' << 1) | 0x200);
        rx_good(1, "... received on RXCIN's clock", 3, {'E'});
        wr(TCOR, 0); wr(RCOR, 0);
        xclk_half = 0;
    }
    const int sel = 1, bpr = 0x40;
    const long bit = bitclk(sel, bpr);
    async_setup(0, sel, bpr, 0x17);
    wr(CAR, 0);
    wr(TCOR, (sel << 5) | 0x02);             // LLM
    wr(IER, 0x09);
    tx_service(0, "L", 1);
    wr(CAR, 0); wr(IER, 0x08);
    int k = 0;
    while (!top->irq_rx && k++ < 40000) clkp(1);
    rx_good(0, "local loopback: TxD into the receiver (8.3.2.2)", 3, {'L'});
    wr(TCOR, sel << 5);
    wr(COR2, 0x08);                          // RLM
    size_t from = txlog[0].size();
    rx_send(0, 0x6e, 8, -1, bit);
    rx_wait(0); clkp(bit);
    Frame f = tx_frame(0, from, bit, 10);
    ckv("remote loopback: RxD back out on TxD (8.2.3 bit 3)", f.bits, (0x6e << 1) | 0x200);
    rx_good(0, "... and received", 3, {0x6e});
    wr(COR2, 0);
    // the character port: offered characters enter as if from RxD
    ck("rx_char_ready with the receiver enabled and idle (model)", top->rx_char_ready & 1);
    offer[0] = 'H';
    clkp(2);
    ck("... taken", offer[0] < 0);
    ck("... not ready while it is on the line (model)", !(top->rx_char_ready & 1));
    uint64_t t0 = taken_at[0];
    k = 0;
    while (!top->irq_rx && k++ < 40000) clkp(1);
    ckr("its interrupt comes when a line character's would: 9.5 bits", (long)(clks - t0),
        (long)(9.5 * bit) - bit / 4, (long)(9.5 * bit) + bit / 4);
    rx_good(0, "... H", 3, {'H'});
    offer[0] = 'I';
    k = 0;
    while (offer[0] >= 0 && k++ < 40000) clkp(1);
    // (to within one receive clock: a character is offered between them)
    ckr("the next is taken a whole character (10 bits) after the first (model)",
        (long)(taken_at[0] - t0), 10 * bit - CLKDIV[sel], 10 * bit + bit / 2);
    k = 0;
    while (!top->irq_rx && k++ < 40000) clkp(1);
    rx_good(0, "... I", 3, {'I'});
    clkp(bit);                       // I's stop bit has left the line
    ck("idle again: ready", top->rx_char_ready & 1);
    cmd(DISRX);
    clkp(2);
    ck("receiver disabled: not ready", !(top->rx_char_ready & 1));
    cmd(ENRX);
}

// 167Bug 2.3's console driver against the core: the init and the polled
// putc/getc, in the order its code at FF82975A, FF829E32 and FF829EDC
// makes the accesses (doc/cd2401.md). PCCchip2 IRQ bits are the IREQ
// lines; its PIACK reads are acknowledges at $02 (transmit, $FFF42025)
// and $03 (receive, $FFF42027) [PRG 3-28, 3-29].
static int bug_poll_rx(int chan) {
    // FF829EDC: if the receive IRQ is up, PIACK, decide by the vector
    if (!top->irq_rx) return -1;
    unsigned v = iack(3);
    if (!iack_hit) return -2;
    int lc = (rd(LICR) & 0x0c) >> 2;
    int ch = -1;
    if ((v & 3) == 0) {
        unsigned risr = rd(RISRL);
        if (risr & 0x80) { wr(REOIR, 0x08); return -1; }
    }
    unsigned n = rd(RFOC);
    for (unsigned i = 0; i < n; i++) { int c = rd(RDR); if (lc == chan) ch = c; }
    wr(REOIR, n ? 0x00 : 0x08);
    return ch;
}
static bool bug_putc(int chan, int c) {
    // FF829E32: loop { if tx IRQ: PIACK; LICR == chan ? TDR, TEOIR 0 :
    // TEOIR 8; poll rx; poll modem }
    for (int tries = 0; tries < 200000; tries++) {
        if (top->irq_tx) {
            iack(2);
            if (!iack_hit) return false;
            if (((rd(LICR) & 0x0c) >> 2) == chan) {
                wr(TDR, c); wr(TEOIR, 0x00);
                return true;
            }
            wr(TEOIR, 0x08);
        }
        bug_poll_rx(chan);
        if (top->irq_mdm) { iack(1); wr(MEOIR, 0x00); }
        clkp(1);
    }
    return false;
}

static void test_167bug() {
    printf("167Bug 2.3's console sequences\n");
    reset();
    const int chan = 0;
    // FF82975A: wait for GFRCR, CAR, IER = 0, TPR, PILRs 1 2 3
    int k = 0;
    while (rd(GFRCR) == 0 && k++ < 100000) clkp(1);
    ck("GFRCR nonzero (the loop at FF82976E ends)", rd(GFRCR) != 0);
    ck("... and not 8, so 167Bug takes the one-command path (FF82991C)", rd(GFRCR) != 8);
    wr(CAR, chan); wr(IER, 0);
    wr(TPR, 0x0a);
    wr(MPILR, 1); wr(TPILR, 2); wr(RPILR, 3);
    cmd(DISTX | DISRX);                        // CCR 05
    cmd(CLRCH);                                // CCR 40
    wr(CMR, 0x02);
    wr(COR1, 0x17);                            // 8 bits, no parity (FF829C9C)
    wr(COR2, 0x00); wr(COR3, 0x02);            // 1 stop (FF829D7E)
    wr(COR4, 0); wr(COR5, 0); wr(COR6, 0); wr(COR7, 0);
    // FF829DAE, the 9600 entry of its table at FF85E890: 40 20 01
    wr(TBPR, 0x40); wr(TCOR, 0x20); wr(RBPR, 0x40); wr(RCOR, 0x01);
    wr(CPSR, 0);
    wr(SCHR1, 0); wr(SCHR2, 0); wr(SCHR3, 0); wr(SCHR4, 0);
    wr(SCRH, 0); wr(SCRL, 0);
    wr(RTPRH, 0); wr(RTPRL, 1);
    cmd(INITCH);                               // CCR 20
    cmd(ENTX | ENRX);                          // CCR 0A
    wr(IER, 0x0b);
    wr(MSVR_RTS, 1); wr(MSVR_DTR, 2);
    ckv("after init: CSR TxEn RxEn", rd(CSR), 0x88);
    ck("... RTS* and DTR* asserted", !(top->rts_n & 1) && !(top->dtr_n & 1));
    const long bit = bitclk(1, 0x40);          // 9600
    size_t n0 = txc[chan].size();
    const char *msg = "167-Bug>";
    bool ok = true;
    for (int i = 0; msg[i]; i++) ok = ok && bug_putc(chan, msg[i]);
    ck("putc returns for every character", ok);
    clkp(bit * 90);                            // putc only fills the FIFO
    std::string got;
    for (size_t i = n0; i < txc[chan].size(); i++) got += (char)txc[chan][i].second;
    ck("the prompt leaves TxD in order", got == msg);
    if (txc[chan].size() >= n0 + 8)
        ckr("... at 9600 bit/s: eight characters in 80 bit times or less after the first",
            (long)(txc[chan][n0 + 7].first - txc[chan][n0].first), 7 * 10 * bit, 7 * 11 * bit);
    // getc: a typed character arrives and is read by the poll
    offer[chan] = 'g';
    int c = -1;
    k = 0;
    while (c < 0 && k++ < 100000) { clkp(1); c = bug_poll_rx(chan); }
    ckv("a typed character comes back through the receive poll", c, 'g');
    // BREAK (FF829B0E): COR2 ETC on, 00 81 00 82 FA 00 83, TPR x0A
    // ticks; shortened here to 00 82 04 (the same sequence)
    wr(CAR, chan);
    wr(COR2, 0x20);
    const char brk[] = "\x00\x81\x00\x82\x04\x00\x83";
    size_t from = txlog[chan].size();
    for (int i = 0; i < 7; i++) bug_putc(chan, brk[i]);
    // FF829BE4: TxEmpty seen in ten transmit services ends it
    int seen = 0;
    k = 0;
    while (seen < 10 && k++ < 2000000) {
        if (top->irq_tx) {
            iack(2);
            if (iack_hit && ((rd(LICR) & 0x0c) >> 2) == chan && (rd(TISR) & 0x02)) seen++;
            wr(TEOIR, 0x08);
        }
        clkp(1);
    }
    ckv("the BREAK ends: TxEmpty in ten services (FF829C14)", seen, 10);
    wr(CAR, chan);
    wr(COR2, 0x00);
    long longest = 0;
    for (size_t s = from; s < txlog[chan].size(); s++)
        if (txlog[chan][s] == 0 && (s == 0 || txlog[chan][s - 1] == 1)) longest = std::max(longest, run_len(chan, s));
    ckr("... TxD held low for the delay, 4 ticks of x0A x 2048 CLK", longest, 3 * 10 * 2048, 4 * 10 * 2048 + 11 * bit);
}


// =========================================================================
// DMA ([DS] 5.4, 8.6): the bus master, the A and B buffers, their status,
// the interrupts and the bus errors. The memory is dmem behind dma_*.

static void mem_put(uint32_t a, const char *b, int n) {
    for (int i = 0; i < n; i++) dmem[(a + i) & 0xffff] = (uint8_t)b[i];
}
static void dma_reset() {
    reset();
    memset(dmem, 0xee, sizeof dmem);
    dmlog.clear();
    pilrs(3, 2, 1);
}
// an asynchronous channel with DMA as CMR says (RxMode bit 7, TxMode bit 6),
// 8 bits no parity, Clk0 and a divisor of 8: a bit is 9 x 8 = 72 CLK
static const long DBIT = 72;
static void dma_chan(int ch, int cmr, int tcor = 0x02, int cor4 = 0) {
    wr(CAR, ch);
    wr(CMR, cmr);
    wr(COR1, 0x17); wr(COR2, 0); wr(COR3, 0x02); wr(COR4, cor4); wr(COR5, 0);
    wr(COR6, 0); wr(COR7, 0);
    wr(TCOR, tcor); wr(TBPR, 0x08);
    wr(RCOR, 0);    wr(RBPR, 0x08);
    wr(LIVR, 0x40 | ch << 3);
    cmd(INITCH);
}
// a descriptor: address, count, and the status last, since that hands it over ([DS] 5.4.7.1)
static void tdesc(int b, uint32_t a, int n, int sts) {
    wrw(b ? BTBADRU : ATBADRU, a >> 16); wrw(b ? BTBADRL : ATBADRL, a & 0xffff);
    wrw(b ? BTBCNT : ATBCNT, n); wr(b ? BTBSTS : ATBSTS, sts);
}
static void rdesc(int b, uint32_t a, int n, int sts) {
    wrw(b ? BRBADRU : ARBADRU, a >> 16); wrw(b ? BRBADRL : ARBADRL, a & 0xffff);
    wrw(b ? BRBCNT : ARBCNT, n); wr(b ? BRBSTS : ARBSTS, sts);
}
// wait for a transmit interrupt and acknowledge it at level 2: the channel, TISR (-1: none)
static int tx_irq(unsigned &tisr, int lim = 600000) {
    int k = 0;
    while (!top->irq_tx && k++ < lim) clkp(1);
    if (!top->irq_tx) return -1;
    iack(2);
    if (!iack_hit) return -2;
    int ch = rd(TIR) & 3;
    tisr = rd(TISR);
    return ch;
}
// ... a receive interrupt at level 3: the channel, vector type, RISRh, RISRl
static int rx_irq(unsigned &vec, unsigned &risrh, unsigned &risrl, int lim = 600000) {
    int k = 0;
    while (!top->irq_rx && k++ < lim) clkp(1);
    if (!top->irq_rx) return -1;
    vec = iack(3) & 3;
    if (!iack_hit) return -2;
    int ch = rd(RIR) & 3;
    risrh = rd(RISRH);
    risrl = rd(RISRL);
    return ch;
}
static unsigned rdw_a(int hi, int lo) { return rdw(hi) << 16 | rdw(lo); }
static int dm_count(int we) { int n = 0; for (auto &c : dmlog) n += c.we == we; return n; }
static int dm_bytes(int we) { int n = 0; for (auto &c : dmlog) if (c.we == we) n += c.sz + 1; return n; }
static bool sent(int ch, size_t n0, const char *s, int n) {
    if (txc[ch].size() != n0 + n) return false;
    for (int i = 0; i < n; i++) if (txc[ch][n0 + i].second != (uint8_t)s[i]) return false;
    return true;
}

static void test_dma_tx() {
    printf("DMA, transmit: buffers, bursts, status, interrupts ([DS] 5.4.2, 5.4.5, 5.4.7.2, 8.6.3, 8.6.5)\n");
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x100, "ABCDEFGH", 8);
    wr(IER, 0x01);
    tdesc(0, 0x100, 8, 0x03);                   // INTR, 2401own
    size_t n0 = txc[0].size();
    clkp(200);
    ckv("no bus cycle before the transmitter is enabled (5.4.7.1)", dmlog.size(), 0);
    ckv("... 2401own still set: the host's until the chip takes it (8.6.5.7)", rd(ATBSTS), 0x03);
    cmd(ENTX);
    unsigned tisr = 0;
    int ch = tx_irq(tisr);
    ckv("a buffer sent: interrupt for channel 0 (5.4.7.2)", ch, 0);
    ckv("TISR: EOB, buffer A, not TxEmpty or TxDat (8.5.3.4)", tisr, 0x20);
    wr(TEOIR, 0x00);
    ckv("eight bytes read as four 16-bit cycles (5.4)", dm_count(0), 4);
    ck("... at 0100, 0102, 0104, 0106", dmlog.size() == 4 && dmlog[0].addr == 0x100 && dmlog[1].addr == 0x102 &&
       dmlog[2].addr == 0x104 && dmlog[3].addr == 0x106);
    ck("... each a word", dmlog.size() == 4 && dmlog[0].sz == 1 && dmlog[3].sz == 1);
    ckv("ATBSTS: EOB set, 2401own cleared, INTR kept (8.6.5.7)", rd(ATBSTS), 0x22);
    ckv("DMABSTS: Ntbuf says buffer B is next, Tbusy clear (8.6.3)", rd(DMABSTS), 0x08);
    ckv("TCBADR is past the last byte read (8.6.5.9)", rdw_a(TCBADRU, TCBADRL), 0x108);
    clkp(DBIT * 10 * 9);
    ck("the eight characters go out in order (5.4.5)", sent(0, n0, "ABCDEFGH", 8));
    ckv("the buffer's own count is left alone (5.4.5: the chip copies it)", rdw(ATBCNT), 8);

    // chained: B follows A, and the next buffer is B
    dma_reset();
    dma_chan(0, 0x42, 0x00, 8);
    mem_put(0x100, "0123456789", 10);
    mem_put(0x200, "abcdefghij", 10);
    wr(IER, 0x01);
    tdesc(0, 0x100, 10, 0x03);
    tdesc(1, 0x200, 10, 0x03);
    n0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    ckv("chained: the first end of buffer is A's (TISR bit 3 clear)", tisr, 0x20);
    wr(TEOIR, 0x00);
    tx_irq(tisr);
    ckv("... then B's (TISR bit 3 set)", tisr, 0x28);
    wr(TEOIR, 0x00);
    clkp(DBIT * 10 * 24);
    ck("... twenty characters in order", sent(0, n0, "0123456789abcdefghij", 20));
    ckv("... ATBSTS and BTBSTS: EOB, 2401own clear, INTR kept", rd(ATBSTS) << 8 | rd(BTBSTS), 0x2222);
    ckv("... DMABSTS: Ntbuf back to A, idle", rd(DMABSTS), 0x00);

    // alignment: a buffer starting on an odd address is a byte, then words (5.4)
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x201, "VWXYZ", 5);
    wr(IER, 0x01);
    tdesc(0, 0x201, 5, 0x03);
    cmd(ENTX);
    tx_irq(tisr);
    wr(TEOIR, 0x00);
    ck("odd start, five bytes: a byte at 0201, words at 0202 and 0204 (5.4)",
       dmlog.size() == 3 && dmlog[0].sz == 0 && dmlog[0].addr == 0x201 &&
       dmlog[1].sz == 1 && dmlog[1].addr == 0x202 && dmlog[2].sz == 1 && dmlog[2].addr == 0x204);
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x200, "VWXYZ", 5);
    wr(IER, 0x01);
    tdesc(0, 0x200, 5, 0x03);
    cmd(ENTX);
    tx_irq(tisr);
    wr(TEOIR, 0x00);
    ck("even start, an odd count: words at 0200 and 0202, the last a byte at 0204 (5.4)",
       dmlog.size() == 3 && dmlog[0].sz == 1 && dmlog[1].sz == 1 && dmlog[1].addr == 0x202 &&
       dmlog[2].sz == 0 && dmlog[2].addr == 0x204);
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    wr(DMR, 0x08);                              // ByteDMA (8.6.1)
    mem_put(0x200, "VWXYZ", 5);
    wr(IER, 0x01);
    tdesc(0, 0x200, 5, 0x03);
    size_t m0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    wr(TEOIR, 0x00);
    ckv("DMR ByteDMA: five byte cycles (8.6.1)", dm_count(0) * 10 + dm_bytes(0), 55);
    clkp(DBIT * 10 * 6);
    ck("... the same characters", sent(0, m0, "VWXYZ", 5));

    // more than the FIFO holds: 40 bytes, a burst at a time
    dma_reset();
    dma_chan(0, 0x42, 0x00, 8);
    char pat[64];
    for (int i = 0; i < 64; i++) pat[i] = (char)(0x30 + i);
    mem_put(0x300, pat, 40);
    wr(IER, 0x01);
    tdesc(0, 0x300, 40, 0x03);
    n0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    wr(TEOIR, 0x00);
    clkp(DBIT * 10 * 42);
    ck("40 bytes: all of them, in order, none lost to the 16-byte FIFO (5.4)", sent(0, n0, pat, 40));
    ckv("... each read once", dm_bytes(0), 40);
    ck("... a burst of at most 16 bytes: the first is eight word cycles",
       dmlog.size() >= 8 && dmlog[7].addr == 0x30e);

    // TxMpty: asked for while the transmitter is enabled and the channel empty
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x100, "xyz", 3);
    wr(IER, 0x02);                              // TxMpty
    tdesc(0, 0x100, 3, 0x01);                   // no INTR
    n0 = txc[0].size();
    cmd(ENTX);
    clkp(DBIT * 10 * 2);
    ck("TxMpty with a buffer still being sent: no request (5.4.7.2)", !top->irq_tx);
    tx_irq(tisr);
    ckv("... then TxEmpty alone", tisr, 0x02);
    wr(TEOIR, 0x08);
    ck("three characters went out first", sent(0, n0, "xyz", 3));
    clkp(100);
    ck("... and it asks again: the channel is still empty", top->irq_tx);
    tx_irq(tisr);
    wr(TEOIR, 0x08);
    cmd(DISTX);
    clkp(100);
    ck("... until the transmitter is disabled", !top->irq_tx);
    ckv("ATBSTS: no INTR, so no end-of-buffer request: EOB, 2401own clear", rd(ATBSTS), 0x20);

    // two channels at once: the bus goes to one burst at a time
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    dma_chan(1, 0x42, 0x00);
    for (int i = 0; i < 16; i++) { pat[i] = (char)('a' + i); pat[16 + i] = (char)('A' + i); }
    mem_put(0x100, pat, 16);
    mem_put(0x200, pat + 16, 16);
    wr(CAR, 0); tdesc(0, 0x100, 16, 0x01);
    wr(CAR, 1); tdesc(0, 0x200, 16, 0x01);
    n0 = txc[0].size();
    size_t n1 = txc[1].size();
    wr(CAR, 0); cmd(ENTX);
    wr(CAR, 1); cmd(ENTX);
    clkp(DBIT * 10 * 19);
    ck("two channels: channel 0's sixteen characters", sent(0, n0, pat, 16));
    ck("... and channel 1's", sent(1, n1, pat + 16, 16));
    ckv("... each buffer read once, 32 bytes in all", dm_bytes(0), 32);
}

static void test_dma_rx() {
    printf("DMA, receive: A and B, the timeout, exceptions, gaps ([DS] 5.4.7, 8.6.4, 8.5.2)\n");
    // end to end: 20 bytes out of the transmitter, the first eight into receive buffer A, the rest into B
    dma_reset();
    dma_chan(0, 0xc2, 0x02, 8);
    wr(TPR, 0x0a);
    wrw(RTPRH, 2);
    wr(IER, 0x20);                              // the receive timeout exception
    char pat[32];
    for (int i = 0; i < 32; i++) pat[i] = (char)(0x41 + i);
    mem_put(0x100, pat, 20);
    tdesc(0, 0x100, 20, 0x01);
    rdesc(0, 0x300, 8, 0x01);
    rdesc(1, 0x400, 16, 0x01);
    ckv("DMABSTS: next receive buffer is A, none busy", rd(DMABSTS) & 3, 0);
    size_t n0 = txc[0].size();
    cmd(ENTX | ENRX);
    unsigned vec = 9, rh = 0, rl = 0;
    int ch = rx_irq(vec, rh, rl);
    ckv("buffer A full: a receive interrupt for channel 0", ch, 0);
    ckv("... of the exception type (5.4.7.6)", vec, 0);
    ckv("RISRh: EOB, buffer A (8.5.2.4)", rh, 0x20);
    ckv("RISRl: nothing", rl, 0x00);
    wr(REOIR, 0x08);
    ckv("ARBSTS: EOB, 2401own cleared (8.6.4.7)", rd(ARBSTS), 0x20);
    ckv("ARBCNT unchanged: the buffer was filled (5.4.7, example 2)", rdw(ARBCNT), 8);
    ck("the eight bytes are in memory at 0300", memcmp(&dmem[0x300], pat, 8) == 0);
    ck("... and nothing was written past them", dmem[0x308] == 0xee);
    ch = rx_irq(vec, rh, rl);
    ckv("the transmitter stops at 20: the receive timeout, channel 0", ch, 0);
    ckv("RISRl: Timeout (8.5.2.3)", rl, 0x80);
    ckv("RISRh: buffer B is the one in use", rh, 0x08);
    ckv("RCBADR is the next free place in B: 0400 + 12 (8.6.4.10)", rdw_a(RCBADRU, RCBADRL), 0x40c);
    ck("the twelve bytes are in B, flushed by the timeout (5.3.5)", memcmp(&dmem[0x400], pat + 8, 12) == 0);
    ck("... and not one more", dmem[0x40c] == 0xee);
    wr(REOIR, 0x80);                            // TermBuff (5.4.7.7)
    ckv("TermBuff: BRBSTS untouched: 2401own is the host's to clear (5.4.7.6)", rd(BRBSTS), 0x01);
    ckv("... Rbusy clear; Nrbuf says A next", rd(DMABSTS) & 3, 0);
    ck("... and all 20 characters went out", txc[0].size() == n0 + 20);

    // exceptions: a framing error on the third character, three ways to end it
    for (int mode = 0; mode < 3; mode++) {
        dma_reset();
        dma_chan(1, 0x82, 0x00, 0);
        wr(TPR, 0x0a);
        wrw(RTPRH, 2);
        wr(IER, 0x28);
        rdesc(0, 0x500, 16, 0x01);
        cmd(ENRX);
        rx_send(1, 'a', 8, -1, DBIT);
        rx_send(1, 'b', 8, -1, DBIT);
        rx_send(1, 'X', 8, -1, DBIT, 0);
        rx_send(1, 'c', 8, -1, DBIT);
        ch = rx_irq(vec, rh, rl);
        char b[128];
        snprintf(b, sizeof b, "exception %d: the interrupt, channel 1", mode);
        ckv(b, ch, 1);
        ckv("... exception vector", vec, 0);
        ckv("... RISRl: FE (8.5.2.3)", rl, 0x02);
        ckv("... RCBADR: the two characters before it are in memory, it is not", rdw_a(RCBADRU, RCBADRL), 0x502);
        ck("... a and b at 0500", dmem[0x500] == 'a' && dmem[0x501] == 'b' && dmem[0x502] == 0xee);
        wr(REOIR, mode == 0 ? 0x00 : mode == 1 ? 0x40 : 0x03);
        rx_irq(vec, rh, rl);
        ckv("... then the timeout", rl, 0x80);
        wr(REOIR, 0x80);
        const uint8_t want0[] = {'a', 'b', 'X', 'c', 0xee};
        const uint8_t want1[] = {'a', 'b', 'c', 0xee};
        const uint8_t want2[] = {'a', 'b', 0xee, 0xee, 0xee, 'X', 'c', 0xee};
        const uint8_t *w = mode == 0 ? want0 : mode == 1 ? want1 : want2;
        int n = mode == 0 ? 5 : mode == 1 ? 4 : 8;
        snprintf(b, sizeof b, mode == 0 ? "REOIR 00: the exception character goes to memory (5.4.7)" :
                 mode == 1 ? "REOIR DiscExc: it is not transferred (8.5.2.7)" :
                 "REOIR gap 3: three places left, none written, then X and c (8.5.2.7)");
        ck(b, memcmp(&dmem[0x500], w, n) == 0);
    }

    // an exception after an end-of-buffer service is an exception service: DiscExc still works
    dma_reset();
    dma_chan(1, 0x82, 0x00, 0);
    wr(TPR, 0x0a);
    wrw(RTPRH, 2);
    wr(IER, 0x28);
    rdesc(0, 0x700, 2, 0x01);
    rdesc(1, 0x710, 8, 0x01);
    cmd(ENRX);
    rx_send(1, 'a', 8, -1, DBIT);
    rx_send(1, 'b', 8, -1, DBIT);
    rx_send(1, 'X', 8, -1, DBIT, 0);
    rx_send(1, 'c', 8, -1, DBIT);
    ch = rx_irq(vec, rh, rl);
    ckv("after a full buffer: RISRh EOB", rh, 0x20);
    wr(REOIR, 0x08);
    ch = rx_irq(vec, rh, rl);
    ckv("... then the framing error, an exception service", rl, 0x02);
    wr(REOIR, 0x40);
    rx_irq(vec, rh, rl);
    wr(REOIR, 0x80);
    ck("... DiscExc drops X: c is B's first byte", dmem[0x710] == 'c' && dmem[0x711] == 0xee);

    // a receive buffer not given to the chip: the characters wait in the FIFO
    dma_reset();
    dma_chan(1, 0x82, 0x00, 0);
    wr(IER, 0x00);
    rdesc(0, 0x500, 4, 0x00);                   // not owned
    cmd(ENRX);
    rx_send(1, 'q', 8, -1, DBIT);
    rx_wait(1);
    clkp(DBIT * 4);
    ckv("no buffer owned: nothing is written (5.4.7)", dm_count(1), 0);
    wr(ARBSTS, 0x01);
    clkp(DBIT * 4);
    ck("... until the host hands one over: then the character goes", dmem[0x500] == 'q');
}

// 167Bug's ST2401 BAUD test (its code at FF839052): three bit rates one after
// the other on one channel, each a buffer of 246 characters (2..247) through
// loopback and DMA with two special characters in it (SCHR1 the first, SCHR2
// the 101st), ended by the receive timeout. The receive buffers are given to
// the chip once, before the first rate; each timeout service ends the buffer
// with TermBuff and does not touch 2401own (5.4.7.6), so the buffers come
// round again: A, B, A. (167Bug's own rates are 1.7 ms to 8 ms a character; here
// the character is 0.26 ms and the timeout 10 ms, in the same proportion.)
static void test_dma_baud() {
    printf("DMA, three rates in turn with special characters (167Bug ST2401 BAUD)\n");
    dma_reset();
    dma_chan(0, 0xc2, 0x02, 8);
    wr(TPR, 0x0a);
    wrw(RTPRH, 10);
    char pat[256];
    for (int i = 0; i < 246; i++) pat[i] = (char)(i + 2);
    mem_put(0x1000, pat, 246);
    wr(SCHR1, (uint8_t)pat[0]); wr(SCHR2, (uint8_t)pat[100]);
    wr(COR3, 0x12);                           // SCDE, one stop bit
    rdesc(0, 0x2000, 256, 0x01);
    rdesc(1, 0x2100, 256, 0x01);
    static const int sel[3] = {0, 0, 0}, bpr[3] = {0x40, 0x30, 0x20};
    for (int it = 0; it < 3; it++) {
        char b[96];
        wr(TBPR, bpr[it]); wr(RBPR, bpr[it]);
        wr(TCOR, (sel[it] << 5) | 0x02); wr(RCOR, sel[it]);
        memset(&dmem[0x2000], 0xee, 0x200);
        tdesc((rd(DMABSTS) >> 3) & 1, 0x1000, 246, 0x43);
        cmd(INITCH);
        wr(IER, 0x28);
        cmd(ENRX);
        cmd(ENTX);
        wr(IER, 0x2a);
        unsigned vec, rh, rl, tisr = 0;
        int seen1 = 0, seen2 = 0, tmo = 0, n = 0, buf = -1;
        while (n++ < 40 && !tmo) {
            if (top->irq_tx) {
                iack(2); rd(TIR); tisr = rd(TISR);
                wr(TEOIR, (tisr & 2) ? 0x08 : 0x00);
                if (tisr & 2) cmd(DISTX);
                continue;
            }
            if (rx_irq(vec, rh, rl, 3000000) < 0) { clkp(1000); continue; }
            if (buf < 0) buf = rh >> 3 & 1;
            if ((rl & 0x70) == 0x10) seen1++;
            if ((rl & 0x70) == 0x20) seen2++;
            if (rl & 0x80) tmo++;
            wr(REOIR, (rl & 0x80) ? 0x88 : 0x08);
        }
        snprintf(b, sizeof b, "rate %d: SCHR1, SCHR2, then the receive timeout", it);
        ck(b, seen1 == 1 && seen2 == 1 && tmo == 1);
        snprintf(b, sizeof b, "rate %d: buffer %c, as it comes round: A, B, A", it, 'A' + (buf < 0 ? 0 : buf));
        ckv(b, buf, it == 1);
        snprintf(b, sizeof b, "rate %d: all 246 characters are in it", it);
        ck(b, buf >= 0 && memcmp(&dmem[0x2000 + 0x100 * buf], pat, 246) == 0);
        wr(IER, 0);
    }
}

static void test_dma_err() {
    printf("DMA bus errors and BERCNT ([DS] 5.4.3, 5.4.7.5, 5.4.7.8, 8.6.2)\n");
    // transmit, BERCNT 0: the interrupt, 2401own cleared, Berr set, TCBADR at the failed burst
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x1000, "PQRS", 4);
    wr(IER, 0x01);
    dm_err_lo = 0x1000; dm_err_hi = 0x1fff; dm_nerr = 1;
    tdesc(0, 0x1000, 4, 0x03);
    size_t n0 = txc[0].size();
    cmd(ENTX);
    unsigned tisr = 0;
    int ch = tx_irq(tisr);
    ckv("a bus error with BERCNT 0: a transmit interrupt (5.4.3)", ch, 0);
    ckv("TISR: Berr, buffer A (8.5.3.4)", tisr, 0x80);
    ckv("ATBSTS: Berr set, 2401own cleared, INTR kept (8.6.5.7)", rd(ATBSTS), 0x82);
    ckv("TCBADR: where the failed transfer started (5.4.7.5)", rdw_a(TCBADRU, TCBADRL), 0x1000);
    clkp(DBIT * 10 * 2);
    ck("nothing went out: the transfer was ignored (5.4.3)", txc[0].size() == n0);
    wr(ATBSTS, 0x03);                           // 2401own again: retry
    wr(TEOIR, 0x00);
    tx_irq(tisr);
    ckv("without TermBuff and with 2401own set: retried, and the buffer completes", tisr, 0x20);
    wr(TEOIR, 0x00);
    clkp(DBIT * 10 * 5);
    ck("... PQRS goes out", sent(0, n0, "PQRS", 4));

    // TermBuff: the buffer is given up
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x1000, "PQRS", 4);
    wr(IER, 0x01);
    dm_nerr = -1;
    tdesc(0, 0x1000, 4, 0x03);
    n0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    ckv("always failing: the interrupt", tisr, 0x80);
    wr(TEOIR, 0x80);
    clkp(DBIT * 10 * 2);
    ck("TermBuff: it is not retried", !top->irq_tx && txc[0].size() == n0);
    ckv("... Tbusy clear, and ATBSTS as the bus error left it", (rd(ATBSTS) != 0x82) | (rd(DMABSTS) & 4), 0);
    dm_nerr = 0;

    // BERCNT: two retries without a word to the host
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x1000, "PQRS", 4);
    wr(IER, 0x01);
    wr(BERCNT, 2);
    dm_nerr = 2;
    tdesc(0, 0x1000, 4, 0x03);
    n0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    ckv("BERCNT 2, two bus errors: retried, and the first interrupt is the end of the buffer", tisr, 0x20);
    wr(TEOIR, 0x00);
    ckv("... BERCNT counted down to 0 (8.6.2)", rd(BERCNT), 0);
    clkp(DBIT * 10 * 5);
    ck("... PQRS goes out", sent(0, n0, "PQRS", 4));
    dm_nerr = 0;

    // no 2401own again and no TermBuff: DMA stays stopped on that buffer
    dma_reset();
    dma_chan(0, 0x42, 0x00);
    mem_put(0x1000, "PQRS", 4);
    wr(IER, 0x01);
    dm_nerr = 1;
    tdesc(0, 0x1000, 4, 0x03);
    n0 = txc[0].size();
    cmd(ENTX);
    tx_irq(tisr);
    wr(TEOIR, 0x00);
    clkp(DBIT * 10 * 6);
    ckv("no 2401own and no TermBuff: no retry, one bus cycle in all", dmlog.size(), 1);
    ck("... nothing went out and no further interrupt", txc[0].size() == n0 && !top->irq_tx);
    ckv("... ATBSTS still Berr, INTR", rd(ATBSTS), 0x82);
    dm_nerr = 0;

    // receive: the bus error stops DMA on that buffer; the character stays in the FIFO
    dma_reset();
    dma_chan(1, 0x82, 0x00);
    wr(IER, 0x28);
    dm_err_lo = 0x1000; dm_err_hi = 0x1fff; dm_nerr = 1;
    rdesc(0, 0x1000, 8, 0x01);
    rdesc(1, 0x600, 8, 0x01);
    cmd(ENRX);
    rx_send(1, 'p', 8, -1, DBIT);
    unsigned vec = 0, rh = 0, rl = 0;
    ch = rx_irq(vec, rh, rl);
    ckv("receive bus error: an interrupt for channel 1", ch, 1);
    ckv("RISRh: Berr, buffer A (8.5.2.4)", rh, 0x80);
    ckv("ARBSTS: Berr set, 2401own cleared (8.6.4.7)", rd(ARBSTS), 0x80);
    ckv("RCBADR: where the failed transfer started (5.4.7.8)", rdw_a(RCBADRU, RCBADRL), 0x1000);
    wr(REOIR, 0x80);                            // TermBuff: on to the next buffer
    clkp(DBIT * 20);
    ck("the character that failed goes to the next buffer, B (5.4.7.8)", dmem[0x600] == 'p');
    dm_nerr = 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vcd2401;
    test_reset();
    test_map();
    test_bitrate();
    test_tx_int();
    test_rx();
    test_cor6_7();
    test_flow();
    test_timeout();
    test_iack();
    test_modem();
    test_ccr();
    test_etc();
    test_loop_host();
    test_167bug();
    test_dma_tx();
    test_dma_rx();
    test_dma_err();
    test_dma_baud();
    printf("tb_cd2401: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
