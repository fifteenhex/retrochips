// tb_z85c30.cpp - the Z85C30 SCC core, checked against the data sheet.
//
//     make check-z85c30
//
// Sources: Zilog/AMD "Z8030/Z8530 SCC Technical Manual" (1986), here
// [TM] with its section or figure; the Z85C30 product specification in
// Zilog's 1995 "Serial Communications Controllers" data book, here [PS].
// Every expected value is derived from those statements and written out
// where it is used; none was taken from a run of the core.
//
// Time is counted in PCLK cycles. The board ties RTxC to PCLK on a
// Quadra (both 3.6864 MHz), so rtxc_en follows pclk_en unless a test
// slows it down to tell the two apart.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vz85c30.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <deque>
#include <utility>
#include <vector>

static Vz85c30 *top;
static int fails, checks;

enum { B = 0, A = 1 };
// RTxC cycles per synchronous bit cell: the core's SYNC_CELL, which
// tb_z85c30_sdlc16.cpp sets to 16 for a build with -GSYNC_CELL=16
#ifndef SYNC_CELL
#define SYNC_CELL 1
#endif
static const int CELL = SYNC_CELL;
static const int DIV = 3;         // clk per PCLK

// the world outside the chip
static int ext_rxd[2] = {1, 1}, ext_cts[2] = {1, 1}, ext_dcd[2] = {1, 1};
static int ext_sync[2] = {1, 1}, ext_trxc[2] = {0, 0};
static int iei = 1;
static int rtxc_div = 1;          // RTxC cycles are this many PCLKs
static bool cross = false;        // TxD A -> RxD B and TxD B -> RxD A
static std::deque<std::pair<int, int>> rxq[2];  // (level, pclks)

static uint64_t pclks;            // PCLK cycles so far
static std::vector<uint8_t> txlog[2];             // TxD per PCLK
static std::vector<uint8_t> trxlog[2];            // TRxC output per PCLK
static std::vector<std::pair<uint64_t, int>> txchars[2];  // (pclk, char)
static int last_oe;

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

static void drive() {
    for (int c = 0; c < 2; c++) {
        int r = cross ? ((top->txd >> (1 - c)) & 1) : ext_rxd[c];
        top->rxd = (top->rxd & ~(1u << c)) | (r << c);
    }
    top->cts_n = ext_cts[0] | ext_cts[1] << 1;
    top->dcd_n = ext_dcd[0] | ext_dcd[1] << 1;
    top->sync_n_in = ext_sync[0] | ext_sync[1] << 1;
    top->trxc_in = ext_trxc[0] | ext_trxc[1] << 1;
    top->iei = iei;
}

static void clk1(bool tick) {
    top->pclk_en = tick;
    top->rtxc_en = (tick && pclks % rtxc_div == 0) ? 3 : 0;
    drive();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    for (int c = 0; c < 2; c++)
        if (top->tx_char_valid >> c & 1)
            txchars[c].push_back({pclks, (int)(top->tx_char >> (8 * c) & 0xff)});
    top->pclk_en = 0;
    top->rtxc_en = 0;
    top->cs = 0;
    top->rx_char_valid = 0;
    drive();
    top->eval();
}

static void pclk(int n = 1) {
    for (int i = 0; i < n; i++) {
        for (int c = 0; c < 2; c++) {
            if (!cross && !rxq[c].empty()) {
                ext_rxd[c] = rxq[c].front().first;
                if (--rxq[c].front().second == 0) rxq[c].pop_front();
            }
        }
        clk1(true);
        for (int j = 1; j < DIV; j++) clk1(false);
        for (int c = 0; c < 2; c++) {
            txlog[c].push_back(top->txd >> c & 1);
            trxlog[c].push_back(top->trxc_out >> c & 1);
        }
        pclks++;
    }
}

// one bus access, on a clk that is not a PCLK tick, then one PCLK
static uint8_t bus(int rw, int ab, int dc, uint8_t d, int intack_n = 1) {
    top->cs = 1; top->rw = rw; top->ab = ab; top->dc = dc; top->din = d;
    top->intack_n = intack_n;
    drive(); top->eval();
    uint8_t v = top->dout;
    last_oe = top->dout_oe;
    clk1(false);
    top->intack_n = 1;
    pclk();
    return v;
}
static uint8_t ptrb(int r) { return r < 8 ? r : 0x08 | (r & 7); }  // Point High
static void wr(int ch, int r, uint8_t v) {
    if (r) bus(0, ch, 0, ptrb(r));
    bus(0, ch, 0, v);
}
static uint8_t rd(int ch, int r) {
    if (r) bus(0, ch, 0, ptrb(r));
    return bus(1, ch, 0, 0);
}
static void cmd(int ch, uint8_t c) { bus(0, ch, 0, c); }
static void dwr(int ch, uint8_t v) { bus(0, ch, 1, v); }
static uint8_t drd(int ch) { return bus(1, ch, 1, 0); }

static void reset() {
    top->rst = 1;
    pclk(4);
    top->rst = 0;
    for (int c = 0; c < 2; c++) {
        rxq[c].clear(); ext_rxd[c] = 1; ext_cts[c] = 1; ext_dcd[c] = 1;
        ext_sync[c] = 1; ext_trxc[c] = 0;
    }
    iei = 1; rtxc_div = 1; cross = false;
    pclk(4);
}
static void hwreset() { wr(A, 9, 0xc0); pclk(2); }

// queue an asynchronous character on RxD: start, nd data bits LSB
// first, optional parity bit, stop bits (stop = 0 makes a framing error)
static void rx_send(int ch, unsigned d, int nd, int par, int bitp,
                    int stop = 1, double stopbits = 1.0) {
    rxq[ch].push_back({0, bitp});
    for (int i = 0; i < nd; i++) rxq[ch].push_back({(int)(d >> i & 1), bitp});
    if (par >= 0) rxq[ch].push_back({par, bitp});
    rxq[ch].push_back({stop, (int)(bitp * stopbits)});
    if (!stop) rxq[ch].push_back({1, bitp});
}
static void rx_wait(int ch) { while (!rxq[ch].empty()) pclk(); }

// edges of TxD after PCLK index `from`: (pclk index, new level)
static std::vector<std::pair<uint64_t, int>> edges(int ch, uint64_t from) {
    std::vector<std::pair<uint64_t, int>> e;
    for (uint64_t i = from; i < txlog[ch].size(); i++)
        if (txlog[ch][i] != txlog[ch][i - 1]) e.push_back({i, txlog[ch][i]});
    return e;
}

// async 8 data bits, x16, 1 stop, Rx and Tx clocked by the BRG from
// PCLK with time constant tc: a bit is 16 * 2 * (tc + 2) PCLKs
static void async_setup(int ch, uint8_t wr4, int tc, uint8_t wr3 = 0xc1,
                        uint8_t wr5 = 0x68) {
    wr(ch, 4, wr4);
    wr(ch, 11, 0x50);       // Rx clock = BRG, Tx clock = BRG, TRxC input
    wr(ch, 12, tc & 0xff);
    wr(ch, 13, tc >> 8);
    wr(ch, 14, 0x03);       // BRG source PCLK, enabled
    wr(ch, 3, wr3);
    wr(ch, 5, wr5);
}

// ---------------------------------------------------------------------

static void test_reset() {
    printf("reset values ([TM] Figure 3-8)\n");
    reset();
    // RR0 = 01..x100: Tx underrun/EOM set, Tx buffer empty; CTS, SYNC,
    // DCD report the pins, which are all high (inactive) here.
    ckv("RR0 A after reset is 0x44", rd(A, 0), 0x44);
    ckv("RR0 B after reset is 0x44", rd(B, 0), 0x44);
    ckv("RR1 after reset is 0x06 (residue 011, not all sent)", rd(A, 1), 0x06);
    ckv("RR3 A after reset is 0", rd(A, 3), 0x00);
    ckv("RR10 after reset is 0", rd(A, 10), 0x00);
    // WR15 = 11111000; RR15 reads it back with D0 clear
    ckv("RR15 after reset is 0xF8", rd(B, 15), 0xf8);
    ck("TxD marking, /RTS and /DTR high after reset",
       (top->txd & 3) == 3 && (top->rts_n & 3) == 3 && (top->dtr_req_n & 3) == 3);
    ck("/INT released, IEO follows IEI", !top->int_pull && top->ieo);
    // [TM] 7.1.9: four PCLKs after a reset command; the hardware reset by
    // command gives the same values
    wr(A, 5, 0x8a); wr(A, 15, 0x00);
    hwreset();
    ckv("WR9 = 0xC0 is a hardware reset: RR15 back to 0xF8", rd(A, 15), 0xf8);
    ck("... and WR5 cleared (/RTS, /DTR high)", (top->rts_n & 2) && (top->dtr_req_n & 2));
}

static void test_pointer() {
    printf("register pointer ([TM] 3.2.4, 7.1.1)\n");
    reset();
    wr(A, 12, 0x5a);
    ckv("Point High reaches WR12; RR12 reads it", rd(A, 12), 0x5a);
    ckv("the pointer returns to 0 after the access (RR0 next)", bus(1, A, 0, 0), 0x44);
    // without Point High, pointer 4 is WR4, not WR12
    bus(0, A, 0, 0x04); bus(0, A, 0, 0x77);
    ckv("pointer 4 without Point High does not reach WR12", rd(A, 12), 0x5a);
    // one pointer for both channels: set it in A, use it in B
    bus(0, A, 0, 0x0c); bus(0, B, 0, 0x33);
    ckv("the pointer set through A selects B's WR12", rd(B, 12), 0x33);
    ckv("A's WR12 unchanged", rd(A, 12), 0x5a);
    // data accesses do not touch the pointer
    bus(0, A, 0, 0x0c);
    drd(A);
    ckv("a data read between leaves the pointer alone", bus(1, A, 0, 0), 0x5a);
    wr(A, 13, 0xc3);
    ckv("RR13 reads WR13", rd(A, 13), 0xc3);
    ckv("RR9 is an image of RR13", rd(A, 9), 0xc3);
    ckv("RR11 is an image of RR15", rd(A, 11), 0xf8);
    ckv("RR4 is an image of RR0", rd(A, 4), 0x44);
    ckv("RR5 is an image of RR1", rd(A, 5), 0x06);
    ckv("RR14 is an image of RR10", rd(A, 14), 0x00);
    wr(B, 15, 0x01);
    // ESCC manual: "write 01 to WR15, read RR15; if D0 is reset it is a Z85C30"
    ckv("RR15 D0 reads 0 after writing 1 (a Z85C30, not a Z85230)", rd(B, 15) & 1, 0);
}

static void test_vector() {
    printf("WR2/RR2 and WR9 status ([TM] 7.1.3, 7.2.3, Table 7-4)\n");
    reset();
    wr(B, 2, 0x00);
    ckv("RR2 A returns WR2 written through B", rd(A, 2), 0x00);
    wr(A, 2, 0xa5);
    ckv("RR2 A returns WR2 unmodified", rd(A, 2), 0xa5);
    // no interrupt pending: V3..V1 = 011 (status low), V6..V4 = 110
    wr(A, 2, 0x00);
    ckv("RR2 B, nothing pending, status low: V3..V1 = 011", rd(B, 2), 0x06);
    wr(A, 9, 0x10);
    ckv("RR2 B, nothing pending, status high: V6..V4 = 110", rd(B, 2), 0x60);
    wr(A, 2, 0xff); wr(A, 9, 0x00);
    ckv("RR2 B with WR2 = FF: only V3..V1 are replaced", rd(B, 2), 0xf7);
    ckv("RR3 in channel B reads 0", rd(B, 3), 0x00);
}

static void test_brg_tx() {
    printf("baud rate generator and transmitter ([TM] 6.2, 5.1.2, 7.1.5)\n");
    reset();
    const int TC = 5;
    async_setup(B, 0x44, TC);               // x16, 1 stop, no parity
    const int bit = 16 * 2 * (TC + 2);      // 224 PCLK
    pclk(50);
    uint64_t t0 = pclks;
    dwr(B, 0x55);
    pclk(12 * bit);
    auto e = edges(B, t0);
    // 0x55 LSB first after a start bit: 0 1 0 1 0 1 0 1 0, then stop 1:
    // ten edges one bit apart
    ck("0x55 gives ten edges", e.size() == 10);
    bool even = e.size() == 10;
    for (size_t i = 1; i < e.size() && i < 10; i++)
        if (e[i].first - e[i - 1].first != (uint64_t)bit) even = false;
    ck("each bit is 16 * 2 * (TC + 2) PCLKs", even);
    if (e.size() == 10) {
        ckv("the first edge is the start bit falling", e[0].second, 0);
        ckv("the last edge is the stop bit rising", e[9].second, 1);
    }
    ckv("one character reported to the host", txchars[B].size(), 1);
    if (!txchars[B].empty() && e.size() == 10) {
        ckv("host sees the byte sent", txchars[B][0].second, 0x55);
        ckv("reported when the stop bit is complete (one bit after it rises)",
            txchars[B][0].first - e[9].first, bit);
    }
    ckv("All Sent once the stop bit has left", rd(B, 1) & 1, 1);

    // time constant 0: the fastest rate, 4 PCLKs per BRG period
    wr(B, 14, 0x00); wr(B, 12, 0); wr(B, 14, 0x03);
    pclk(20);
    t0 = pclks;
    dwr(B, 0xf0);   // 0 0 0 0 1 1 1 1: one falling edge, one rising
    pclk(800);
    e = edges(B, t0);
    ck("TC 0: start + four 0 bits low, then high", e.size() == 2 &&
       e[1].first - e[0].first == 5 * 16 * 4);

    // clock modes: x1, x32, x64 with TC 0
    const int fac[3] = {1, 32, 64};
    const uint8_t mode[3] = {0x04, 0x84, 0xc4};
    for (int m = 0; m < 3; m++) {
        wr(B, 4, mode[m]);
        pclk(10);
        t0 = pclks;
        dwr(B, 0xfe);   // start 0, D0 0, then ones: low for two bits
        pclk(12 * fac[m] * 4 + 50);
        e = edges(B, t0);
        char w[96];
        snprintf(w, sizeof w, "clock mode x%d: start + D0 low for 2 * %d * 4 PCLKs",
                 fac[m], fac[m]);
        ck(w, e.size() == 2 && e[1].first - e[0].first == (uint64_t)(2 * fac[m] * 4));
    }

    // BRG source: WR14 D1 = 0 counts RTxC; slow RTxC to every 2 PCLKs
    wr(B, 4, 0x44);
    wr(B, 14, 0x00); wr(B, 14, 0x01);
    rtxc_div = 2;
    pclk(20);
    t0 = pclks;
    dwr(B, 0xfe);
    pclk(800);
    e = edges(B, t0);
    ck("BRG from RTxC at half the PCLK rate: bits twice as long",
       e.size() == 2 && e[1].first - e[0].first == 2 * 16 * 4 * 2);
    // Tx clock straight from RTxC (WR11 D4..D3 = 00), x16
    wr(B, 11, 0x40);   // Rx BRG, Tx RTxC
    rtxc_div = 1;
    pclk(20);
    t0 = pclks;
    dwr(B, 0xfe);
    pclk(200);
    e = edges(B, t0);
    ck("Tx clock = RTxC, x16: a bit is 16 RTxC cycles",
       e.size() == 2 && e[1].first - e[0].first == 2 * 16);
    // Tx clock from the TRxC pin: nothing happens with no edges there
    wr(B, 11, 0x4c);   // Tx clock = TRxC (D2 asks for an output: overruled)
    pclk(4);
    t0 = pclks;
    dwr(B, 0x00);
    pclk(200);
    ck("Tx clock = TRxC with TRxC idle: nothing is sent", edges(B, t0).empty());
    ck("... TRxC is an input when it is a clock source", !(top->trxc_oe & 1));
    for (int i = 0; i < 16 * 12; i++) {   // 16 TRxC cycles per bit
        ext_trxc[B] = 1; pclk(2); ext_trxc[B] = 0; pclk(2);
    }
    e = edges(B, t0);
    ck("... and each TRxC rising edge is a clock: 9 bits low = 9 * 16 * 4 PCLKs",
       e.size() == 2 && e[1].first - e[0].first == 9 * 16 * 4);
    // TRxC as an output carrying the BRG (WR11 D2 = 1, D1..D0 = 10)
    wr(B, 11, 0x56);
    pclk(4);
    {
        int changes = 0, prev = top->trxc_out & 1;
        for (int i = 0; i < 40; i++) {
            pclk();
            if ((top->trxc_out & 1) != prev) { changes++; prev = top->trxc_out & 1; }
        }
        ck("TRxC output = BRG output: toggles every TC + 2 = 2 PCLKs",
           (top->trxc_oe & 1) && changes == 20);
    }
    // enabling the generator: output set high and the counter loaded,
    // then the enable takes two counts to reach the counter ([TM] 6.2,
    // 7.1.15), then TC counts to zero and the output toggles
    wr(B, 14, 0x02); wr(B, 12, 3);
    bus(0, B, 0, 0x0e);
    uint64_t tw = pclks;
    bus(0, B, 0, 0x03);
    pclk(30);
    {
        uint64_t f1 = 0, f2 = 0;
        for (uint64_t i = tw + 1; i < trxlog[B].size(); i++)
            if (trxlog[B][i] != trxlog[B][i - 1]) { if (!f1) f1 = i; else if (!f2) f2 = i; }
        ckv("BRG enable: output high at once", trxlog[B][tw], 1);
        // the PCLK of the write itself is the first of the 2 + TC + 1
        ckv("first toggle on the 2 + TC + 1th PCLK of the enable", f1 - tw, 2 + 3 + 1 - 1);
        ckv("then every TC + 2", f2 - f1, 3 + 2);
    }
}

static void test_tx_format() {
    printf("transmit format: stop bits, parity, five or less ([TM] 5.1.2, Table 7-3)\n");
    reset();
    const int bit = 64;    // x16, TC 0
    for (int s = 1; s <= 3; s++) {
        uint8_t w4 = 0x40 | (s << 2);
        async_setup(B, w4, 0);
        pclk(10);
        uint64_t t0 = pclks;
        dwr(B, 0x00);
        pclk(8);        // the first moves to the shift register...
        dwr(B, 0x00);   // ...and the second waits in the buffer
        pclk(30 * bit);
        auto e = edges(B, t0);
        // char: start + 8 zeros = 9 low bits, then stop high, then the next start
        const int stop16[4] = {0, 16, 24, 32};
        char w[96];
        snprintf(w, sizeof w, "WR4 stop field %d: stop lasts %d clock events", s, stop16[s]);
        ck(w, e.size() >= 3 && e[1].first - e[0].first == 9 * bit &&
           e[2].first - e[1].first == (uint64_t)(stop16[s] * 4));
    }
    // 7 bits with parity: 0x41 has two ones; even parity sends 0, odd 1
    for (int even = 0; even < 2; even++) {
        reset();
        async_setup(B, 0x45 | (even << 1), 0, 0xc1, 0x28);   // Tx 7 bits
        pclk(10);
        uint64_t t0 = pclks;
        dwr(B, 0x41);
        pclk(12 * bit);
        // sample at the middle of each cell after the falling start edge
        auto e = edges(B, t0);
        unsigned v = 0;
        if (!e.empty())
            for (int i = 0; i < 10; i++)
                v |= txlog[B][e[0].first + bit / 2 + i * bit] << i;
        // start 0, 1000001 LSB first, parity, stop 1
        unsigned want = 0 | 0x41 << 1 | (even ? 0 : 1) << 8 | 1 << 9;
        ckv(even ? "7E1 0x41: parity bit 0" : "7O1 0x41: parity bit 1", v, want);
    }
    // five or less: 0xF0 sends one data bit, a 0 (Table 7-3: D7..D4 = 1111)
    reset();
    async_setup(B, 0x44, 0, 0xc1, 0x08);    // WR5 D6..D5 = 00
    pclk(10);
    uint64_t t0 = pclks;
    dwr(B, 0xf0);
    pclk(10 * bit);
    auto e = edges(B, t0);
    ck("five or less, 0xF0: start + one 0 bit, two cells low",
       e.size() == 2 && e[1].first - e[0].first == 2 * bit);
    t0 = pclks;
    dwr(B, 0x1f);   // D7 = 0: five bits 11111
    pclk(10 * bit);
    e = edges(B, t0);
    ck("five or less, 0x1F: start bit only low", e.size() == 2 &&
       e[1].first - e[0].first == (uint64_t)bit);
    ckv("host is given the five bits sent", txchars[B].back().second, 0x1f);
    t0 = pclks;
    dwr(B, 0xe1);   // 1110 0001: two bits, D1 D0 = 0 1
    pclk(10 * bit);
    e = edges(B, t0);
    // start 0, D0 1, D1 0, stop 1: four edges
    ck("five or less, 0xE1: two data bits 1 then 0", e.size() == 4 &&
       e[1].first - e[0].first == (uint64_t)bit && e[2].first - e[1].first == (uint64_t)bit);
    // break: WR5 D4 holds TxD low
    wr(B, 5, 0x18);
    pclk(3);
    ck("Send Break holds TxD low", !(top->txd & 1));
    wr(B, 5, 0x08);
    pclk(3);
    ck("... and releasing it returns TxD to marking", top->txd & 1);
    // transmitter disabled: data waits in the buffer
    wr(B, 5, 0x60);
    t0 = pclks;
    dwr(B, 0x00);
    pclk(10 * bit);
    ck("Tx disabled: nothing is sent", edges(B, t0).empty());
    ckv("... and the buffer stays full (RR0 D2 = 0)", rd(B, 0) & 4, 0);
    wr(B, 5, 0x68);
    pclk(12 * bit);
    ck("enabling it sends the waiting character", edges(B, t0).size() == 2);
}

static void test_rx() {
    printf("receiver ([TM] 5.1.1, 2.2.2, 7.2.2)\n");
    reset();
    const int bit = 64;
    async_setup(A, 0x44, 0);               // x16 8N1, Rx enabled
    wr(A, 15, 0x00);   // no ext/status latches: RR0 shows the break live
    pclk(10);
    rx_send(A, 0xa5, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("a character sets Rx Character Available", rd(A, 0) & 1, 1);
    ckv("RR1 shows no errors (residue 011)", rd(A, 1) & 0xfe, 0x06);
    ckv("RR8 is the character", drd(A), 0xa5);
    ckv("reading it empties the FIFO", rd(A, 0) & 1, 0);
    // RR8 through the pointer works the same way
    rx_send(A, 0x3c, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("RR8 through the pointer", rd(A, 8), 0x3c);
    ckv("... and that pops it", rd(A, 0) & 1, 0);

    // 5 bits: unused bits read 1
    wr(A, 3, 0x01);
    rx_send(A, 0x15, 5, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("5-bit character: unused bits are ones", drd(A), 0xf5);
    // 7 bits even parity: the parity bit is part of the data
    wr(A, 4, 0x47); wr(A, 3, 0x41);
    rx_send(A, 0x41, 7, 0, bit);
    rx_send(A, 0x43, 7, 1, bit);
    rx_wait(A); pclk(bit);
    ckv("7E1 0x41: parity bit 0 in D7", drd(A), 0x41);
    ckv("7E1 0x43: parity bit 1 in D7", drd(A), 0xc3);
    ckv("no parity error", rd(A, 1) & 0x10, 0);
    // a parity error is latched until Error Reset
    rx_send(A, 0x41, 7, 1, bit);
    rx_send(A, 0x41, 7, 0, bit);
    rx_wait(A); pclk(bit);
    ckv("wrong parity sets RR1 D4", rd(A, 1) & 0x10, 0x10);
    drd(A);
    ckv("parity error stays latched on the next good character", rd(A, 1) & 0x10, 0x10);
    drd(A);
    cmd(A, 0x30);
    ckv("Error Reset clears it", rd(A, 1) & 0x10, 0);
    // odd parity check
    wr(A, 4, 0x45);
    rx_send(A, 0x41, 7, 1, bit);
    rx_wait(A); pclk(bit);
    ckv("7O1 with the right parity: no error", rd(A, 1) & 0x10, 0);
    drd(A);

    // framing error: not latched, only for its own character
    wr(A, 4, 0x44); wr(A, 3, 0xc1);
    rx_send(A, 0x81, 8, -1, bit, 0);
    rx_send(A, 0x18, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("missing stop bit: framing error in RR1 D6", rd(A, 1) & 0x40, 0x40);
    ckv("... with the character", drd(A), 0x81);
    ckv("the next character has no framing error", rd(A, 1) & 0x40, 0);
    ckv("... and was received", drd(A), 0x18);

    // a low pulse shorter than half a bit is not a start bit
    rxq[A].push_back({0, 3 * 4});   // 3 clock events of 16
    rxq[A].push_back({1, 20 * bit});
    rx_wait(A);
    ckv("a glitch under half a bit is ignored", rd(A, 0) & 1, 0);

    // receiver disabled: nothing arrives
    wr(A, 3, 0xc0);
    rx_send(A, 0x55, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("Rx disabled: no character", rd(A, 0) & 1, 0);
    wr(A, 3, 0xc1);

    // FIFO: three deep, the fourth overwrites the third, flagged overrun
    for (int i = 0; i < 4; i++) rx_send(A, 0x10 + i, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("FIFO: first character", drd(A), 0x10);
    ckv("no overrun on the second", rd(A, 1) & 0x20, 0);
    ckv("FIFO: second character", drd(A), 0x11);
    ckv("the overwritten entry is flagged overrun", rd(A, 1) & 0x20, 0x20);
    ckv("... and holds the fourth character", drd(A), 0x13);
    ckv("FIFO now empty", rd(A, 0) & 1, 0);
    ckv("overrun stays latched after the read", rd(A, 1) & 0x20, 0x20);
    cmd(A, 0x30);
    ckv("Error Reset clears it", rd(A, 1) & 0x20, 0);

    // break: null character plus framing error, then held low
    rxq[A].push_back({0, 40 * bit});
    rxq[A].push_back({1, 2 * bit});
    for (int i = 0; i < 25 * bit; i++) pclk();
    ckv("a break sets RR0 D7", rd(A, 0) & 0x80, 0x80);
    rx_wait(A); pclk(bit);
    ckv("the break ends when a 1 is received", rd(A, 0) & 0x80, 0);
    ckv("one character is left in the FIFO", rd(A, 0) & 1, 1);
    ckv("without a framing error", rd(A, 1) & 0x40, 0);
    ckv("and it is a null", drd(A), 0x00);
    ckv("only one", rd(A, 0) & 1, 0);
}

static void test_loop() {
    printf("local loopback, auto echo, auto enables ([TM] 7.1.15, 7.1.4)\n");
    reset();
    const int bit = 64;
    async_setup(A, 0x44, 0);
    wr(A, 14, 0x13);                       // local loopback + BRG
    ext_rxd[A] = 0;                        // RxD pin held low: ignored
    pclk(10);
    uint64_t t0 = pclks;
    dwr(A, 0x96);
    pclk(12 * bit);
    ckv("loopback: the receiver gets the transmitted byte", drd(A), 0x96);
    ck("... and TxD carries it too", edges(A, t0).size() >= 2);
    ext_rxd[A] = 1;
    wr(A, 14, 0x03);

    // auto echo: TxD follows RxD, the transmitter is not seen
    wr(A, 14, 0x0b);
    ext_rxd[A] = 0; pclk(3);
    ck("auto echo: TxD follows RxD (low)", !(top->txd & 2));
    ext_rxd[A] = 1; pclk(3);
    ck("auto echo: TxD follows RxD (high)", top->txd & 2);
    size_t n = txchars[A].size();
    t0 = pclks;
    dwr(A, 0x00);
    pclk(12 * bit);
    ck("auto echo: the transmitted character never reaches TxD", edges(A, t0).empty() &&
       txchars[A].size() == n);
    wr(A, 14, 0x03);

    // auto enables: /CTS enables the transmitter, /DCD the receiver
    reset();
    async_setup(A, 0x44, 0, 0xe1);         // WR3 D5 auto enables
    pclk(10);
    t0 = pclks;
    dwr(A, 0x00);
    pclk(12 * bit);
    ck("auto enables, /CTS high: nothing sent", edges(A, t0).empty());
    ext_cts[A] = 0;
    pclk(12 * bit);
    ck("/CTS low: the character goes", edges(A, t0).size() == 2);
    rx_send(A, 0x42, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("auto enables, /DCD high: receiver disabled", rd(A, 0) & 1, 0);
    ext_dcd[A] = 0;
    pclk(4);
    rx_send(A, 0x42, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("/DCD low: received", drd(A), 0x42);
    // /RTS with auto enables stays low until the transmitter is empty
    wr(A, 5, 0x6a);
    pclk(2);
    ck("/RTS low when WR5 D1 is set", !(top->rts_n & 2));
    dwr(A, 0x00);
    pclk(3 * bit);
    wr(A, 5, 0x68);
    pclk(2);
    ck("auto enables: /RTS stays low while the character is sent", !(top->rts_n & 2));
    pclk(10 * bit);
    ck("... and goes high once All Sent", (top->rts_n & 2) && (rd(A, 1) & 1));
    // without auto enables /RTS follows the bit at once
    wr(A, 3, 0xc1); wr(A, 5, 0x6a); dwr(A, 0x00); pclk(3 * bit);
    wr(A, 5, 0x68); pclk(2);
    ck("no auto enables: /RTS follows WR5 D1 at once", top->rts_n & 2);
    // DTR and the request function
    wr(A, 5, 0xe8);
    pclk(2);
    ck("WR5 D7 drives /DTR low", !(top->dtr_req_n & 2));
    pclk(12 * bit);
    wr(A, 5, 0x68); wr(A, 14, 0x07);       // /DTR//REQ = request
    pclk(2);
    ck("request function: /REQ low while the Tx buffer is empty", !(top->dtr_req_n & 2));
}

static void test_int() {
    printf("interrupts ([TM] 4.2, 7.1.2, 7.1.10, 7.2.4)\n");
    reset();
    const int bit = 64;
    async_setup(A, 0x44, 0);
    async_setup(B, 0x44, 0);
    pclk(10);

    // transmit: IP only after the buffer goes full -> empty
    wr(A, 1, 0x02);
    pclk(bit);
    ckv("Tx IE alone sets no IP before a character is written", rd(A, 3), 0x00);
    dwr(A, 0x11);
    pclk(2 * bit);
    ckv("Tx buffer full -> empty sets A Tx IP (RR3 D4)", rd(A, 3), 0x10);
    ck("no /INT without MIE", !top->int_pull);
    wr(A, 9, 0x08);
    ck("MIE: /INT", top->int_pull);
    iei = 0; pclk();
    ck("IEI low holds /INT off", !top->int_pull);
    iei = 1; pclk();
    wr(A, 2, 0x00);
    ckv("RR2 B: A Tx buffer empty is 100", rd(B, 2), 0x08);
    cmd(A, 0x28);
    ckv("Reset TxINT Pending clears it", rd(A, 3), 0x00);
    ck("/INT released", !top->int_pull);
    dwr(A, 0x22);
    pclk(12 * bit);     // 0x11 is still being sent before 0x22 moves
    ckv("set again by the next character", rd(A, 3), 0x10);
    dwr(A, 0x33);
    ckv("writing the buffer clears it", rd(A, 3), 0x00);
    pclk(12 * bit);
    wr(A, 1, 0x00);
    cmd(A, 0x28);

    // receive, interrupt on all characters
    wr(A, 1, 0x10);
    rx_send(A, 0x61, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("Rx all: A Rx IP (RR3 D5)", rd(A, 3), 0x20);
    ckv("RR2 B: A Rx character available is 110", rd(B, 2), 0x0c);
    wr(A, 9, 0x18);
    ckv("RR2 B status high: V6..V4 = 011", rd(B, 2), 0x30);
    wr(A, 9, 0x08);
    drd(A);
    ckv("reading the character clears it", rd(A, 3), 0x00);
    // special condition: framing error makes the status 111
    rx_send(A, 0x61, 8, -1, bit, 0);
    rx_wait(A); pclk(bit);
    ckv("RR2 B: A special receive condition is 111", rd(B, 2), 0x0e);
    drd(A);
    ckv("Rx all: the special character does not lock the FIFO", rd(A, 0) & 1, 0);

    // interrupt on first character
    wr(A, 1, 0x08);
    rx_send(A, 0x01, 8, -1, bit);
    rx_send(A, 0x02, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("Rx first: IP for the first character", rd(A, 3), 0x20);
    drd(A);
    ckv("Rx first: not for the second", rd(A, 3), 0x00);
    drd(A);
    rx_send(A, 0x03, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("... nor a third", rd(A, 3), 0x00);
    cmd(A, 0x20);
    ckv("Enable Int on Next Rx Character: the waiting one interrupts", rd(A, 3), 0x20);
    drd(A);

    // special condition only: a normal character is silent, an error
    // locks the FIFO until Error Reset
    wr(A, 1, 0x18);
    rx_send(A, 0x04, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("Rx special only: a good character sets no IP", rd(A, 3), 0x00);
    drd(A);
    rx_send(A, 0x05, 8, -1, bit, 0);
    rx_send(A, 0x06, 8, -1, bit);
    rx_wait(A); pclk(bit);
    ckv("Rx special only: framing error sets the IP", rd(A, 3), 0x20);
    ckv("read the character with the error", drd(A), 0x05);
    ckv("the FIFO is locked: the same character again", drd(A), 0x05);
    ckv("... and its status is still there", rd(A, 1) & 0x40, 0x40);
    cmd(A, 0x30);
    ckv("Error Reset unlocks it: the next character", drd(A), 0x06);
    ckv("IP gone", rd(A, 3), 0x00);
    wr(A, 1, 0x00);

    // channel B sources and the priority between channels
    wr(B, 1, 0x12);
    dwr(B, 0x44);
    pclk(2 * bit);
    ckv("B Tx IP is RR3 D1", rd(A, 3), 0x02);
    ckv("RR2 B: B Tx buffer empty is 000", rd(B, 2), 0x00);
    rx_send(B, 0x45, 8, -1, bit);
    rx_wait(B); pclk(bit);
    ckv("B Rx and Tx IP", rd(A, 3), 0x06);
    ckv("RR2 B: B Rx (higher than B Tx) is 010", rd(B, 2), 0x04);
    ckv("RR3 read through channel B is 0 with IPs pending", rd(B, 3), 0x00);
    wr(A, 1, 0x02);
    dwr(A, 0x46);
    pclk(2 * bit);
    ckv("RR2 B: A Tx outranks every B source", rd(B, 2), 0x08);

    // hardware interrupt acknowledge: IUS and the daisy chain
    wr(A, 9, 0x09);            // MIE, VIS, status low
    wr(A, 2, 0x40);
    ck("/INT before the acknowledge", top->int_pull);
    uint8_t v = bus(1, 0, 0, 0, 0);
    ckv("INTACK with VIS returns WR2 with A Tx status", v, 0x48);
    ck("... driven on the bus", last_oe);
    ck("IUS for A Tx masks it and every lower source: /INT off", !top->int_pull);
    ck("IEO low while an IUS is set", !top->ieo);
    dwr(A, 0x47);              // clears A Tx IP; B's still pending
    pclk();
    ck("lower sources stay masked while IUS is set", !top->int_pull);
    cmd(A, 0x38);              // reset highest IUS
    ck("Reset Highest IUS releases them: /INT from B", top->int_pull);
    ck("IEO follows IEI again", top->ieo);
    v = bus(1, 0, 0, 0, 0);
    ckv("the next acknowledge is B Rx (010)", v, 0x44);
    cmd(B, 0x38);
    wr(A, 9, 0x0a);            // NV
    bus(1, 0, 0, 0, 0);
    ck("NV: the acknowledge drives no vector", !last_oe);
    cmd(A, 0x38);
    // without INTACK (a Macintosh): no IUS, /INT is the OR of IPs
    wr(A, 9, 0x08);
    ck("no acknowledge: /INT follows the IPs", top->int_pull);
    cmd(A, 0x38);
    ck("Reset Highest IUS with nothing under service changes nothing", top->int_pull);
    // software acknowledge (Z85C30 only, WR9 D5): reading RR2 sets IUS
    wr(A, 9, 0x28);
    rd(B, 2);
    ck("soft INTACK by reading RR2: IUS set, /INT off", !top->int_pull && !top->ieo);
    cmd(A, 0x38);
    ck("Reset Highest IUS: /INT back", top->int_pull);
    // DLC
    wr(A, 9, 0x0c);
    ck("DLC forces IEO low", !top->ieo);
    wr(A, 9, 0x08);
    ck("IEO with MIE, no IUS, no INTACK: follows IEI", top->ieo);
    // channel reset B clears B's IPs only
    pclk(30 * bit);
    dwr(A, 0x48);
    pclk(12 * bit);
    ck("A Tx and a B source pending", (rd(A, 3) & 0x10) && (rd(A, 3) & 0x07));
    wr(A, 9, 0x48);
    ckv("channel reset B: B's IP bits cleared", rd(A, 3) & 0x07, 0);
    ck("A's kept", rd(A, 3) & 0x10);
}

static void test_ext() {
    printf("external/status interrupts ([TM] 4.2.3, 7.2.1)\n");
    reset();
    wr(A, 15, 0x08);           // DCD IE only
    cmd(A, 0x10);
    wr(A, 1, 0x01);
    wr(A, 9, 0x08);
    ext_dcd[A] = 0; pclk(3);
    ckv("a /DCD change closes the latches: A Ext IP (RR3 D3)", rd(A, 3), 0x08);
    ck("/INT", top->int_pull);
    ckv("RR0 D3 reports DCD active (pin low)", rd(A, 0) & 0x08, 0x08);
    ckv("RR2 B: A Ext/Status is 101", rd(B, 2), 0x0a);
    ext_dcd[A] = 1; pclk(3);
    ckv("while closed RR0 keeps the latched DCD", rd(A, 0) & 0x08, 0x08);
    // one transition since the latch closed: an odd number, so the reset
    // closes it again on the current state (another interrupt)
    cmd(A, 0x10);
    ckv("one change since, Reset Ext/Status: IP again", rd(A, 3), 0x08);
    ckv("... RR0 now shows the pin", rd(A, 0) & 0x08, 0);
    cmd(A, 0x10);
    ckv("no change since: the reset opens the latches", rd(A, 3), 0x00);
    // close on a change, then two more: even, so the reset opens them
    ext_dcd[A] = 0; pclk(3); ext_dcd[A] = 1; pclk(3); ext_dcd[A] = 0; pclk(3);
    ckv("three changes: the latch holds the first", rd(A, 0) & 0x08, 0x08);
    ckv("... IP", rd(A, 3), 0x08);
    ext_dcd[A] = 1; pclk(3); ext_dcd[A] = 0; pclk(3);
    cmd(A, 0x10);
    ckv("four changes since the first: even, the reset opens them", rd(A, 3), 0x00);
    ext_dcd[A] = 1; pclk(3); ext_dcd[A] = 0; pclk(3); ext_dcd[A] = 1; pclk(3);
    cmd(A, 0x10);
    ckv("a closing change and two more: even, the reset opens them", rd(A, 3), 0x00);
    // CTS with its IE clear: unlatched, no interrupt
    ext_cts[A] = 0; pclk(3);
    ckv("CTS IE clear: RR0 D5 follows the pin", rd(A, 0) & 0x20, 0x20);
    ckv("... and no interrupt", rd(A, 3), 0x00);
    ext_cts[A] = 1; pclk(3);
    ckv("... back", rd(A, 0) & 0x20, 0);
    wr(A, 15, 0x20);
    ext_cts[A] = 0; pclk(3);
    ckv("CTS IE set: interrupt", rd(A, 3), 0x08);
    cmd(A, 0x10);
    ext_cts[A] = 1; pclk(3);
    cmd(A, 0x10);
    // SYNC pin in async mode; forced 0 with the crystal (WR11 D7)
    wr(A, 15, 0x10);
    ext_sync[A] = 0; pclk(3);
    ckv("/SYNC low: Sync/Hunt bit set and an interrupt", rd(A, 0) & 0x10, 0x10);
    ckv("... IP", rd(A, 3), 0x08);
    cmd(A, 0x10);
    wr(A, 11, 0x88);
    pclk(2);
    ckv("crystal selected: Sync/Hunt forced 0", rd(A, 0) & 0x10, 0);
    cmd(A, 0x10); pclk(2); cmd(A, 0x10);
    wr(A, 11, 0x08);
    ext_sync[A] = 1; pclk(3); cmd(A, 0x10); pclk(2); cmd(A, 0x10);
    // master enable WR1 D0 off: latches work, no IP
    wr(A, 1, 0x00);
    wr(A, 15, 0x08);
    ext_dcd[A] = 1; pclk(3); cmd(A, 0x10);
    ext_dcd[A] = 0; pclk(3);
    ckv("WR1 D0 clear: no Ext IP", rd(A, 3), 0x00);
    ext_dcd[A] = 1; pclk(3);
    ckv("... though the latch is closed", rd(A, 0) & 0x08, 0x08);
    cmd(A, 0x10);
    wr(A, 1, 0x01);

    // Tx underrun/EOM: always 1 in async; reset only with Tx enabled
    async_setup(A, 0x44, 0);
    wr(A, 15, 0x00);
    cmd(A, 0xc0);
    ckv("Reset Tx Underrun/EOM with Tx enabled clears RR0 D6", rd(A, 0) & 0x40, 0);
    wr(A, 15, 0x40); cmd(A, 0x10);
    wr(A, 5, 0x60);
    pclk(2);
    ckv("disabling the transmitter sets it again", rd(A, 0) & 0x40, 0x40);
    ckv("the 0 -> 1 transition interrupts", rd(A, 3), 0x08);
    cmd(A, 0x10);
    cmd(A, 0xc0);
    ckv("the reset command does nothing while Tx is disabled", rd(A, 0) & 0x40, 0x40);
    wr(A, 5, 0x68);
    cmd(A, 0xc0);
    pclk(2);
    ckv("the 1 -> 0 transition does not interrupt", rd(A, 3), 0x00);

    // zero count: forced 0 unless its IE is set; interrupts on reaching 0
    wr(A, 15, 0x00);
    wr(A, 12, 200);            // a long period, so it is caught away from 0
    wr(A, 14, 0x00); wr(A, 14, 0x03);
    pclk(20);
    ckv("ZC IE clear: RR0 D1 is 0", rd(A, 0) & 0x02, 0);
    cmd(A, 0x10);
    wr(A, 15, 0x02);
    pclk(500);
    ckv("ZC IE set: the zero count interrupts", rd(A, 3), 0x08);

    // break: both transitions interrupt, even while closed
    reset();
    async_setup(A, 0x44, 0);
    wr(A, 15, 0x80);
    cmd(A, 0x10);
    wr(A, 1, 0x01);
    rxq[A].push_back({0, 40 * 64});
    rxq[A].push_back({1, 64});
    pclk(25 * 64);
    ckv("break start: Break/Abort interrupt", rd(A, 3), 0x08);
    ckv("RR0 D7 set", rd(A, 0) & 0x80, 0x80);
    rx_wait(A); pclk(64);
    ckv("break ended while closed: RR0 still shows the latched 1", rd(A, 0) & 0x80, 0x80);
    cmd(A, 0x10);
    ckv("the end of the break still interrupts after the reset", rd(A, 3), 0x08);
    ckv("... with the current value", rd(A, 0) & 0x80, 0);
    cmd(A, 0x10);
    ckv("then it opens", rd(A, 3), 0x00);
}

static void test_resets() {
    printf("channel and hardware resets by command ([TM] 7.1.10)\n");
    reset();
    wr(A, 5, 0x8a); wr(B, 5, 0x8a);
    wr(A, 15, 0x00); wr(B, 15, 0x00);
    wr(A, 9, 0x80);
    ck("channel reset A: A's /RTS and /DTR high", (top->rts_n & 2) && (top->dtr_req_n & 2));
    ck("... B's untouched", !(top->rts_n & 1) && !(top->dtr_req_n & 1));
    ckv("... A's WR15 back to F8", rd(A, 15), 0xf8);
    ckv("... B's WR15 kept", rd(B, 15), 0x00);
    wr(B, 12, 0x12);
    wr(A, 9, 0x40);
    ckv("channel reset B keeps WR12", rd(B, 12), 0x12);
    ck("channel reset B: B's /RTS high", top->rts_n & 1);
    // a hardware reset by command takes MIE etc. from the command
    wr(A, 1, 0x02);
    wr(A, 9, 0xc8);
    async_setup(A, 0x44, 0);
    wr(A, 1, 0x02);
    dwr(A, 0x00);
    pclk(200);
    ck("WR9 = C8: reset, and MIE as written (an IP interrupts at once)", top->int_pull);
}

static void test_host() {
    printf("byte-level host side\n");
    reset();
    const int bit = 64;
    async_setup(A, 0x44, 0);
    pclk(20 * bit);
    ck("receiver idle long enough: rx_char_ready", top->rx_char_ready & 2);
    // offer three characters as fast as possible
    std::vector<uint64_t> took;
    uint8_t vals[3] = {0x31, 0x32, 0x33};
    int k = 0;
    while (k < 3 && pclks < 100000) {
        top->rx_char = vals[k] << 8;
        bool ready = top->rx_char_ready & 2;
        top->rx_char_valid = 2;
        pclk();
        if (ready) { took.push_back(pclks); k++; }
    }
    // a character is start + 8 + stop = 10 bits of 16 clock events of
    // 4 PCLKs: the host cannot get one in faster than that
    ck("three characters taken", took.size() == 3);
    if (took.size() == 3)
        ck("one per character time (10 bits of 64 PCLKs)",
           took[1] - took[0] == 10 * 64 && took[2] - took[1] == 10 * 64);
    ckv("taken in order", drd(A), 0x31);
    ckv("second", drd(A), 0x32);
    ckv("third", drd(A), 0x33);
    ckv("no errors", rd(A, 1) & 0x70, 0);
    // 7 bits even parity: the character arrives with its parity in D7
    wr(A, 4, 0x47); wr(A, 3, 0x41);
    pclk(20 * bit);
    top->rx_char = 0x43 << 8; top->rx_char_valid = 2;
    pclk();
    ckv("7E1 host character 0x43: parity bit 1 in D7, no error", drd(A), 0xc3);
    ckv("... no parity error", rd(A, 1) & 0x10, 0);
    // a whole character from the host takes the same time on a slower line
    wr(A, 3, 0x00);
    pclk(2);
    ck("receiver disabled: not ready", !(top->rx_char_ready & 2));
    // tx side: one pulse per character, in loopback too
    wr(A, 4, 0x44); wr(A, 3, 0xc1); wr(A, 14, 0x13);
    size_t n0 = txchars[A].size();
    dwr(A, 0x7e);
    pclk(12 * bit);
    ckv("tx_char_valid once per character", txchars[A].size() - n0, 1);
    if (txchars[A].size() > n0) ckv("... with the byte", txchars[A].back().second, 0x7e);
    ckv("and in loopback the receiver got it", drd(A), 0x7e);
}

// The ROM's start-up test of the SCC (QEMU trace init.txt, `escc_*`):
// hardware reset, async x16 2 stop bits, TC 0, BRG from RTxC, local
// loopback, then each of 80 40 20 10 08 04 02 01 sent and read back,
// polling RR0 and RR1. Values are checked against the bit definitions.
static void test_rom() {
    printf("ROM SCC start-up sequence\n");
    reset();
    hwreset();                                 // WR9 = C0
    wr(A, 4, 0x4c);                            // x16, 2 stop bits
    wr(A, 11, 0x50);                           // Rx, Tx clocks = BRG
    wr(A, 15, 0x00);
    wr(A, 12, 0x00); wr(A, 13, 0x00);
    wr(A, 14, 0x01);                           // BRG on, source RTxC
    wr(A, 3, 0xc1);                            // Rx 8 bits, enabled
    wr(A, 5, 0x6a);                            // Tx 8 bits, enabled, RTS
    // D6 Tx underrun/EOM (always 1 in async), D2 Tx buffer empty; CTS,
    // SYNC, DCD 0 with their pins high
    ckv("ROM reads RR0 = 0x44 after programming", rd(A, 0), 0x44);
    wr(A, 14, 0x11);                           // local loopback, BRG on
    wr(A, 5, 0x68);
    drd(A);                                    // flush
    cmd(A, 0x30);                              // error reset
    bool all = true;
    for (int b = 0x80; b; b >>= 1) {
        uint8_t r0 = rd(A, 0);
        if (r0 != 0x44) { printf("    RR0 before %02x: %02x\n", b, r0); all = false; }
        dwr(A, b);
        uint8_t r1 = 0;
        int polls = 0;
        do {
            r1 = rd(A, 1);
            r0 = rd(A, 0);
            polls++;
        } while (!(r0 & 1) && polls < 2000);
        // RR0 = 45: character available as well; RR1: no error, residue 011
        if (r0 != 0x45 || (r1 & 0x7e) != 0x06) {
            printf("    %02x: RR0 %02x RR1 %02x\n", b, r0, r1); all = false;
        }
        uint8_t d = drd(A);
        if (d != b) { printf("    sent %02x read %02x\n", b, d); all = false; }
        r1 = rd(A, 1);
        if ((r1 & 0x7e) != 0x06) { printf("    RR1 after %02x: %02x\n", b, r1); all = false; }
        // the second stop bit is still on the line when the character
        // arrives; once it has gone, All Sent: RR1 = 07
        pclk(2 * 64);
        r1 = rd(A, 1);
        if (r1 != 0x07) { printf("    RR1 later %02x\n", r1); all = false; }
        cmd(A, 0x30);
    }
    ck("each of 80..01 comes back through the loopback, RR0 45, RR1 07", all);
}


// Synchronous modes, the minimum (doc/z85c30.md): LocalTalk's driver
// sends SDLC frames on channel B and waits for each to finish. Nothing
// is put on the wire that anything decodes, but the transmitter has to
// run, run dry and say so, and the receiver has to report a quiet line.
static void test_sync_min() {
    printf("synchronous modes, the minimum (LocalTalk)\n");
    reset();
    wr(B, 4, 0x20);            // x1, SDLC (D5..D4 = 10, D3..D2 = 00)
    wr(B, 11, 0x78);           // Rx and Tx clocks from the DPLL: not modelled
    wr(B, 3, 0xd8);            // 8 bits, Enter Hunt, Rx CRC, address search
    ckv("SDLC: RR0 D4 is Sync/Hunt, 1 while hunting, /SYNC pin high", rd(B, 0) & 0x10, 0x10);
    ext_sync[B] = 0; pclk(3);
    ckv("... and not the /SYNC pin", rd(B, 0) & 0x10, 0x10);
    ext_sync[B] = 1; pclk(3);
    wr(B, 3, 0xc9);            // Rx enabled, not hunting
    ckv("still hunting: nothing is ever received", rd(B, 0) & 0x10, 0x10);
    wr(B, 15, 0x40);           // Tx underrun/EOM IE
    wr(B, 1, 0x03);            // Ext and Tx interrupts
    wr(A, 9, 0x08);            // MIE
    wr(B, 5, 0x68);            // Tx 8 bits, Tx enabled
    cmd(B, 0x10); cmd(B, 0x10);
    cmd(B, 0xc0);              // Reset Tx Underrun/EOM: a frame starts
    ckv("Reset Tx Underrun/EOM clears RR0 D6", rd(B, 0) & 0x40, 0x00);
    size_t before = txchars[B].size();
    // a character is ten bit cells (start, eight bits, stop) of CELL RTxC
    // cycles each (RTxC is PCLK here). The first moves into the shifter on
    // the next cell boundary; the second, written then as a driver writes
    // it (on Tx buffer empty), moves in ten cells later, and the frame
    // runs dry ten after that. Every access is one PCLK, so each time is
    // good to two.
    auto poll = [](unsigned bit) -> uint64_t {
        uint64_t t = pclks;
        for (int i = 0; i < 40 * CELL; i++)
            if (rd(B, 0) & bit) return pclks - t;
        return ~0ull >> 1;
    };
    dwr(B, 0x7e);
    uint64_t t_ld = poll(0x04);
    ckv("the first character moves into the shifter within a cell", t_ld <= (uint64_t)CELL + 1, 1);
    dwr(B, 0x7e);
    ckv("a second character waits behind the first: Tx buffer not empty", rd(B, 0) & 0x04, 0x00);
    uint64_t t_tbe = poll(0x04) + 2;           // + the write and the read above
    printf("       buffer empty again %llu PCLKs after the first load\n", (unsigned long long)t_tbe);
    ckv("the DPLL is no clock, yet the character leaves: buffer empty ten cells on",
        t_tbe >= 10u * CELL && t_tbe <= 10u * CELL + 2, 1);
    ckv("the second character is still going: no Tx Underrun/EOM yet", rd(B, 0) & 0x40, 0x00);
    ckv("Tx IP", rd(A, 3) & 0x02, 0x02);
    cmd(B, 0x28);              // reset Tx IP: nothing more to send
    uint64_t t_eom = t_tbe + 3 + poll(0x40);   // + the three accesses above
    printf("       Tx Underrun/EOM %llu PCLKs after the first load\n", (unsigned long long)t_eom);
    ckv("run dry: Tx Underrun/EOM set ten cells after that",
        t_eom + 2 >= 20u * CELL && t_eom <= 20u * CELL + 2, 1);
    ckv("... with an Ext/Status interrupt", rd(A, 3) & 0x01, 0x01);
    ckv("synchronous characters are not given to the host", (unsigned)(txchars[B].size() - before), 0);
    cmd(B, 0x10);
    // back to asynchronous: RR0 D4 is the /SYNC pin again
    wr(B, 4, 0x44);
    pclk(3);
    ckv("asynchronous again: RR0 D4 follows /SYNC (high: 0)", rd(B, 0) & 0x10, 0x00);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vz85c30;
    top->intack_n = 1;
    test_reset();
    test_pointer();
    test_sync_min();
    test_vector();
    test_brg_tx();
    test_tx_format();
    test_rx();
    test_loop();
    test_int();
    test_ext();
    test_resets();
    test_host();
    test_rom();
    printf("tb_z85c30: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
