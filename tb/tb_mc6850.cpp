// tb_mc6850.cpp - the MC6850 core, checked against the data sheet.
//
//     make check-mc6850
//
// Every expectation is derived from the MC6850 data sheet in Motorola's
// 1983 8-Bit Microprocessor and Peripheral Data book ("p." below is the
// book's page, 3-494 to 3-502) and written out where it is used. None was
// obtained by running the core.
//
// Time. A register access is one core clock with `e_en` (the falling edge
// of E). A serial clock period is four core clocks: three with no enable,
// so that a new RxD level is through the core's synchronisers, then one
// with `txc_en` and/or `rxc_en`. RxD is fed from a queue with one level
// per receiver clock: the level the receiver sees on its k-th clock after
// the queue is loaded is q[k]. TxD is logged after every transmitter
// clock: lg[k] is TxD after the k-th TX CLK falling edge since mark().
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc6850.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vmc6850 *top;
static int fails, checks;

// Status bits, p.3-500 Table 1 and p.3-501..502.
constexpr int RDRF = 1, TDRE = 2, DCD = 4, CTS = 8, FE = 16, OVRN = 32, PE = 64, IRQ = 128;
// Control register fields, p.3-501.
constexpr int DIV1 = 0, DIV16 = 1, DIV64 = 2, MRESET = 3;
constexpr int W7E2 = 0 << 2, W7O2 = 1 << 2, W7E1 = 2 << 2, W7O1 = 3 << 2,
              W8N2 = 4 << 2, W8N1 = 5 << 2, W8E1 = 6 << 2, W8O1 = 7 << 2;
constexpr int TC_RL_TID = 0 << 5, TC_RL_TIE = 1 << 5, TC_RH_TID = 2 << 5, TC_BRK = 3 << 5;
constexpr int RIE = 0x80;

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

// ---- the world outside the chip ------------------------------------------

static std::vector<uint8_t> rq;    // RxD levels, one per receiver clock
static size_t rq_next;
static int rx_idle = 1;
static int cts_n = 0, dcd_n = 0;
static std::vector<uint8_t> lg;    // TxD after each transmitter clock

static void drive() {
    top->cts_n = cts_n;
    top->dcd_n = dcd_n;
}

static void clk1(bool e = false, bool tx = false, bool rx = false) {
    top->e_en = e; top->txc_en = tx; top->rxc_en = rx;
    drive();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->e_en = 0; top->txc_en = 0; top->rxc_en = 0;
    top->cs = 0;
    top->eval();
}

// One serial clock period: the next RxD level (if the receiver clocks),
// three settling clocks, then the edge(s).
static void sclk(bool tx, bool rx) {
    if (rx) top->rxd = rq_next < rq.size() ? rq[rq_next++] : rx_idle;
    for (int i = 0; i < 3; i++) clk1();
    clk1(false, tx, rx);
    if (tx) lg.push_back(top->txd);
}
static void ticks(int n, bool tx = true, bool rx = true) {
    for (int i = 0; i < n; i++) sclk(tx, rx);
}
static void mark() { lg.clear(); }
static void settle() { for (int i = 0; i < 3; i++) clk1(); }

static void wr(int rs, uint8_t v) {
    top->cs = 1; top->rw = 0; top->rs = rs; top->din = v;
    clk1(true);
}
static uint8_t rd(int rs) {
    top->cs = 1; top->rw = 1; top->rs = rs; top->eval();
    uint8_t v = top->dout;
    clk1(true);
    return v;
}
// status without the side effect of a read (no E edge)
static uint8_t peek() {
    top->cs = 0; top->rw = 1; top->rs = 0; top->eval();
    return top->dout;
}

// ---- the frame the data sheet defines (p.3-498, p.3-501) -----------------
//
// Start bit (0), the data bits LSB first, parity "between the last data
// bit and the first stop bit", one or two stop bits (1). Seven-bit words
// always carry parity. Even parity: the total number of ones, data and
// parity, is even; odd: odd (p.3-502).
struct Fmt { int bits, par, stops; };   // par: 0 none, 1 even, 2 odd
static Fmt fmt_of(int ws) {
    static const Fmt t[8] = { {7, 1, 2}, {7, 2, 2}, {7, 1, 1}, {7, 2, 1},
                              {8, 0, 2}, {8, 0, 1}, {8, 1, 1}, {8, 2, 1} };
    return t[ws];
}
static std::vector<uint8_t> frame(int ws, uint8_t v, bool bad_par = false,
                                  bool bad_stop = false) {
    Fmt f = fmt_of(ws);
    std::vector<uint8_t> b;
    b.push_back(0);
    int ones = 0;
    for (int i = 0; i < f.bits; i++) { b.push_back((v >> i) & 1); ones += (v >> i) & 1; }
    if (f.par) {
        int p = (f.par == 1) ? (ones & 1) : !(ones & 1);
        b.push_back(bad_par ? !p : p);
    }
    for (int i = 0; i < f.stops; i++) b.push_back(i == 0 && bad_stop ? 0 : 1);
    return b;
}
// queue a frame for a receiver running at `n` clocks per bit
static void rx_frame(const std::vector<uint8_t> &bits, int n) {
    for (uint8_t b : bits)
        for (int i = 0; i < n; i++) rq.push_back(b);
}

// The same, but each data, parity and stop bit holds its level only on
// the middle six of its n clocks (n/2-3 .. n/2+2) and the complement
// elsewhere, so only a receiver that samples mid-bit reads it right.
static void rx_frame_narrow(const std::vector<uint8_t> &bits, int n) {
    for (size_t k = 0; k < bits.size(); k++)
        for (int i = 0; i < n; i++)
            rq.push_back(k == 0 ? 0 : ((i >= n / 2 - 3 && i <= n / 2 + 2) ? bits[k] : !bits[k]));
    rq.push_back(1);
}

static void reset_core() {
    top->rst = 1;
    for (int i = 0; i < 4; i++) clk1();
    top->rst = 0;
    clk1();
}
// master reset, then the given control word (p.3-498, p.3-501)
static void setup(uint8_t ctl) {
    rq.clear(); rq_next = 0; rx_idle = 1; cts_n = 0; dcd_n = 0;
    top->rxd = 1;
    settle();
    wr(0, MRESET);
    wr(0, ctl);
    settle();
}

// ---- tests ---------------------------------------------------------------

static void test_power_on() {
    printf("power-on reset (p.3-498)\n");
    reset_core();
    settle();
    // "hold the chip in a reset state ... prior to initialization"
    ckv("status after power-on: TDRE held clear, nothing else", peek() & ~CTS & ~DCD, 0);
    ck("/RTS high after power-on", top->rts_n == 1);
    ck("/IRQ released after power-on", top->irq_pull == 0);
    ck("Tx Data marking after power-on", top->txd == 1);
    // the power-on reset is released only by a master reset
    wr(0, DIV16 | W8N1 | TC_RL_TIE);
    settle();
    ck("a control word without master reset does not release it", (peek() & TDRE) == 0);
    ck("... /RTS still high", top->rts_n == 1);
    ck("... /IRQ still released (TIE set, TDR empty)", top->irq_pull == 0);
    // "During the first master reset, the IRQ and RTS outputs are held at level 1"
    wr(0, MRESET | TC_RL_TID);
    settle();
    ck("first master reset with CR6..5 = 00: /RTS held high", top->rts_n == 1);
    wr(0, DIV16 | W8N1 | TC_RL_TID);
    settle();
    ck("released: /RTS follows CR6..5 = 00 (low)", top->rts_n == 0);
    ck("released: TDRE set", (peek() & TDRE) != 0);
    // "On all other master resets, the RTS output can be programmed"
    wr(0, MRESET | TC_RL_TID);
    settle();
    ck("second master reset with CR6..5 = 00: /RTS low", top->rts_n == 0);
    wr(0, MRESET | TC_RH_TID);
    settle();
    ck("second master reset with CR6..5 = 10: /RTS high", top->rts_n == 1);
    // "... with the IRQ output held high"
    wr(0, MRESET | TC_RL_TIE | RIE);
    settle();
    ck("master reset with TIE: /IRQ held released", top->irq_pull == 0);
    ckv("master reset: status IRQ, TDRE, RDRF clear", peek() & (IRQ | TDRE | RDRF), 0);
    wr(0, DIV16 | W8N1 | TC_RL_TIE);
    settle();
    ck("released with TIE and TDR empty: /IRQ low", top->irq_pull == 1);
}

static void test_cr_rts_break() {
    printf("transmitter control, CR6..5 (p.3-501)\n");
    setup(DIV1 | W8N1 | TC_RL_TID);
    ck("00: /RTS low", top->rts_n == 0);
    ck("00: no break", top->txd == 1);
    wr(0, DIV1 | W8N1 | TC_RL_TIE); settle();
    ck("01: /RTS low", top->rts_n == 0);
    wr(0, DIV1 | W8N1 | TC_RH_TID); settle();
    ck("10: /RTS high", top->rts_n == 1);
    mark(); ticks(3, true, false);
    ck("10: no break (Tx Data marking)", lg.back() == 1);
    ck("10: /IRQ released (TDRE but no TIE)", top->irq_pull == 0);
    wr(0, DIV1 | W8N1 | TC_BRK); settle();
    ck("11: /RTS low", top->rts_n == 0);
    mark(); ticks(20, true, false);
    bool all0 = lg.size() == 20;
    for (uint8_t b : lg) all0 = all0 && b == 0;
    ck("11: Tx Data held at space (break) for 20 bit times", all0);
    ck("11: no transmit interrupt", top->irq_pull == 0);
    wr(0, DIV1 | W8N1 | TC_RL_TID); settle();
    mark(); ticks(2, true, false);
    ck("00 again: Tx Data marking", lg.back() == 1);
}

// Write one byte and log the line; in /1 every TX clock is a bit.
static void test_tx_formats() {
    printf("transmit word formats, divide by 1 (p.3-498, p.3-501)\n");
    const uint8_t vals[] = { 0x55, 0xc1, 0x00, 0xb7 };
    for (int ws = 0; ws < 8; ws++) {
        for (uint8_t v : vals) {
            setup(DIV1 | (ws << 2));
            ticks(3, true, false);
            mark();
            wr(1, v);
            ticks(1, true, false);
            wr(1, (uint8_t)~v);           // double buffered: waits for the stops
            ticks(26, true, false);
            // the transfer takes place at the next bit boundary: the
            // start bit is the first clock's output; the second character
            // starts the bit after the first one's last stop bit
            std::vector<uint8_t> want = frame(ws, v), b2 = frame(ws, (uint8_t)~v);
            want.insert(want.end(), b2.begin(), b2.end());
            while (want.size() < 27) want.push_back(1);
            char w[112];
            snprintf(w, sizeof w, "word select %d%d%d, bytes %02x %02x: start, data, parity, stops, back to back",
                     ws >> 2, (ws >> 1) & 1, ws & 1, v, (uint8_t)~v);
            ck(w, lg == want);
        }
    }
}

static void test_tx_timing() {
    printf("transmit timing, double buffering and TDRE (p.3-498, p.3-500, p.3-501)\n");
    for (int n : {16, 64}) {
        setup((n == 16 ? DIV16 : DIV64) | W8N1);
        ticks(5, true, false);     // the divider is free running
        mark();
        wr(1, 0xa5);
        ck("TDRE clears on the write (p.3-500)", (peek() & TDRE) == 0);
        int t0 = -1;
        for (int i = 0; i < n + 1 && t0 < 0; i++) {
            sclk(true, false);
            if (lg.back() == 0) t0 = i;
        }
        char w[96];
        snprintf(w, sizeof w, "/%d: start bit within one bit time of the write", n);
        ck(w, t0 >= 0 && t0 < n);
        snprintf(w, sizeof w, "/%d: TDRE set as the transfer begins the character", n);
        ck(w, (peek() & TDRE) != 0);
        // second character while the first is shifting
        wr(1, 0x3c);
        ticks(22 * n, true, false);
        std::vector<uint8_t> want = frame(5, 0xa5), b = frame(5, 0x3c);
        want.insert(want.end(), b.begin(), b.end());
        want.push_back(1);
        std::vector<uint8_t> got;
        // sample the middle of every bit, counted from the start bit
        for (size_t k = 0; k < want.size(); k++) {
            size_t at = t0 + k * n + n / 2;
            got.push_back(at < lg.size() ? lg[at] : 9);
        }
        snprintf(w, sizeof w, "/%d: two characters back to back, %d clocks a bit", n, n);
        ck(w, got == want);
        // bit edges: exactly n clocks apart
        bool edges = lg[t0 + n - 1] == 0 && lg[t0 + n] == (0xa5 & 1);
        snprintf(w, sizeof w, "/%d: the start bit lasts exactly %d clocks", n, n);
        ck(w, edges);
    }
    // TDRE stays clear until the second character starts
    setup(DIV1 | W8N2);
    ticks(2, true, false);
    wr(1, 0x11);
    ticks(1, true, false);            // first starts
    wr(1, 0x22);
    ticks(10, true, false);           // start + 8 data + first stop
    ck("8N2: TDRE clear while the first character's stop bits run", (peek() & TDRE) == 0);
    ticks(1, true, false);            // second stop
    ck("8N2: TDRE set when the last stop bit ends and the second character begins...", (peek() & TDRE) != 0);
    // the bit after the last stop is the second character's start
    ck("... because the second character started at once", lg.back() == 0);
}

static void test_tx_cts() {
    printf("/CTS inhibits TDRE, and the transmit interrupt (p.3-499, p.3-500, p.3-501)\n");
    setup(DIV1 | W8N1 | TC_RL_TIE);
    ck("TIE, TDR empty, /CTS low: /IRQ low", top->irq_pull == 1);
    ckv("status: TDRE and IRQ", peek() & (TDRE | IRQ | CTS), TDRE | IRQ);
    cts_n = 1; settle();
    ckv("/CTS high: CTS status set, TDRE inhibited, IRQ clear", peek() & (TDRE | IRQ | CTS), CTS);
    ck("/CTS high: /IRQ released", top->irq_pull == 0);
    wr(0, MRESET | TC_RL_TIE);
    settle();
    ck("master reset does not affect the CTS status bit", (peek() & CTS) != 0);
    wr(0, DIV1 | W8N1 | TC_RL_TIE);
    cts_n = 0; settle();
    ck("/CTS low again: /IRQ low", top->irq_pull == 1);
    wr(1, 0x42);
    ck("writing TDR clears the transmit interrupt", top->irq_pull == 0);
    ck("... and the IRQ status bit", (peek() & IRQ) == 0);
    ticks(1, true, false);
    ck("the transfer to the shift register sets it again", top->irq_pull == 1);
    wr(0, DIV1 | W8N1 | TC_RL_TID); settle();
    ck("CR6..5 = 00 masks it", top->irq_pull == 0);
    wr(0, DIV1 | W8N1 | TC_RH_TID); settle();
    ck("CR6..5 = 10 masks it", top->irq_pull == 0);
    wr(0, DIV1 | W8N1 | TC_BRK); settle();
    ck("CR6..5 = 11 masks it", top->irq_pull == 0);
}

// Receive one frame at n clocks a bit and return (status, data).
static void rx_go(int n, int extra) {
    ticks((int)(rq.size() - rq_next) + extra, false, true);
}

static void test_rx_basic() {
    printf("receive, divide by 16 and 64 (p.3-499, p.3-500, p.3-501)\n");
    for (int n : {16, 64}) {
        int dv = n == 16 ? DIV16 : DIV64;
        for (int ws : {5, 4, 7, 6, 2, 3, 0, 1}) {
            setup(dv | (ws << 2));
            uint8_t v = 0xa6;
            rx_frame(frame(ws, v), n);
            rx_go(n, 0);
            Fmt f = fmt_of(ws);
            uint8_t want = f.bits == 7 ? (v & 0x7f) : v;
            char w[96];
            snprintf(w, sizeof w, "/%d ws %d: RDRF set, no errors", n, ws);
            ckv(w, peek() & (RDRF | FE | PE | OVRN), RDRF);
            snprintf(w, sizeof w, "/%d ws %d: data (D7 zero in 7-bit modes)", n, ws);
            ckv(w, rd(1), want);
            snprintf(w, sizeof w, "/%d ws %d: the read clears RDRF", n, ws);
            ck(w, (peek() & RDRF) == 0);
            snprintf(w, sizeof w, "/%d ws %d: the read is non-destructive", n, ws);
            ckv(w, rd(1), want);
        }
    }
    // 7-bit after 8-bit: D7 is zero, not left over from the earlier word
    setup(DIV16 | W8N1);
    rx_frame(frame(5, 0xff), 16);
    rx_go(16, 4);
    ckv("8N1 0xff received", rd(1), 0xff);
    wr(0, DIV16 | W7E1);
    rx_frame(frame(2, 0xff), 16);
    rx_go(16, 4);
    ckv("then 7E1 0x7f: D7 reads zero", rd(1), 0x7f);
}

// Mid-bit sampling: each bit's level holds only on samples 5..10 of its
// sixteen (counted from the bit's first clock), the complement elsewhere.
static void test_rx_sampling() {
    printf("receive bit synchronisation and false start deletion (p.3-499)\n");
    setup(DIV16 | W8N1);
    rx_frame_narrow(frame(5, 0x5a), 16);
    rx_go(16, 8);
    ckv("/16: each bit taken from the middle of its sixteen clocks", rd(1), 0x5a);

    setup(DIV16 | W8N1);
    for (int i = 0; i < 7; i++) rq.push_back(0);
    for (int i = 0; i < 40; i++) rq.push_back(1);
    rx_go(16, 200);
    ck("/16: seven low samples are a false start (no character)", (peek() & RDRF) == 0);
    // eight lows, then a frame whose data bits read as 0x81 only when the
    // eighth low is the synchronisation point
    setup(DIV16 | W8N1);
    for (int i = 0; i < 7; i++) rq.push_back(0);
    rq.push_back(1);                  // the count starts again
    rx_frame_narrow(frame(5, 0x81), 16);
    rx_go(16, 4);
    ckv("/16: a high sample restarts the count; the next start is valid", peek() & RDRF, RDRF);
    ckv("... and the character is right", rd(1), 0x81);

    // a start bit exactly eight samples long, then full-width bits: the
    // eighth low sample synchronises, so each bit is taken sixteen clocks
    // on from there, inside it (D0 = 1 makes a ninth low impossible)
    setup(DIV16 | W8N1);
    {
        std::vector<uint8_t> c = frame(5, 0xb5);
        for (int i = 0; i < 8; i++) rq.push_back(0);
        for (size_t k = 1; k < c.size(); k++)
            for (int i = 0; i < 16; i++) rq.push_back(c[k]);
    }
    rx_go(16, 16);
    ckv("/16: a start bit of exactly eight low samples is valid",
        (peek() & RDRF) ? rd(1) : 0x100, 0xb5);

    setup(DIV64 | W8N1);
    for (int i = 0; i < 31; i++) rq.push_back(0);
    for (int i = 0; i < 100; i++) rq.push_back(1);
    rx_go(64, 800);
    ck("/64: thirty-one low samples are a false start", (peek() & RDRF) == 0);
    setup(DIV64 | W8N1);
    rx_frame_narrow(frame(5, 0xc3), 64);
    rx_go(64, 40);
    ckv("/64: thirty-two lows synchronise, each bit taken from its middle",
        (peek() & RDRF) ? rd(1) : 0x100, 0xc3);
    setup(DIV64 | W8N1);
    for (int i = 0; i < 31; i++) rq.push_back(0);
    rq.push_back(1);
    rx_frame_narrow(frame(5, 0x3c), 64);
    rx_go(64, 40);
    ckv("/64: a high sample restarts the count of thirty-two",
        (peek() & RDRF) ? rd(1) : 0x100, 0x3c);

    // divide by 1: one clock a bit, externally synchronised
    setup(DIV1 | W8E1);
    rq.push_back(1); rq.push_back(1);
    rx_frame(frame(6, 0x96), 1);
    rx_go(1, 2);
    ckv("/1: one sample a bit, the first low one is the start bit", peek() & (RDRF | PE | FE), RDRF);
    ckv("/1: data", rd(1), 0x96);
    setup(DIV1 | W8N1);
    rx_frame(frame(5, 0x01), 1);
    rx_go(1, 0);
    ckv("/1: first of two characters back to back", rd(1), 0x01);
    rx_frame(frame(5, 0x80), 1);
    rx_go(1, 0);
    ckv("/1: the second, its start bit straight after the first stop bit",
        peek() & (RDRF | OVRN | FE), RDRF);
    ckv("/1: second data", rd(1), 0x80);
}

static void test_rx_errors() {
    printf("framing and parity errors (p.3-501, p.3-502)\n");
    for (int ws : {0, 1, 2, 3, 6, 7}) {
        setup(DIV16 | (ws << 2));
        rx_frame(frame(ws, 0x35, true, false), 16);
        rx_go(16, 8);
        char w[96];
        snprintf(w, sizeof w, "ws %d: wrong parity sets PE, not FE", ws);
        ckv(w, peek() & (PE | FE | RDRF), PE | RDRF);
    }
    setup(DIV16 | W8N1);
    rx_frame(frame(5, 0x35), 16);
    rx_go(16, 8);
    ck("8N1: parity never checked", (peek() & PE) == 0);
    rd(1);
    // first stop bit low past its middle (samples 0..9 of 16), then mark:
    // too short a low to be taken for a start bit afterwards
    {
        std::vector<uint8_t> f = frame(5, 0x35);
        f.pop_back();
        rx_frame(f, 16);
        for (int i = 0; i < 16; i++) rq.push_back(i <= 9 ? 0 : 1);
    }
    rx_go(16, 8);
    ckv("missing stop bit sets FE", peek() & (FE | PE | RDRF), FE | RDRF);
    ck("FE stays through a status read (as long as the character is there)",
       (peek() & FE) && (rd(0) & FE) && (peek() & FE));
    ckv("the character itself", rd(1), 0x35);
    rx_frame(frame(5, 0x36), 16);
    rx_go(16, 8);
    ckv("the next good character clears FE", peek() & (FE | RDRF), RDRF);
    rd(1);
    // two stop bits: only the first is checked
    setup(DIV16 | W8N2);
    std::vector<uint8_t> f = frame(4, 0x77);
    f.back() = 0;                      // second stop bit low
    rx_frame(f, 16);
    rx_go(16, 0);                      // checked before anything after it
    ckv("8N2: second stop bit low is not a framing error", peek() & (FE | RDRF), RDRF);
    ckv("8N2: data", rd(1), 0x77);
    // two stop bits: the first is still checked
    for (int ws : {0, 4}) {
        setup(DIV16 | (ws << 2));
        std::vector<uint8_t> g = frame(ws, 0x29);
        g.pop_back(); g.pop_back();
        rx_frame(g, 16);
        for (int i = 0; i < 16; i++) rq.push_back(i <= 9 ? 0 : 1);
        rx_frame({1, 1}, 16);
        rx_go(16, 8);
        char w[64];
        snprintf(w, sizeof w, "ws %d (two stops): first stop bit low sets FE", ws);
        ck(w, (peek() & (FE | RDRF)) == (FE | RDRF));
    }
    // PE goes with its character
    setup(DIV16 | W8E1);
    rx_frame(frame(6, 0x01, true), 16);
    rx_go(16, 8);
    ck("PE set", peek() & PE);
    rd(1);
    ck("PE still set once the character is read (present while it is in RDR)", peek() & PE);
    rx_frame(frame(6, 0x01), 16);
    rx_go(16, 8);
    ck("the next good character clears PE", (peek() & PE) == 0);
}

static void test_rx_irq_overrun() {
    printf("receive interrupt and overrun (p.3-499, p.3-501, p.3-502)\n");
    setup(DIV16 | W8N1 | RIE | TC_RH_TID);
    ck("RIE, nothing received: /IRQ released", top->irq_pull == 0);
    rx_frame(frame(5, 0x11), 16);
    rx_go(16, 4);
    ck("RDRF with RIE: /IRQ low", top->irq_pull == 1);
    rd(0);
    ck("a read of status does not clear RDRF", (peek() & RDRF) && top->irq_pull == 1);
    ckv("status IRQ bit follows", peek() & (IRQ | RDRF), IRQ | RDRF);
    ckv("data", rd(1), 0x11);
    ck("reading data clears it", top->irq_pull == 0 && (peek() & IRQ) == 0);
    wr(0, DIV16 | W8N1 | TC_RH_TID);
    rx_frame(frame(5, 0x12), 16);
    rx_go(16, 4);
    ck("RIE clear: RDRF does not interrupt", top->irq_pull == 0 && (peek() & RDRF));
    rd(1);

    // overrun: two characters without a read
    wr(0, DIV16 | W8N1 | RIE | TC_RH_TID);
    rx_frame(frame(5, 0x21), 16);
    rx_frame(frame(5, 0x22), 16);
    rx_go(16, 4);
    ckv("second character lost: RDRF set, overrun NOT yet shown", peek() & (RDRF | OVRN), RDRF);
    ckv("read: the valid character before the overrun", rd(1), 0x21);
    ckv("then OVRN shows, and RDRF remains set", peek() & (RDRF | OVRN | IRQ), RDRF | OVRN | IRQ);
    ck("/IRQ still low", top->irq_pull == 1);
    rd(0);
    ckv("the next read of data still returns the old character", rd(1), 0x21);
    ckv("and clears OVRN and RDRF", peek() & (RDRF | OVRN | IRQ), 0);
    ck("/IRQ released", top->irq_pull == 0);
    // character synchronisation is maintained through the overrun
    rx_frame(frame(5, 0x23), 16);
    rx_go(16, 4);
    ckv("the next character is received normally", rd(1), 0x23);
    // overrun with the IRQ masked: no interrupt, still the status
    wr(0, DIV16 | W8N1 | TC_RH_TID);
    rx_frame(frame(5, 0x31), 16);
    rx_frame(frame(5, 0x32), 16);
    rx_frame(frame(5, 0x33), 16);
    rx_go(16, 4);
    ckv("three characters, no read", rd(1), 0x31);
    ck("overrun shown after the read", peek() & OVRN);
    ck("RIE clear: no interrupt from overrun", top->irq_pull == 0);
    // master reset clears the receiver's status, and holds /IRQ off at once
    wr(0, DIV16 | W8N1 | RIE | TC_RH_TID);
    ck("RDRF with RIE: /IRQ low before the master reset", top->irq_pull == 1);
    wr(0, MRESET | RIE | TC_RH_TID);
    ck("master reset: /IRQ released at once", top->irq_pull == 0);
    settle();
    ckv("master reset clears RDRF, OVRN", peek() & (RDRF | OVRN | FE | PE), 0);
}

static void test_dcd() {
    printf("data carrier detect (p.3-499, p.3-500, p.3-501)\n");
    setup(DIV16 | W8N1 | RIE | TC_RH_TID);
    ck("/DCD low: status DCD clear", (peek() & DCD) == 0);
    dcd_n = 1;
    settle();
    ck("/DCD high without an RX clock: not yet seen", (peek() & DCD) == 0);
    ticks(1, false, true);
    ck("/DCD high, sampled on RX CLK: status DCD set", peek() & DCD);
    ck("... and the receive interrupt", top->irq_pull == 1 && (peek() & IRQ));
    dcd_n = 0;
    ticks(2, false, true);
    ck("/DCD low again: DCD status stays set", peek() & DCD);
    rd(1);
    ck("a read of data alone does not clear it", (peek() & DCD) && top->irq_pull == 1);
    rd(0);
    ck("a status read alone does not clear it", (peek() & DCD) && top->irq_pull == 1);
    rd(1);
    ck("status read, then data read: cleared", (peek() & DCD) == 0 && top->irq_pull == 0);

    // a status read before the transition does not count
    rd(0);
    dcd_n = 1; ticks(1, false, true);
    dcd_n = 0; ticks(1, false, true);
    rd(1);
    ck("status read BEFORE the transition, then data: not cleared", peek() & DCD);
    rd(0); rd(1);
    ck("status read after it, then data: cleared", (peek() & DCD) == 0);

    // input still high after the sequence: interrupt cleared, bit follows
    dcd_n = 1; ticks(1, false, true);
    rd(0); rd(1);
    ck("input still high after the sequence: interrupt cleared", top->irq_pull == 0);
    ck("... and the DCD bit stays high", peek() & DCD);
    dcd_n = 0; ticks(1, false, true);
    ck("... following the input", (peek() & DCD) == 0);

    // RIE clear: no interrupt from DCD
    wr(0, DIV16 | W8N1 | TC_RH_TID);
    dcd_n = 1; ticks(1, false, true);
    ck("RIE clear: DCD sets the status bit but no interrupt", (peek() & DCD) && top->irq_pull == 0);
    dcd_n = 0; ticks(1, false, true);
    rd(0); rd(1);

    // DCD high inhibits the receiver and makes RDRF read empty
    wr(0, DIV16 | W8N1 | TC_RH_TID);
    rx_frame(frame(5, 0x44), 16);
    rx_go(16, 4);
    ck("character received", peek() & RDRF);
    dcd_n = 1; ticks(1, false, true);
    ck("DCD high: RDRF indicates empty", (peek() & RDRF) == 0);
    ckv("the character is still in RDR", rd(1), 0x44);
    rx_frame(frame(5, 0x55), 16);
    rx_go(16, 4);
    ck("DCD high: a frame on Rx Data is not received", (peek() & (RDRF | OVRN)) == 0);
    // master reset clears the latch; the bit follows the input
    dcd_n = 0; ticks(1, false, true);
    ck("DCD low again: still nothing received (RDRF clear)", (peek() & RDRF) == 0);
    ck("latched", peek() & DCD);
    wr(0, MRESET | TC_RH_TID);
    settle();
    ck("master reset clears the latched DCD", (peek() & DCD) == 0);
    dcd_n = 1; ticks(1, false, true);
    ck("during master reset the DCD bit follows the input", peek() & DCD);
    dcd_n = 0; ticks(1, false, true);
    wr(0, DIV16 | W8N1 | TC_RH_TID);
}

static void test_master_reset_activity() {
    printf("master reset initialises the transmitter and receiver (p.3-501)\n");
    setup(DIV1 | W8N1);
    ticks(1, true, false);
    wr(1, 0x00);
    ticks(3, true, false);
    wr(1, 0x00);
    wr(0, MRESET);
    mark(); ticks(12, true, false);
    bool mark_all = true;
    for (uint8_t b : lg) mark_all = mark_all && b == 1;
    ck("master reset mid-character: Tx Data marking", mark_all);
    wr(0, DIV1 | W8N1);
    mark(); ticks(12, true, false);
    mark_all = true;
    for (uint8_t b : lg) mark_all = mark_all && b == 1;
    ck("released: the character waiting in TDR was discarded", mark_all);
    ck("released: TDRE set", peek() & TDRE);
    // writes to TDR while held in reset are lost
    wr(0, MRESET);
    wr(1, 0x99);
    wr(0, DIV1 | W8N1);
    mark(); ticks(12, true, false);
    mark_all = true;
    for (uint8_t b : lg) mark_all = mark_all && b == 1;
    ck("a TDR write during master reset sends nothing", mark_all);
}

static void test_word_change_immediate() {
    printf("word select changes take effect at once (p.3-501)\n");
    setup(DIV1 | W8N1);
    ticks(2, true, false);
    mark();
    wr(1, 0x7f);
    ticks(1, true, false);               // start bit
    wr(0, DIV1 | W7E1);                  // not buffered
    ticks(12, true, false);
    // start, then the rest under 7E1: seven ones, parity (even over seven
    // ones: 1), stop; 8N1 would have sent a 0 for D7 after the seven
    std::vector<uint8_t> want = {0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    ck("changing 8N1 to 7E1 mid-character: 7 data bits then parity", lg == want);
}

static void test_bus() {
    printf("bus outputs (p.3-499, p.3-500)\n");
    setup(DIV1 | W8N1);
    top->cs = 1; top->rw = 1; top->rs = 0; top->eval();
    ck("selected read: dout_oe", top->dout_oe == 1);
    top->rw = 0; top->eval();
    ck("selected write: no dout_oe", top->dout_oe == 0);
    top->cs = 0; top->rw = 1; top->eval();
    ck("not selected: no dout_oe", top->dout_oe == 0);
    // an access without the E edge does nothing
    rx_frame(frame(5, 0x66), 1);
    rq.insert(rq.begin(), 1);
    rx_go(1, 2);
    top->cs = 1; top->rw = 1; top->rs = 1; top->eval();
    clk1(false);
    ck("RDR read without E: RDRF stays set", peek() & RDRF);
    top->cs = 0;
    // R/W low with RS high is TDR, not control
    wr(1, 0x03);
    settle();
    ck("a write of 0x03 to TDR is not a master reset", (peek() & TDRE) == 0);
    ck("status register on RS low", (rd(0) & RDRF) != 0);
    ckv("receive data on RS high", rd(1), 0x66);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc6850;
    top->rxd = 1;
    top->cts_n = 0;
    top->dcd_n = 0;

    test_power_on();
    test_cr_rts_break();
    test_tx_formats();
    test_tx_timing();
    test_tx_cts();
    test_rx_basic();
    test_rx_sampling();
    test_rx_errors();
    test_rx_irq_overrun();
    test_dcd();
    test_master_reset_activity();
    test_word_change_immediate();
    test_bus();

    printf("tb_mc6850: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
