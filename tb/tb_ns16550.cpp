// tb_ns16550.cpp - the 16550 core, checked against the data sheet.
//
//     make check-ns16550
//
// Every expectation is derived from the TI/National PC16550D data sheet
// (SNLS378C, "p." below), National's AN-491 and AN-493 and the WD
// 8250/82C50/16C450 data sheet where the PC16550D is silent, and written
// out where it is used. None was obtained by running the core.
//
// Time. One XIN cycle is DIV core clocks with `xin_en` on the first; a
// register access is a core clock of its own between XIN cycles (the
// part's bus is asynchronous to XIN). With divisor 1 every XIN cycle is
// a 16x clock, which is how most of the serial checks run.
//
// SIN is fed from a queue of levels, one per RECEIVER clock; level i of a
// frame is the one the receiver sees on its i-th clock after it first
// sees level 0, so "the sample at index 8" is the mid-start-bit sample.
// SOUT is logged after every XIN cycle; `lg[k]` is the state after the
// k-th cycle since the last mark().
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vns16550.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vns16550 *top;
static int fails, checks;

enum { RBR = 0, THR = 0, DLL = 0, IER = 1, DLM = 1, IIR = 2, FCR = 2, LCR = 3,
       MCR = 4, LSR = 5, MSR = 6, SCR = 7 };
enum { DR = 1, OE = 2, PE = 4, FE = 8, BI = 16, THRE = 32, TEMT = 64, ERRF = 128 };

static const int DIV = 4;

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

// ---- the world outside the chip --------------------------------------

static int sin_idle = 1;
static std::vector<uint8_t> sin_q;
static size_t sin_next;        // next queue index to put on SIN
static long sin_cur = -1;      // queue index now on SIN, -1 = idle level
static int cts_n = 1, dsr_n = 1, dcd_n = 1, ri_n = 1;
static int rclk_div;           // 0: RCLK wired to BAUDOUT; k: RCLK = XIN / k
static int rclk_phase;

struct Tick {
    bool baud, rx;
    long seen;                 // index into sin_q the receiver saw, or -1
    uint8_t sout, lsr, intr, txrdy_n, rxrdy_n, baudout_n, iir;
};
static std::vector<Tick> lg;

static void drive() {
    top->sin = sin_cur >= 0 ? sin_q[sin_cur] : sin_idle;
    top->cts_n = cts_n; top->dsr_n = dsr_n; top->dcd_n = dcd_n; top->ri_n = ri_n;
    top->rclk_baud = rclk_div == 0;
}

// one core clock; returns baud_en as it stood before the edge
static bool clk1(bool xin, bool rclk) {
    top->xin_en = xin;
    top->rclk_en = rclk;
    drive();
    top->clk = 0; top->eval();
    bool be = top->baud_en;
    top->clk = 1; top->eval();
    top->xin_en = 0; top->rclk_en = 0;
    top->cs = 0; top->rd = 0; top->wr = 0;
    drive();
    top->eval();
    return be;
}

static uint8_t peek(int a) {
    top->cs = 0; top->rd = 0; top->addr = a; top->eval();
    return top->dout;
}

// One XIN cycle. The level the receiver saw on this cycle is the one set
// after the previous receiver clock; a new one is set after this one.
static void xin(int n = 1) {
    for (int i = 0; i < n; i++) {
        bool rc = false;
        if (rclk_div && ++rclk_phase >= rclk_div) { rclk_phase = 0; rc = true; }
        long seen = sin_cur;
        bool be = clk1(true, rc);
        bool rx = rclk_div ? rc : be;
        // a new level goes on the line after a receiver clock, so it is
        // through the synchroniser by the next one
        if (rx) sin_cur = sin_next < sin_q.size() ? (long)sin_next++ : -1;
        for (int j = 1; j < DIV; j++) clk1(false, false);
        Tick t;
        t.baud = be; t.rx = rx; t.seen = rx ? seen : -1;
        t.sout = top->sout; t.intr = top->intr; t.txrdy_n = top->txrdy_n;
        t.rxrdy_n = top->rxrdy_n; t.baudout_n = top->baudout_n;
        t.lsr = peek(LSR); t.iir = peek(IIR);
        lg.push_back(t);
    }
}
static void mark() { lg.clear(); }

static uint8_t rd(int a) {
    top->cs = 1; top->rd = 1; top->wr = 0; top->addr = a; top->eval();
    uint8_t v = top->dout;
    clk1(false, false);
    return v;
}
static void wr(int a, uint8_t v) {
    top->cs = 1; top->rd = 0; top->wr = 1; top->addr = a; top->din = v;
    clk1(false, false);
}

static void mr() {
    top->rst = 1;
    for (int i = 0; i < 3; i++) clk1(false, false);
    top->rst = 0;
    clk1(false, false);
    sin_q.clear(); sin_next = 0; sin_cur = -1; sin_idle = 1;
    rclk_div = 0;
}
static void set_div(unsigned d) {
    uint8_t l = peek(LCR);
    wr(LCR, l | 0x80);
    wr(DLL, d & 0xff);
    wr(DLM, d >> 8);
    wr(LCR, l & 0x7f);
}
// Reset into a known state: divisor 1 (every XIN cycle a 16x clock).
static void fresh(uint8_t lcr = 0x03) {
    cts_n = dsr_n = dcd_n = ri_n = 1;
    mr();
    set_div(1);
    wr(LCR, lcr);
    xin(4);
    mark();
}

// ---- frames ------------------------------------------------------------

// Character format from an LCR value (p.20).
struct Fmt { int nbits, pen, eps, stick, stop16; };
static Fmt fmt(uint8_t lcr) {
    Fmt f;
    f.nbits = 5 + (lcr & 3);
    f.pen = (lcr >> 3) & 1; f.eps = (lcr >> 4) & 1; f.stick = (lcr >> 5) & 1;
    f.stop16 = !(lcr & 4) ? 16 : (f.nbits == 5 ? 24 : 32);
    return f;
}
static int char_ticks(uint8_t lcr) {
    Fmt f = fmt(lcr);
    return 16 * (1 + f.nbits + f.pen) + f.stop16;
}
// The parity bit p.20 says to send: even -> data + parity have an even
// number of 1s; odd -> odd; stick -> 0 when EPS = 1, 1 when EPS = 0.
static int par_bit(unsigned d, Fmt f) {
    int ones = 0;
    for (int i = 0; i < f.nbits; i++) ones += (d >> i) & 1;
    if (f.stick) return f.eps ? 0 : 1;
    return f.eps ? (ones & 1) : !(ones & 1);
}
// The bits of a frame: (level, 16x clocks) from the start bit to the end
// of the stop bit(s).
static std::vector<std::pair<int, int>> bits(unsigned d, Fmt f, int par = -1, int stop = 1) {
    std::vector<std::pair<int, int>> b;
    b.push_back({0, 16});
    for (int i = 0; i < f.nbits; i++) b.push_back({(int)(d >> i) & 1, 16});
    if (f.pen) b.push_back({par < 0 ? par_bit(d, f) : par, 16});
    b.push_back({stop, f.stop16});
    return b;
}
static void put_frame(unsigned d, Fmt f, int par = -1, int stop = 1) {
    for (auto &p : bits(d, f, par, stop))
        for (int i = 0; i < p.second; i++) sin_q.push_back(p.first);
}
// A frame whose every bit holds its value ONLY on clock 8 of its sixteen
// and the opposite level on the other fifteen (the start bit is also low
// on clock 0, which is what starts the receiver). A receiver that samples
// anywhere but mid-bit (p.12 Figure 6: 8 RCLKs from the start edge to the
// sample, then one every 16) reads something else.
static void put_narrow(unsigned d, Fmt f) {
    auto b = bits(d, f);
    for (size_t k = 0; k < b.size(); k++) {
        int v = b[k].first;
        bool stopbit = k + 1 == b.size();
        for (int i = 0; i < b[k].second; i++) {
            if (stopbit) sin_q.push_back(1);
            else if (k == 0) sin_q.push_back((i == 0 || i == 8) ? 0 : 1);
            else sin_q.push_back(i == 8 ? v : !v);
        }
    }
}
static void put_idle(int n) { for (int i = 0; i < n; i++) sin_q.push_back(1); }
// Run until the queue is drained plus `extra` receiver clocks.
static void drain(int extra = 4) {
    while (sin_next < sin_q.size() || sin_cur >= 0) xin();
    xin(extra);
}
// the log entry at which the receiver saw queue index i
static long at_seen(long i) {
    for (size_t k = 0; k < lg.size(); k++) if (lg[k].seen == i) return (long)k;
    return -1;
}
// the stop-bit sample index of a frame that starts at queue index s
static long stop_idx(long s, Fmt f) { return s + 8 + 16 * (1 + f.nbits + f.pen); }

// First log entry at or after `from` with SOUT low, or -1.
static long sout_fall(long from = 0) {
    for (size_t k = from; k < lg.size(); k++) if (!lg[k].sout) return (long)k;
    return -1;
}
// Does the log from entry `ts` hold exactly this frame on SOUT?
static bool sout_is(long ts, unsigned d, Fmt f, int par = -1) {
    if (ts < 0) return false;
    long k = ts;
    for (auto &p : bits(d, f, par)) {
        for (int i = 0; i < p.second; i++, k++) {
            if (k >= (long)lg.size() || lg[k].sout != p.first) {
                printf("       (SOUT differs at entry %ld: got %d want %d)\n", k,
                       k < (long)lg.size() ? lg[k].sout : -1, p.first);
                return false;
            }
        }
    }
    return true;
}
// Run until the transmitter is empty (TEMT) or n cycles.
static void until_temt(int n = 4000) {
    for (int i = 0; i < n && !(peek(LSR) & TEMT); i++) xin();
}

// ---------------------------------------------------------------------

static void test_reset() {
    printf("reset (p.19 Table 3, p.5 MR)\n");
    mr();
    // DLL/DLM and SCR given values first, to see which survive
    wr(LCR, 0x80); wr(DLL, 0x34); wr(DLM, 0x12); wr(LCR, 0x1b);
    wr(SCR, 0x5a); wr(IER, 0x0f); wr(MCR, 0x1f);
    mr();
    ckv("IER 0000 0000", peek(IER), 0x00);
    ckv("IIR 0000 0001", peek(IIR), 0x01);
    ckv("LCR 0000 0000", peek(LCR), 0x00);
    ckv("MCR 0000 0000", peek(MCR), 0x00);
    ckv("LSR 0110 0000", peek(LSR), 0x60);
    ckv("MSR XXXX 0000, inputs high so 0000 0000", peek(MSR), 0x00);
    ckv("SCR cleared (MR clears all but RBR, THR, DLL, DLM)", peek(SCR), 0x00);
    ck("SOUT high", top->sout);
    ck("INTR low", !top->intr);
    ck("/DTR /RTS /OUT1 /OUT2 high", top->dtr_n && top->rts_n && top->out1_n && top->out2_n);
    ck("/TXRDY active: THR empty (p.6 mode 0)", !top->txrdy_n);
    ck("/RXRDY inactive: nothing received", top->rxrdy_n);
    wr(LCR, 0x80);
    ckv("DLL kept through MR", peek(DLL), 0x34);
    ckv("DLM kept through MR", peek(DLM), 0x12);
    wr(LCR, 0x00);
}

static void test_registers() {
    printf("registers (p.17-18 Tables 1-2)\n");
    mr();
    wr(IER, 0xff);
    ckv("IER bits 7..4 always 0", peek(IER), 0x0f);
    wr(IER, 0x00);
    wr(MCR, 0xff);
    ckv("MCR bits 7..5 always 0", peek(MCR), 0x1f);
    wr(MCR, 0x00);
    wr(LCR, 0x5b);
    ckv("LCR reads back", peek(LCR), 0x5b);
    wr(SCR, 0xa5);
    ckv("SCR reads back", peek(SCR), 0xa5);
    // DLAB moves addresses 0 and 1 to the divisor latches
    wr(IER, 0x05);
    wr(LCR, 0x80);
    wr(DLL, 0x11); wr(DLM, 0x22);
    ckv("DLAB=1: address 0 is DLL", peek(0), 0x11);
    ckv("DLAB=1: address 1 is DLM", peek(1), 0x22);
    wr(LCR, 0x03);
    ckv("DLAB=0: address 1 is IER again, untouched", peek(1), 0x05);
    wr(IER, 0x00);
    ckv("LCR untouched by the others", peek(LCR), 0x03);
    ckv("SCR untouched by the others", peek(SCR), 0xa5);
    // IIR and FCR share address 2
    wr(FCR, 0x01);
    ckv("FIFO mode: IIR bits 7,6 set (p.23)", peek(IIR), 0xc1);
    wr(FCR, 0x31);
    ckv("reserved FCR5..4 do not reach IIR5..4", peek(IIR), 0xc1);
    wr(FCR, 0x00);
    ckv("16450 mode: IIR bits 7,6 clear", peek(IIR), 0x01);
    ckv("writing FCR left LCR alone", peek(LCR), 0x03);
}

static void test_baud() {
    printf("baud generator (p.17 8.5.1, p.10 Figure 3)\n");
    mr();
    set_div(5);
    mark();
    xin(40);
    // the 16x enables, and /BAUDOUT, per XIN cycle
    int first = -1, n = 0;
    bool spacing_ok = true;
    for (size_t k = 0; k < lg.size(); k++) if (lg[k].baud) {
        if (first < 0) first = (int)k;
        else if ((int)(k - first) % 5 != 0) spacing_ok = false;
        n++;
    }
    ck("divisor 5: one 16x clock every 5 XIN cycles", spacing_ok && n == 8);
    // /BAUDOUT low for 2 XIN cycles of each 5 (tLW = 2 XIN, tHW = N-2)
    bool shape = true;
    for (int p = 0; p < 7; p++) {
        int lows = 0;
        for (int k = first + 1 + 5 * p; k < first + 6 + 5 * p; k++) lows += !lg[k].baudout_n;
        if (lows != 2) shape = false;
    }
    ck("divisor 5: /BAUDOUT low 2 XIN cycles, high 3", shape);
    // writing a latch reloads the counter at once: the next 16x clock is
    // N cycles later whatever the phase was
    xin(2);
    set_div(7);
    mark();
    xin(20);
    int b1 = -1, b2 = -1;
    for (size_t k = 0; k < lg.size(); k++) if (lg[k].baud) { if (b1 < 0) b1 = (int)k; else if (b2 < 0) b2 = (int)k; }
    ckv("divisor write reloads: first 16x clock on the 7th XIN cycle", b1, 6);
    ckv("then every 7", b2 - b1, 7);
    set_div(2);
    mark();
    xin(10);
    int lows = 0, bauds = 0;
    for (auto &t : lg) { lows += !t.baudout_n; bauds += t.baud; }
    ck("divisor 2: /BAUDOUT half low, half high", lows == 5 && bauds == 5);
    set_div(1);
    mark();
    xin(10);
    bauds = 0;
    for (auto &t : lg) bauds += t.baud;
    ckv("divisor 1: a 16x clock every XIN cycle", bauds, 10);
}

static void test_tx_formats() {
    printf("transmitter formats (p.20 LCR)\n");
    struct { uint8_t lcr; unsigned d; const char *w; } cs[] = {
        {0x03, 0x41, "8N1 0x41, LSB first"},
        {0x00, 0x15, "5N1"},
        {0x1e, 0x35, "7 bits, even parity, 2 stop bits"},
        {0x09, 0x2a, "6 bits, odd parity"},
        {0x0b, 0xc3, "8 bits, odd parity"},
        {0x1b, 0xc3, "8 bits, even parity"},
        {0x2b, 0x81, "stick parity, EPS 0: parity bit 1"},
        {0x3b, 0x81, "stick parity, EPS 1: parity bit 0"},
        {0x18, 0xf5, "5 bits even parity: upper THR bits not sent, not counted"},
        {0x06, 0x3a, "7 bits, 2 stop bits"},
    };
    for (auto &c : cs) {
        fresh(c.lcr);
        wr(THR, c.d);
        xin(40 + char_ticks(c.lcr));
        long ts = sout_fall();
        ck(c.w, sout_is(ts, c.d, fmt(c.lcr)));
    }
    // 1.5 stop bits with a 5-bit character: the next start bit follows
    // 24 clocks of stop (two characters back to back)
    fresh(0x04);
    wr(THR, 0x0a);
    xin(40);
    wr(THR, 0x13);
    xin(300);
    long t1 = sout_fall();
    long t2 = sout_fall(t1 + 16 * 6);
    ckv("5 bits, 1.5 stop: 24 clocks of stop between characters", t2 - t1, 16 * 6 + 24);
    ck("and the second character is right", sout_is(t2, 0x13, fmt(0x04)));
    // two stop bits with 8 bits: 32 clocks of stop
    fresh(0x07);
    wr(THR, 0x55);
    xin(40);
    wr(THR, 0xaa);
    xin(400);
    t1 = sout_fall();
    t2 = sout_fall(t1 + 16 * 9);
    ckv("8 bits, 2 stop: 32 clocks of stop between characters", t2 - t1, 16 * 9 + 32);
}

static void test_tx_timing() {
    printf("transmitter timing (p.10, AN-493 3.1)\n");
    // A write at each of 16 phases of the idle transmitter.
    long mn = 999, mx = -1, smn = 999, smx = -1;
    bool sti = true;
    int distinct[64] = {0};
    for (int ph = 0; ph < 16; ph++) {
        fresh();
        xin(ph);
        mark();
        wr(THR, 0x00);
        ckv("write clears THRE and TEMT (AN-493 3.1 item 2)", peek(LSR) & (THRE | TEMT), 0);
        xin(80);
        long ts = sout_fall();
        // delay counted in 16x clocks from the write to the start edge
        long d = ts + 1;
        long th = -1;
        for (size_t k = 0; k < lg.size(); k++) if (lg[k].lsr & THRE) { th = (long)k; break; }
        if (d < mn) mn = d;
        if (d > mx) mx = d;
        if (th + 1 < smn) smn = th + 1;
        if (th + 1 > smx) smx = th + 1;
        if (th - ts != 8) sti = false;
        if (d >= 0 && d < 64) distinct[d] = 1;
    }
    ckr("tIRS: start bit 8..24 BAUDOUT cycles after the write (min)", mn, 8, 24);
    ckr("tIRS: start bit 8..24 BAUDOUT cycles after the write (max)", mx, 8, 24);
    int nd = 0;
    for (int i = 0; i < 64; i++) nd += distinct[i];
    ckv("the start waits for the transmitter's own bit clock: 16 phases, 16 delays", nd, 16);
    ck("tSTI: THRE rises 8 BAUDOUT cycles after the start edge", sti);
    // tSI is 16..24 in the PC16550D and AN-493, 16..32 in the WD 16C450
    // sheet; the two cannot both hold with tIRS 8..24 and tSTI 8 (see
    // doc/ns16550.md), so this checks the bound all three share and the
    // WD's upper one.
    ckr("tSI: THRE 16.. BAUDOUT cycles after the write (min)", smn, 16, 32);
    ckr("tSI: THRE ..32 BAUDOUT cycles after the write (max)", smx, 16, 32);

    // TEMT two 16x clocks after the stop bit is sent (AN-493 3.1 item 4)
    fresh();
    wr(THR, 0x5a);
    xin(250);
    long ts = sout_fall();
    long end = ts + char_ticks(0x03);   // the clock that ends the stop bit
    ck("TEMT not yet 1 clock after the stop bit", !(lg[end + 1].lsr & TEMT));
    ck("TEMT 2 clocks after the stop bit", lg[end + 2].lsr & TEMT);
    ck("THRE through the character in 16450 mode (THR empty)", lg[ts + 100].lsr & THRE);
    ck("TEMT clear while the shift register sends", !(lg[ts + 100].lsr & TEMT));

    // 16450 back to back: a character written during the previous one
    // starts as its stop bit ends
    fresh();
    wr(THR, 0x11);
    xin(40);
    ck("THR empty again once the first character is in the shift register", peek(LSR) & THRE);
    wr(THR, 0x22);
    ckv("second write: THRE 0, TEMT 0", peek(LSR) & (THRE | TEMT), 0);
    xin(400);
    long a = sout_fall(), b = sout_fall(a + 150);
    ckv("second start bit right after the first stop bit", b - a, char_ticks(0x03));
    ck("second character intact", sout_is(b, 0x22, fmt(0x03)));
    // 16450 mode: writing THR again before it empties overwrites it
    fresh();
    wr(THR, 0x01);
    xin(40);
    wr(THR, 0x02);
    wr(THR, 0x03);
    xin(500);
    a = sout_fall(); b = sout_fall(a + 150);
    long c = sout_fall(b + 150);
    ck("16450: second THR write replaced the first waiting one", sout_is(b, 0x03, fmt(0x03)) && c < 0);
}

static void test_break_tx() {
    printf("break (p.20 LCR bit 6)\n");
    fresh();
    wr(LCR, 0x43);
    xin(2);
    ck("set break: SOUT low at once", !top->sout);
    wr(THR, 0xff);
    xin(250);
    bool low = true;
    for (auto &t : lg) if (t.sout) low = false;
    ck("SOUT held low through a character", low);
    ck("the transmitter still ran: TEMT set (a character timer)", peek(LSR) & TEMT);
    wr(LCR, 0x03);
    xin(1);
    ck("break off: SOUT marking", top->sout);
}

static void test_thre_int() {
    printf("THRE interrupt (p.21 Table 5, p.16)\n");
    fresh();
    wr(IER, 0x02);
    ck("enabling ETBEI with THR empty interrupts", top->intr);
    ckv("IIR = 02", peek(IIR), 0x02);
    ckv("reading IIR returns 02", rd(IIR), 0x02);
    ck("and that read clears it", !top->intr);
    ckv("IIR now 01", peek(IIR), 0x01);
    wr(THR, 0x33);
    xin(40);
    ck("THR moved to the shift register: interrupt again", top->intr);
    wr(THR, 0x44);
    ck("writing THR clears it", !top->intr);
    xin(200);
    ck("next transfer interrupts again", top->intr);
    wr(IER, 0x00);
    ck("IER1 off hides it", !top->intr);
    ckv("and IIR shows nothing", peek(IIR), 0x01);
}

static void test_rx_basic() {
    printf("receiver (p.20-21, p.12 Figure 6)\n");
    Fmt f = fmt(0x03);
    fresh();
    put_frame(0xa5, f);
    drain(4);
    ckv("8N1 0xA5 received: LSR DR, THRE, TEMT", peek(LSR), 0x61);
    ck("/RXRDY active with a character (mode 0)", !top->rxrdy_n);
    ckv("RBR", rd(RBR), 0xa5);
    ckv("reading RBR clears DR", peek(LSR) & DR, 0);
    ck("/RXRDY inactive again", top->rxrdy_n);

    // DR one RCLK after the stop sample in 16450 mode (p.9 tSINT)
    fresh();
    put_frame(0x3c, f);
    drain(4);
    long s = at_seen(stop_idx(0, f));
    ck("16450: no DR at the stop-bit sample", s >= 0 && !(lg[s].lsr & DR));
    ck("16450: DR one RCLK later (tSINT = 1)", s >= 0 && (lg[s + 1].lsr & DR));

    // RDA interrupt
    fresh();
    wr(IER, 0x01);
    put_frame(0x5a, f);
    drain();
    ck("received data interrupt", top->intr);
    ckv("IIR = 04", peek(IIR), 0x04);
    rd(RBR);
    ck("reading RBR clears it", !top->intr);

    // mid-bit sampling: each bit holds its value only on clock 8
    for (unsigned d : {0x96u, 0x69u, 0x01u}) {
        fresh();
        put_narrow(d, f);
        put_idle(32);
        drain();
        ck("only the mid-bit sample decides (start validated on clock 8)", (peek(LSR) & DR) && peek(RBR) == d);
    }
    // a false start: low for 8 clocks, high again at the mid-bit sample
    fresh();
    for (int i = 0; i < 8; i++) sin_q.push_back(0);
    put_idle(40);
    drain();
    ck("false start (high at mid-bit) is not a character", !(peek(LSR) & DR));
    put_frame(0x81, f);
    drain();
    ck("and a real one after it is received", (peek(LSR) & DR) && peek(RBR) == 0x81);

    // character lengths
    for (uint8_t l : {0x00, 0x01, 0x02}) {
        Fmt g = fmt(l);
        unsigned d = 0x15 & ((1u << g.nbits) - 1);
        fresh(l);
        put_frame(d | 0x0a, g);
        drain();
        unsigned want = (d | 0x0a) & ((1u << g.nbits) - 1);
        ckv("5/6/7-bit character", rd(RBR) & ((1u << g.nbits) - 1), want);
    }
    // a 5-bit receiver with 1.5 stop bits checks only the first
    fresh(0x04);
    {
        Fmt g = fmt(0x04);
        put_frame(0x11, g);
        // the half stop bit spaced: the receiver must not care
        for (int i = 0; i < 8; i++) sin_q[sin_q.size() - 1 - i] = 0;
        put_idle(32);
        drain();
        ckv("1.5 stop bits: only the first is checked", peek(LSR) & (DR | FE), DR);
    }
}

static void test_rx_errors() {
    printf("receive errors (p.21 LSR1..4, Table 5)\n");
    // parity: each mode, right and wrong
    struct { uint8_t lcr; const char *ok, *bad; } ps[] = {
        {0x0b, "odd parity right: no PE", "odd parity wrong: PE"},
        {0x1b, "even parity right: no PE", "even parity wrong: PE"},
        {0x2b, "stick 1 right: no PE", "stick 1 wrong: PE"},
        {0x3b, "stick 0 right: no PE", "stick 0 wrong: PE"},
    };
    for (auto &p : ps) {
        Fmt f = fmt(p.lcr);
        for (unsigned d : {0x00u, 0x37u}) {
            fresh(p.lcr);
            put_frame(d, f);
            drain();
            ckv(p.ok, peek(LSR) & (PE | FE | DR), DR);
            fresh(p.lcr);
            put_frame(d, f, !par_bit(d, f));
            drain();
            ckv(p.bad, peek(LSR) & (PE | FE | DR), PE | DR);
        }
    }
    // line status interrupt, and LSR read clears it
    Fmt f = fmt(0x1b);
    fresh(0x1b);
    wr(IER, 0x05);
    put_frame(0x12, f, !par_bit(0x12, f));
    drain();
    ckv("PE with ELSI: IIR = 06, above received data", peek(IIR), 0x06);
    ckv("LSR read shows PE", rd(LSR) & PE, PE);
    ckv("LSR read cleared PE", peek(LSR) & PE, 0);
    ckv("then IIR = 04", peek(IIR), 0x04);

    // framing error
    f = fmt(0x03);
    fresh();
    put_frame(0x7e, f, -1, 0);
    put_idle(40);
    drain();
    ckv("stop bit low: FE", peek(LSR) & (FE | DR | BI), FE | DR);
    ckv("the character is still delivered", rd(RBR), 0x7e);
    // resynchronisation: a character whose start bit arrives where the
    // previous one's stop bit should be (p.21 FE: the framing error is
    // assumed to be the next start bit)
    fresh();
    {
        auto b = bits(0x4c, f, -1, 0);
        for (size_t k = 0; k + 1 < b.size(); k++)
            for (int i = 0; i < b[k].second; i++) sin_q.push_back(b[k].first);
        // the "stop bit" is the start of the next character
        put_frame(0x2d, f);
        put_idle(40);
    }
    wr(FCR, 0x01);
    drain();
    ckv("FE on the first", rd(LSR) & (FE | BI), FE);
    ckv("first character", rd(RBR), 0x4c);
    ckv("resynchronised: the second is received", rd(RBR), 0x2d);
    ckv("without an error", peek(LSR) & (FE | DR | PE), 0);

    // break: SIN low for two character times
    fresh();
    wr(FCR, 0x01);
    wr(IER, 0x04);
    for (int i = 0; i < 2 * 160; i++) sin_q.push_back(0);
    put_idle(48);
    drain();
    uint8_t l = peek(LSR);
    ckv("break: BI, and FE (the stop bit was spacing)", l & (BI | FE | DR), BI | FE | DR);
    ck("line status interrupt", top->intr && peek(IIR) == 0xc6);
    ckv("one zero character", rd(RBR), 0x00);
    ckv("only one", peek(LSR) & DR, 0);
    rd(LSR);
    put_frame(0x9a, f);
    drain();
    ckv("the next character after the line marks", rd(RBR), 0x9a);
    ckv("is clean", peek(LSR) & (BI | FE | PE | OE), 0);
    // the receiver waits for the line to go high after a break
    fresh();
    for (int i = 0; i < 400; i++) sin_q.push_back(0);
    drain();
    rd(RBR);
    ckv("a long break loads only one character", peek(LSR) & DR, 0);

    // overrun in 16450 mode: the new character overwrites RBR
    fresh();
    put_frame(0x01, f);
    put_frame(0x02, f);
    drain();
    ckv("16450 overrun: OE", peek(LSR) & OE, OE);
    ck("with IER 0 nothing interrupts", !top->intr && peek(IIR) == 0x01);
    ckv("RBR holds the newer character", rd(RBR), 0x02);
    ckv("LSR read shows OE", rd(LSR) & OE, OE);
    ckv("and clears it", peek(LSR) & OE, 0);
}

static void test_fifo_rx() {
    printf("receive FIFO (p.16 8.4.1, p.21-22)\n");
    Fmt f = fmt(0x03);
    fresh();
    wr(FCR, 0x01);
    put_frame(0x3c, f);
    drain(6);
    long s = at_seen(stop_idx(0, f));
    ck("FIFO mode: no DR 2 RCLKs after the stop sample", s >= 0 && !(lg[s + 2].lsr & DR));
    ck("FIFO mode: DR 3 RCLKs after it (p.9 note 3)", s >= 0 && (lg[s + 3].lsr & DR));

    // 17 characters into 16 places
    fresh();
    wr(FCR, 0x01);
    for (int i = 0; i < 17; i++) put_frame(0x40 + i, f);
    drain();
    ckv("full FIFO plus one: OE (p.21 bit 1)", peek(LSR) & (OE | DR), OE | DR);
    bool order = true;
    for (int i = 0; i < 16; i++) if (rd(RBR) != 0x40 + i) order = false;
    ck("16 characters in order", order);
    ckv("the 17th was not stored", peek(LSR) & DR, 0);

    // trigger levels 1, 4, 8, 14 (p.22 FCR7..6)
    int lv[4] = {1, 4, 8, 14};
    for (int t = 0; t < 4; t++) {
        fresh();
        wr(FCR, 0x01 | (t << 6));
        wr(IER, 0x01);
        for (int i = 0; i < lv[t] - 1; i++) put_frame(i, f);
        drain(4);
        char w[96];
        snprintf(w, sizeof w, "trigger %d: no interrupt at %d", lv[t], lv[t] - 1);
        ck(w, !top->intr);
        put_frame(0x55, f);
        drain(4);
        snprintf(w, sizeof w, "trigger %d: IIR = C4 at %d", lv[t], lv[t]);
        ckv(w, peek(IIR), 0xc4);
        rd(RBR);
        snprintf(w, sizeof w, "trigger %d: cleared below the level", lv[t]);
        ck(w, !top->intr && peek(IIR) == 0xc1);
    }

    // character timeout: one character below the trigger level
    for (uint8_t lcr : {0x03, 0x00, 0x07, 0x1b}) {
        Fmt g = fmt(lcr);
        int ct = char_ticks(lcr);
        fresh(lcr);
        wr(FCR, 0x41);
        wr(IER, 0x01);
        put_frame(0x0f, g);
        put_idle(4 * ct + 40);
        drain();
        long st = at_seen(stop_idx(0, g));
        long ti = -1;
        for (size_t k = st; k < lg.size(); k++) if (lg[k].intr) { ti = (long)k; break; }
        char w[96];
        snprintf(w, sizeof w, "LCR %02x: timeout after 4 character times (+ 8 RCLK, p.9 note 3)", lcr);
        ckr(w, ti - st, 4 * ct, 4 * ct + 11);
        ckv("IIR = CC", peek(IIR), 0xcc);
        rd(RBR);
        ck("reading the character clears it", !top->intr);
    }
    // a CPU read restarts the timer
    fresh();
    wr(FCR, 0x41);
    wr(IER, 0x01);
    put_frame(0x01, f);
    put_frame(0x02, f);
    drain(3 * 160);
    ck("no timeout 3 character times after the last character", !top->intr);
    rd(RBR);
    xin(3 * 160);
    ck("a read restarts the timer: none 3 character times after it", !top->intr);
    xin(160 + 20);
    ckv("timeout 4 character times after the read", peek(IIR), 0xcc);

    // per-character errors (p.21: revealed when at the top of the FIFO)
    Fmt p = fmt(0x1b);
    fresh(0x1b);
    wr(FCR, 0x01);
    wr(IER, 0x04);
    put_frame(0x10, p);
    put_frame(0x20, p, !par_bit(0x20, p));
    put_frame(0x30, p);
    drain();
    uint8_t l = peek(LSR);
    ckv("errored character not at the top: PE 0, LSR7 1", l & (PE | ERRF), ERRF);
    ck("no line status interrupt yet", !top->intr);
    ckv("first", rd(RBR), 0x10);
    ckv("errored character at the top: PE", peek(LSR) & (PE | ERRF), PE | ERRF);
    ckv("line status interrupt", peek(IIR), 0xc6);
    rd(LSR);
    ckv("LSR read clears PE and, nothing errored below, LSR7", peek(LSR) & (PE | ERRF), 0);
    ckv("second", rd(RBR), 0x20);
    ckv("third, clean", peek(LSR) & PE, 0);
    // LSR7 survives an LSR read while another error is below the top
    fresh(0x1b);
    wr(FCR, 0x01);
    put_frame(0x01, p, !par_bit(0x01, p));
    put_frame(0x02, p, !par_bit(0x02, p));
    drain();
    ckv("two errored: PE and LSR7", rd(LSR) & (PE | ERRF), PE | ERRF);
    ckv("after the read LSR7 stays: the second is below", peek(LSR) & ERRF, ERRF);
    rd(RBR);
    ckv("second at the top: PE again", rd(LSR) & PE, PE);
    ckv("no errors left below: LSR7 clear", peek(LSR) & ERRF, 0);
    // LSR7 is 0 in 16450 mode
    fresh(0x1b);
    put_frame(0x01, p, !par_bit(0x01, p));
    drain();
    ckv("16450 mode: PE but no LSR7", peek(LSR) & (PE | ERRF), PE);

    // clearing
    fresh();
    wr(FCR, 0x01);
    put_frame(0x11, f);
    put_frame(0x22, f);
    drain();
    wr(FCR, 0x03);
    ckv("FCR1 clears the receive FIFO", peek(LSR) & DR, 0);
    put_frame(0x33, f);
    drain();
    ckv("and it works after", rd(RBR), 0x33);
    put_frame(0x44, f);
    drain();
    wr(FCR, 0x00);
    ckv("leaving FIFO mode clears it", peek(LSR) & DR, 0);
    put_frame(0x55, f);
    drain();
    wr(FCR, 0x02);
    ckv("FCR1 written with FCR0 = 0 is not programmed (p.22 bit 0)", peek(LSR) & DR, DR);
}

static void test_fifo_tx() {
    printf("transmit FIFO (p.16, p.22, AN-491)\n");
    Fmt f = fmt(0x03);
    fresh();
    wr(FCR, 0x01);
    for (int i = 0; i < 17; i++) wr(THR, 0x60 + i);
    ckv("16 written: THRE and TEMT clear", peek(LSR) & (THRE | TEMT), 0);
    xin(17 * 160 + 200);
    bool ok = true;
    long t = -1;
    for (int i = 0; i < 16; i++) {
        long ts = sout_fall(t < 0 ? 0 : t + 150);
        if (!sout_is(ts, 0x60 + i, f) || (t >= 0 && ts - t != 160)) ok = false;
        t = ts;
    }
    ck("16 characters out in order, back to back", ok);
    ck("the 17th write was refused (AN-491 p.2)", sout_fall(t + 150) < 0);
    // THRE stays clear until the FIFO is empty
    long thre_at = -1;
    for (size_t k = 0; k < lg.size(); k++) if (lg[k].lsr & THRE) { thre_at = (long)k; break; }
    long last = t;
    ckv("THRE rises as the last character leaves the FIFO", thre_at, last + 8);
    ck("TEMT after the last stop bit", peek(LSR) & TEMT);

    fresh();
    wr(FCR, 0x01);
    wr(THR, 0x77);
    wr(FCR, 0x05);
    ckv("FCR2 clears the transmit FIFO: THRE", peek(LSR) & THRE, THRE);

    // the transmitter interrupt delay (p.16 item 2, AN-491 p.2): one byte
    // at a time, THRE is held back one character time less a stop bit
    fresh();
    wr(FCR, 0x01);
    wr(THR, 0x12);
    xin(250);
    long ts = sout_fall();
    int ct = char_ticks(0x03);
    ck("one byte in FIFO mode: THRE not at start + 8", !(lg[ts + 8].lsr & THRE));
    ck("not one clock before start + 8 + (char - stop bit)", !(lg[ts + 8 + ct - 16 - 1].lsr & THRE));
    ck("THRE at start + 8 + (char - stop bit)", lg[ts + 8 + ct - 16].lsr & THRE);
    // two bytes at once: no delay when the FIFO empties after that
    fresh();
    wr(FCR, 0x01);
    wr(THR, 0x12);
    wr(THR, 0x34);
    xin(500);
    long a = sout_fall(), b = sout_fall(a + 150);
    ck("two bytes at once: THRE as the second leaves the FIFO", (lg[b + 8].lsr & THRE) && !(lg[b + 7].lsr & THRE));
    // the first transmitter interrupt after changing FCR0 is immediate
    fresh();
    wr(IER, 0x02);
    rd(IIR);
    ck("THRE interrupt acknowledged", !top->intr);
    wr(FCR, 0x01);
    ck("changing FCR0: transmitter interrupt at once", top->intr);
    ckv("IIR = C2", peek(IIR), 0xc2);
}

static void test_dma() {
    printf("DMA pins (p.6 RXRDY/TXRDY, Figures 11-14)\n");
    Fmt f = fmt(0x03);
    fresh();
    wr(FCR, 0x01);
    ck("mode 0: /TXRDY active, FIFO empty", !top->txrdy_n);
    wr(THR, 0x01);
    ck("mode 0: /TXRDY inactive after one byte", top->txrdy_n);
    put_frame(0x01, f);
    drain();
    ck("mode 0: /RXRDY active with one character", !top->rxrdy_n);
    rd(RBR);
    ck("mode 0: /RXRDY inactive when empty", top->rxrdy_n);

    fresh();
    wr(FCR, 0x49);   // FIFO, DMA mode 1, trigger 4
    ck("mode 1: /TXRDY active, FIFO empty", !top->txrdy_n);
    for (int i = 0; i < 15; i++) wr(THR, i);
    ck("mode 1: /TXRDY still active at 15", !top->txrdy_n);
    wr(THR, 15);
    ck("mode 1: /TXRDY inactive when full", top->txrdy_n);
    xin(40);
    ck("mode 1: stays inactive when one has left (until empty, p.6)", top->txrdy_n);
    xin(16 * 160 + 40);
    ck("mode 1: active again when empty", !top->txrdy_n);

    fresh();
    wr(FCR, 0x49);
    put_frame(0x01, f);
    drain();
    ck("mode 1: /RXRDY inactive below the trigger", top->rxrdy_n);
    for (int i = 0; i < 3; i++) put_frame(0x02 + i, f);
    drain();
    ck("mode 1: /RXRDY active at the trigger level", !top->rxrdy_n);
    rd(RBR); rd(RBR); rd(RBR);
    ck("mode 1: stays active below it, until empty", !top->rxrdy_n);
    rd(RBR);
    ck("mode 1: inactive when empty", top->rxrdy_n);
    put_frame(0x05, f);
    drain(4 * 160 + 20);
    ck("mode 1: active on a timeout", !top->rxrdy_n);
    // leaving FIFO mode returns the pins to mode 0
    wr(FCR, 0x00);
    wr(THR, 0x01);
    xin(1);
    ck("16450 mode: mode 0 again (/TXRDY follows THR)", top->txrdy_n);
}

static void test_modem() {
    printf("modem control and status (p.23-24)\n");
    fresh();
    struct { int *pin; uint8_t bit, delta; const char *w; } in[] = {
        {&cts_n, 0x10, 0x01, "CTS"}, {&dsr_n, 0x20, 0x02, "DSR"}, {&dcd_n, 0x80, 0x08, "DCD"},
    };
    for (auto &p : in) {
        rd(MSR);
        *p.pin = 0;
        xin(1);
        char w[80];
        snprintf(w, sizeof w, "%s low: MSR bit set (complement) and its delta", p.w);
        ckv(w, peek(MSR), p.bit | p.delta);
        rd(MSR);
        snprintf(w, sizeof w, "%s: reading MSR clears the delta", p.w);
        ckv(w, peek(MSR), p.bit);
        *p.pin = 1;
        xin(1);
        snprintf(w, sizeof w, "%s high again: delta on that edge too", p.w);
        ckv(w, peek(MSR), p.delta);
        rd(MSR);
    }
    ri_n = 0;
    xin(1);
    ckv("RI low: MSR6, no TERI (trailing edge only)", peek(MSR), 0x40);
    rd(MSR);
    ri_n = 1;
    xin(1);
    ckv("RI low to high: TERI", peek(MSR), 0x04);
    rd(MSR);
    wr(IER, 0x08);
    cts_n = 0;
    xin(1);
    ck("modem status interrupt", top->intr);
    ckv("IIR = 00", peek(IIR), 0x00);
    rd(MSR);
    ck("reading MSR clears it", !top->intr);
    cts_n = 1;
    xin(1);
    rd(MSR);
    wr(IER, 0x00);

    // outputs: an MCR bit set drives the pin low
    struct { uint8_t m; const char *w; } outs[] = {
        {0x01, "MCR0 drives /DTR low"}, {0x02, "MCR1 drives /RTS low"},
        {0x04, "MCR2 drives /OUT1 low"}, {0x08, "MCR3 drives /OUT2 low"},
    };
    for (auto &o : outs) {
        wr(MCR, o.m);
        unsigned pins = (!top->dtr_n) | (!top->rts_n) << 1 | (!top->out1_n) << 2 | (!top->out2_n) << 3;
        ckv(o.w, pins, o.m);
    }
    wr(MCR, 0x00);

    // loopback
    fresh();
    rd(MSR);
    wr(MCR, 0x1f);
    ck("loopback: modem outputs held inactive", top->dtr_n && top->rts_n && top->out1_n && top->out2_n);
    ck("loopback: SOUT marking", top->sout);
    struct { uint8_t m, msr; const char *w; } lb[] = {
        {0x12, 0x10, "loopback: RTS to CTS"}, {0x11, 0x20, "loopback: DTR to DSR"},
        {0x14, 0x40, "loopback: OUT1 to RI"}, {0x18, 0x80, "loopback: OUT2 to DCD"},
    };
    for (auto &l : lb) {
        wr(MCR, l.m);
        xin(1);
        ckv(l.w, peek(MSR) & 0xf0, l.msr);
    }
    wr(MCR, 0x1a);
    xin(1);
    ckv("loopback MCR 1A: MSR high nibble 9 (CTS and DCD)", peek(MSR) & 0xf0, 0x90);
    rd(MSR);
    wr(MCR, 0x18);
    xin(1);
    ckv("loopback: an MCR change sets the delta", peek(MSR) & 0x0f, 0x01);
    rd(MSR);
    cts_n = 0; dsr_n = 0;
    xin(2);
    ckv("loopback: the input pins are disconnected", peek(MSR), 0x80);
    cts_n = 1; dsr_n = 1;
    xin(2);
    rd(MSR);
    // the transmitter is looped back to the receiver; SIN is ignored
    sin_idle = 0;
    wr(THR, 0xc5);
    xin(250);
    ck("loopback: SOUT stayed marking", [] { for (auto &t : lg) if (!t.sout) return false; return true; }());
    ckv("loopback: the character came back", peek(LSR) & (DR | BI | FE), DR);
    ckv("loopback: RBR", rd(RBR), 0xc5);
    sin_idle = 1;
    wr(MCR, 0x00);
    xin(1);
    ck("loopback off: outputs follow MCR again", top->dtr_n && top->rts_n);
}

static void test_priority() {
    printf("interrupt priority (p.21 Table 5)\n");
    Fmt f = fmt(0x03);
    fresh();
    put_frame(0x01, f);
    put_frame(0x02, f);
    drain();
    cts_n = 0;
    xin(1);
    wr(IER, 0x0f);
    ckv("all four pending: line status first", peek(IIR), 0x06);
    rd(LSR);
    ckv("then received data", peek(IIR), 0x04);
    rd(RBR);
    ckv("then THRE", peek(IIR), 0x02);
    ckv("reading IIR when it reports THRE", rd(IIR), 0x02);
    ckv("then modem status", peek(IIR), 0x00);
    rd(MSR);
    ckv("then none", peek(IIR), 0x01);
    ck("INTR low", !top->intr);
    // reading IIR while it reports something else leaves THRE pending
    fresh();
    wr(IER, 0x03);
    ckv("THRE pending", peek(IIR), 0x02);
    put_frame(0x42, f);
    drain();
    ckv("an IIR read reporting received data", rd(IIR), 0x04);
    rd(RBR);
    ckv("left THRE pending", peek(IIR), 0x02);
}

static void test_rclk() {
    printf("receiver clock input (p.5 RCLK)\n");
    Fmt f = fmt(0x03);
    fresh();
    rclk_div = 3;   // RCLK = XIN / 3, the transmitter on BAUDOUT = XIN
    put_frame(0xb4, f);
    drain();
    ckv("RCLK is the receiver's clock: a character at its rate", rd(RBR), 0xb4);
    rclk_div = 0;
}

static void test_mr_activity() {
    printf("MR mid-character (p.19 Table 3)\n");
    fresh();
    wr(IER, 0x02);
    wr(THR, 0x00);
    xin(40);
    ck("sending a zero", !top->sout);
    top->rst = 1;
    clk1(false, false);
    ck("MR: SOUT high at once", top->sout);
    ck("MR: INTR low", !top->intr);
    top->rst = 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vns16550;
    top->rst = 1;
    top->rclk_baud = 1;
    for (int i = 0; i < 4; i++) clk1(false, false);
    top->rst = 0;

    test_reset();
    test_registers();
    test_baud();
    test_tx_formats();
    test_tx_timing();
    test_break_tx();
    test_thre_int();
    test_rx_basic();
    test_rx_errors();
    test_fifo_rx();
    test_fifo_tx();
    test_dma();
    test_modem();
    test_priority();
    test_rclk();
    test_mr_activity();

    printf("tb_ns16550: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
