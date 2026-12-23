// tb_scn2681.cpp - the SCN2681 core, checked against the data sheet.
//
//     make check-scn2681
//
// Every expectation is derived from the SCN2681 product specification in
// Signetics' 1986 Microprocessor data manual ("p." below is the book's
// page, 2-189 to 2-207) and written out where it is used. None was
// obtained by running the core.
//
// Time. One X1 period is four core clocks: three with no enable, so that a
// new pin level is through the core's synchronisers, then one with
// `x1_en`. All times below are in X1 periods (3.6864 MHz). Pins driven
// from queues take one level per X1 period: the level the core sees on its
// k-th X1 after the queue is loaded is q[k]. TxD and the OP pins are
// logged after every X1: lg[k] is the level after the k-th X1 since mark().
// A register access is one core clock with `stb` and no X1, so it takes
// no X1 time.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vscn2681.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vscn2681 *top;
static int fails, checks;
static uint64_t now;   // X1 periods since start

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

// ---- registers (Table 1, p. 2-195) ------------------------------------------

enum { MRA = 0, SRA = 1, CSRA = 1, CRA = 2, RHRA = 3, THRA = 3, IPCR = 4, ACR = 4,
       ISR = 5, IMR = 5, CTU = 6, CTUR = 6, CTL = 7, CTLR = 7, MRB = 8, SRB = 9,
       CSRB = 9, CRB = 0xa, RHRB = 0xb, THRB = 0xb, IPR = 0xd, OPCR = 0xd,
       START = 0xe, SETOP = 0xe, STOP = 0xf, RSTOP = 0xf };
// SR bits (Table 2, p. 2-196)
enum { RXRDY = 1, FFULL = 2, TXRDY = 4, TXEMT = 8, OE = 16, PE = 32, FE = 64, RB = 128 };
// CR (p. 2-198, p. 2-199)
enum { RXEN = 1, RXDIS = 2, TXEN = 4, TXDIS = 8, C_PTR = 0x10, C_RXRST = 0x20,
       C_TXRST = 0x30, C_ERR = 0x40, C_DBRK = 0x50, C_SBRK = 0x60, C_EBRK = 0x70 };
// BRG 16X clock divisors of X1 from Table 3 (p. 2-201): the 16X clock in
// kHz into 3686.4 kHz.
static const int div_set1[13] = {4608, 2096, 1712, 1152, 768, 384, 192, 220, 96, 48, 32, 24, 6};
static const int div_set2[13] = {3072, 2096, 1712, 1536, 768, 384, 192, 115, 96, 48, 128, 24, 12};

// ---- the world outside the chip ------------------------------------------------

static std::vector<uint8_t> rqa, rqb, ipq;   // queued levels, one per X1
static size_t rqa_n, rqb_n, ipq_n;
static uint8_t ip_idle = 0x7f;                 // IP6..IP0 when the queue is empty
static std::vector<uint8_t> lga, lgb, lgop;    // TxDA, TxDB, OP7..0 after each X1
static std::vector<uint8_t> lgint;             // INTRN pulled, after each X1

static void clk1(bool x1 = false) {
    top->x1_en = x1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->x1_en = 0;
    top->stb = 0;
    top->cs = 0;
    top->eval();
}

static void x1(uint64_t n = 1) {
    for (uint64_t i = 0; i < n; i++) {
        top->rxda = rqa_n < rqa.size() ? rqa[rqa_n++] : 1;
        top->rxdb = rqb_n < rqb.size() ? rqb[rqb_n++] : 1;
        top->ip = ipq_n < ipq.size() ? ipq[ipq_n++] : ip_idle;
        for (int k = 0; k < 3; k++) clk1();
        clk1(true);
        now++;
        lga.push_back(top->txda);
        lgb.push_back(top->txdb);
        lgop.push_back(top->op);
        lgint.push_back(top->intr_pull);
    }
}
static void mark() { lga.clear(); lgb.clear(); lgop.clear(); lgint.clear(); }
static void settle() { for (int k = 0; k < 3; k++) clk1(); }

static void wr(int a, uint8_t v) {
    top->cs = 1; top->rw = 0; top->addr = a; top->din = v; top->stb = 1;
    clk1();
}
static uint8_t rd(int a) {
    top->cs = 1; top->rw = 1; top->addr = a; top->eval();
    uint8_t v = top->dout;
    top->stb = 1;
    clk1();
    return v;
}
// what a read would return, with no side effect (no strobe)
static uint8_t peek(int a) {
    top->cs = 1; top->rw = 1; top->addr = a; top->eval();
    uint8_t v = top->dout;
    top->cs = 0; top->eval();
    return v;
}

static void hw_reset() {
    top->rst = 1;
    for (int k = 0; k < 4; k++) clk1();
    top->rst = 0;
    clk1();
    rqa.clear(); rqb.clear(); ipq.clear(); rqa_n = rqb_n = ipq_n = 0;
    ip_idle = 0x7f;
    top->rxda = 1; top->rxdb = 1; top->ip = ip_idle;
    settle();
}

// ---- the frame the data sheet defines (pp. 2-193, 2-194, 2-197) ------------------
//
// Start bit (0), the data bits LSB first, the parity (or A/D) bit if any,
// then the stop bits (1). MR1: [1:0] bits per char 5..8, [4:3] 00 with
// parity / 01 force parity / 10 none / 11 multidrop, [2] even(0)/odd(1),
// the forced value, or the A/D bit. Even parity: the number of ones in
// data and parity together is even.
static int nbits(uint8_t mr1) { return 5 + (mr1 & 3); }
static int has_par(uint8_t mr1) { return ((mr1 >> 3) & 3) != 2; }
static int par_bit(uint8_t mr1, uint8_t v) {
    int pm = (mr1 >> 3) & 3, t = (mr1 >> 2) & 1;
    if (pm != 0) return t;                        // forced, or the A/D bit
    int ones = 0;
    for (int i = 0; i < nbits(mr1); i++) ones += (v >> i) & 1;
    return t ? !(ones & 1) : (ones & 1);
}
// stop length in sixteenths of a bit (MR2[3:0], Table 2 p. 2-196, p. 2-198)
static int stop16(uint8_t mr1, uint8_t mr2) {
    int c = mr2 & 15;
    int s = c < 8 ? 9 + c : 17 + c;   // 0.563 .. 1.000, 1.563 .. 2.000
    if (c < 8 && nbits(mr1) == 5) s += 8;   // "Add 0.5 ... for 5 bits/char"
    return s;
}
// levels of one character at `tb` X1 per bit; the stop bits last stop_x1
static std::vector<uint8_t> frame(uint8_t mr1, uint8_t v, int tb, int stop_x1,
                                  bool bad_par = false, bool bad_stop = false) {
    std::vector<uint8_t> b;
    auto put = [&](int lvl, int n) { for (int i = 0; i < n; i++) b.push_back(lvl); };
    put(0, tb);
    for (int i = 0; i < nbits(mr1); i++) put((v >> i) & 1, tb);
    if (has_par(mr1)) put(bad_par ? !par_bit(mr1, v) : par_bit(mr1, v), tb);
    put(bad_stop ? 0 : 1, stop_x1);
    return b;
}
static void qa(const std::vector<uint8_t> &f) { rqa.insert(rqa.end(), f.begin(), f.end()); }
static void qb(const std::vector<uint8_t> &f) { rqb.insert(rqb.end(), f.begin(), f.end()); }
static void qa_idle(int n) { for (int i = 0; i < n; i++) rqa.push_back(1); }

// first index >= from where the log has `lvl`, or -1
static long find(const std::vector<uint8_t> &lg, size_t from, int lvl) {
    for (size_t i = from; i < lg.size(); i++) if (lg[i] == lvl) return (long)i;
    return -1;
}
// does the log from index t0 match `want` exactly
static bool match_at(const std::vector<uint8_t> &lg, long t0, const std::vector<uint8_t> &want) {
    if (t0 < 0 || (size_t)t0 + want.size() > lg.size()) return false;
    for (size_t i = 0; i < want.size(); i++) if (lg[t0 + i] != want[i]) return false;
    return true;
}

// channel A set up: MR1, MR2, CSR, enable both
static void setup_a(uint8_t mr1, uint8_t mr2, uint8_t csr, uint8_t cr = RXEN | TXEN) {
    wr(CRA, C_RXRST); wr(CRA, C_TXRST); wr(CRA, C_ERR); wr(CRA, C_PTR);
    wr(MRA, mr1); wr(MRA, mr2);
    wr(CSRA, csr);
    wr(CRA, cr);
}
static void setup_b(uint8_t mr1, uint8_t mr2, uint8_t csr, uint8_t cr = RXEN | TXEN) {
    wr(CRB, C_RXRST); wr(CRB, C_TXRST); wr(CRB, C_ERR); wr(CRB, C_PTR);
    wr(MRB, mr1); wr(MRB, mr2);
    wr(CSRB, csr);
    wr(CRB, cr);
}

// ---- tests -----------------------------------------------------------------------

static void test_reset() {
    printf("RESET (p. 2-190, p. 2-195, p. 2-200)\n");
    hw_reset();
    // give everything state first, then reset over it
    wr(ACR, 0x00); wr(IMR, 0xff); wr(OPCR, 0xff); wr(SETOP, 0xff);
    setup_a(0x13, 0x07, 0xbb); setup_b(0x13, 0x07, 0xbb);
    x1(10);
    ck("before RESET: something is interrupting", top->intr_pull == 1);
    hw_reset();
    // "A high level clears internal registers (SRA, SRB, IMR, ISR, OPR,
    // OPCR), puts OP0-OP7 in the high state ... channels A and B in the
    // inactive state, with the TxDA and TxDB outputs in the mark (high)"
    ckv("SRA cleared", peek(SRA), 0x00);
    ckv("SRB cleared", peek(SRB), 0x00);
    ckv("ISR cleared", peek(ISR), 0x00);
    ck("IMR cleared: INTRN released", top->intr_pull == 0);
    ckv("OP7..OP0 high (OPR and OPCR cleared)", top->op, 0xff);
    ckv("... and driven, not open drain (OPCR cleared)", top->op_od, 0x00);
    ck("TxDA marking", top->txda == 1);
    ck("TxDB marking", top->txdb == 1);
    x1(2000);
    ckv("channels inactive: SRA still 0 with TxD idle", peek(SRA), 0x00);
    ck("TxDA still marking", find(lga, 0, 0) < 0);
    // "The pointer is set to MR1x by RESET" (p. 2-195): write one value
    // through the pointer and read it back from MR1 after a reset
    wr(MRA, 0x5a);                        // -> MR1A, pointer to MR2A
    wr(MRA, 0x21);                        // -> MR2A
    wr(MRB, 0x6b);                        // -> MR1B
    hw_reset();
    // RESET clears MR1/MR2 in this model (unverified), so the check is the
    // pointer: a write goes to MR1, and the next one to MR2
    wr(MRA, 0x44); wr(MRA, 0x07);
    wr(CRA, C_PTR);
    ckv("after RESET the first MR access was MR1A", rd(MRA), 0x44);
}

static void test_mr_pointer() {
    printf("MR pointer (p. 2-195, p. 2-197, p. 2-198)\n");
    hw_reset();
    wr(MRA, 0x13);                         // MR1A
    wr(MRA, 0x0f);                         // MR2A
    ckv("pointer stays at MR2A: read MR2A", rd(MRA), 0x0f);
    ckv("... and again", rd(MRA), 0x0f);
    wr(CRA, C_PTR);                        // 'reset MR pointer'
    ckv("reset pointer: read MR1A", rd(MRA), 0x13);
    ckv("a READ of MR1A moved the pointer to MR2A", rd(MRA), 0x0f);
    wr(MRA, 0x2c);                         // MR2A
    wr(CRA, C_PTR);
    ckv("MR1A kept", rd(MRA), 0x13);
    ckv("MR2A rewritten", rd(MRA), 0x2c);
    // channel B has its own pointer and registers
    wr(MRB, 0x91); wr(MRB, 0x37);
    wr(CRB, C_PTR);
    ckv("MR1B", rd(MRB), 0x91);
    ckv("MR2B", rd(MRB), 0x37);
    wr(CRA, C_PTR);
    ckv("channel A unaffected by B: MR1A", rd(MRA), 0x13);
    // a pointer command with other bits: enable transmitter too
    wr(CRB, C_PTR | TXEN);
    ckv("reset pointer combined with enable Tx: MR1B", rd(MRB), 0x91);
    ck("... and the transmitter was enabled (TxRDY)", peek(SRB) & TXRDY);
}

// transmit `v` and then ~v back to back on channel A in format (mr1, mr2)
// at N X1 per 16X clock, and check the whole waveform from the first start
// bit's falling edge: every bit time, and the stop length as the gap to
// the second start bit
static void tx_wave(const char *what, uint8_t mr1, uint8_t mr2, uint8_t csr, int N,
                    uint8_t v) {
    setup_a(mr1, mr2, csr, TXEN);
    x1(3);
    mark();
    wr(THRA, v);
    int tb = 16 * N;
    int st = stop16(mr1, mr2) * N;
    int len = tb * (1 + nbits(mr1) + has_par(mr1)) + st;
    x1(tb + tb / 2);                      // the first is in the shift register
    wr(THRA, (uint8_t)~v);
    x1(2 * len + 2 * tb);
    long t0 = find(lga, 0, 0);
    char w[160];
    snprintf(w, sizeof w, "%s: start bit within one bit time of the write", what);
    ck(w, t0 >= 0 && t0 <= tb);
    std::vector<uint8_t> want = frame(mr1, v, tb, st);
    std::vector<uint8_t> f2 = frame(mr1, (uint8_t)~v, tb, st);
    want.insert(want.end(), f2.begin(), f2.end());
    for (int i = 0; i < 2 * tb; i++) want.push_back(1);
    snprintf(w, sizeof w, "%s: every bit time and level of %02x, %02x, stop %d/16",
             what, v, (uint8_t)~v, stop16(mr1, mr2));
    ck(w, match_at(lga, t0, want));
}

static void test_tx_rates() {
    printf("transmitter bit times at every BRG rate (p. 2-198, Table 3 p. 2-201)\n");
    hw_reset();
    // 8 bits, no parity, one stop bit: MR1 = 0x13, MR2 = 0x07
    for (int set = 0; set < 2; set++) {
        wr(ACR, set ? 0x80 : 0x00);
        for (int code = 0; code < 13; code++) {
            int N = set ? div_set2[code] : div_set1[code];
            setup_a(0x13, 0x07, (uint8_t)(0x00 | code), TXEN);
            x1(3);
            mark();
            wr(THRA, 0xfe);                  // start, then D0 = 0, then ones
            x1(16 * N * 3 + 16);
            long t0 = find(lga, 0, 0);
            long t1 = t0 >= 0 ? find(lga, t0, 1) : -1;
            char w[120];
            snprintf(w, sizeof w, "set %d code %x: start + D0 = 2 bits = %d X1", set + 1, code,
                     2 * 16 * N);
            ck(w, t0 >= 0 && t1 - t0 == 2 * 16 * N);
        }
    }
    wr(ACR, 0x00);
}

static void test_tx_formats() {
    printf("transmitter character formats (p. 2-194, p. 2-196..2-198)\n");
    hw_reset();
    wr(ACR, 0x00);
    // 9600 baud: CSR code B, 16X clock X1 / 24
    tx_wave("8N1", 0x13, 0x07, 0xbb, 24, 0xa5);
    tx_wave("5 bits even parity, 1.063 stop", 0x00, 0x00, 0xbb, 24, 0x13);
    tx_wave("6 bits odd parity, 0.563 stop", 0x05, 0x00, 0xbb, 24, 0x2a);
    tx_wave("7 bits even, 0.750 stop", 0x02, 0x03, 0xbb, 24, 0x5b);
    tx_wave("7 bits odd, 2 stop", 0x06, 0x0f, 0xbb, 24, 0x41);
    tx_wave("8 bits force parity 1, 1.563 stop", 0x0f, 0x08, 0xbb, 24, 0x01);
    tx_wave("8 bits force parity 0, 1.813 stop", 0x0b, 0x0c, 0xbb, 24, 0x01);
    tx_wave("5 bits no parity, 1.5 stop (code 7 + 0.5)", 0x10, 0x07, 0xbb, 24, 0x1f);
    tx_wave("multidrop, A/D = 1 (address)", 0x1f, 0x07, 0xbb, 24, 0x3c);
    tx_wave("multidrop, A/D = 0 (data)", 0x1b, 0x07, 0xbb, 24, 0x3c);
    tx_wave("38.4K, 8 bits even", 0x03, 0x07, 0xcc, 6, 0x81);

    // back to back: "one full character time of buffering"; the next
    // start bit follows the stop bits with no gap (0.563 stop, 6 bits)
    setup_a(0x15, 0x00, 0xbb, TXEN);
    x1(3);
    mark();
    wr(THRA, 0x15);
    x1(384 + 30);                         // the transfer waits for a bit boundary
    ck("THR moved to the shift register: TxRDY again", peek(SRA) & TXRDY);
    ck("... TxEMT clear while sending", !(peek(SRA) & TXEMT));
    wr(THRA, 0x2a);
    ck("second character in THR: TxRDY clear", !(peek(SRA) & TXRDY));
    x1(24 * 16 * 25);
    long t0 = find(lga, 0, 0);
    std::vector<uint8_t> want = frame(0x15, 0x15, 384, 9 * 24);
    std::vector<uint8_t> f2 = frame(0x15, 0x2a, 384, 9 * 24);
    want.insert(want.end(), f2.begin(), f2.end());
    for (int i = 0; i < 400; i++) want.push_back(1);
    ck("two characters back to back, second start right after a 9/16 stop", match_at(lga, t0, want));
    ckv("both gone: TxRDY and TxEMT", peek(SRA) & (TXRDY | TXEMT), TXRDY | TXEMT);
}

static void test_tx_status_and_enable() {
    printf("TxRDY, TxEMT, enable and disable (p. 2-193, p. 2-194, p. 2-199)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xbb, 0);
    ckv("disabled: TxRDY and TxEMT clear", peek(SRA) & (TXRDY | TXEMT), 0);
    mark();
    wr(THRA, 0x55);                      // "cannot be loaded ... while disabled"
    wr(CRA, TXEN);
    ck("enabled: TxRDY set (\"set when the transmitter is first enabled\")", peek(SRA) & TXRDY);
    x1(384 * 12);
    ck("the character written while disabled was not sent", find(lga, 0, 0) < 0);
    ck("idle and enabled: TxEMT set", peek(SRA) & TXEMT);
    mark();
    wr(THRA, 0xc3);
    ck("THR loaded: TxEMT reset", !(peek(SRA) & TXEMT));
    x1(384 + 40);
    wr(THRA, 0x3c);
    x1(100);
    wr(CRA, TXDIS);                      // with one sending and one in THR
    ckv("disable: TxRDY and TxEMT reset at once", peek(SRA) & (TXRDY | TXEMT), 0);
    wr(THRA, 0x99);                      // ignored: disabled
    x1(384 * 25);
    long t0 = find(lga, 0, 0);
    std::vector<uint8_t> want = frame(0x13, 0xc3, 384, 384);
    std::vector<uint8_t> f2 = frame(0x13, 0x3c, 384, 384);
    want.insert(want.end(), f2.begin(), f2.end());
    for (int i = 0; i < 384 * 3; i++) want.push_back(1);
    ck("disabled mid-character: that one and the one in THR are completed, then mark",
       match_at(lga, t0, want));
    ckv("disabled: still no TxRDY/TxEMT", peek(SRA) & (TXRDY | TXEMT), 0);
}

static void test_tx_cmds() {
    printf("transmitter commands: reset, break (p. 2-198, p. 2-199)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xbb, TXEN);
    x1(5);
    mark();
    wr(THRA, 0x00);
    x1(384 * 3);
    wr(THRA, 0xff);
    wr(CRA, C_TXRST);                    // "operation ceases immediately"
    ck("reset transmitter: TxD high at once", top->txda == 1);
    ckv("... TxRDY, TxEMT clear (disabled)", peek(SRA) & (TXRDY | TXEMT), 0);
    x1(384 * 12);
    ck("... and nothing more is sent, THR discarded", find(lga, 384 * 3 + 2, 0) < 0);
    wr(CRA, TXEN);
    ck("re-enabled: TxRDY", peek(SRA) & TXRDY);

    // start break while idle: low within two bit times, held
    mark();
    wr(CRA, C_SBRK);
    x1(384 * 2);
    ck("start break, idle: TxD low within two bit times", find(lga, 0, 0) >= 0);
    long b0 = find(lga, 0, 0);
    x1(384 * 10);
    ck("... and held low", find(lga, b0, 1) < 0);
    // a character written during the break waits for stop break
    wr(THRA, 0x0f);
    x1(384 * 4);
    ck("a character written during the break is not sent", find(lga, b0, 1) < 0);
    mark();
    wr(CRA, C_EBRK);
    x1(384 * 2);
    long h = find(lga, 0, 1);
    ck("stop break: TxD high within two bit times", h >= 0 && h <= 384 * 2);
    x1(384 * 12);
    long s = find(lga, h, 0);
    // "TXDA will remain high for one bit time before the next character"
    ck("... high for one bit time, then the waiting character", s - h >= 384);
    ck("... which is that character", match_at(lga, s, frame(0x13, 0x0f, 384, 384)));

    // start break while a character is going: it waits until it is sent
    mark();
    wr(THRA, 0x01);
    x1(384 + 20);
    wr(CRA, C_SBRK);
    x1(384 * 12);
    long c0 = find(lga, 0, 0);
    std::vector<uint8_t> want = frame(0x13, 0x01, 384, 384);
    ck("break during a character: the character completes first", match_at(lga, c0, want));
    ck("... then the line breaks", find(lga, c0 + want.size(), 0) >= 0);
    wr(CRA, C_EBRK);
    x1(384 * 3);
    // "If a character is in the THR, the start of the break will be
    // delayed until that character ... transmitted"
    mark();
    wr(THRA, 0x01);
    x1(384 + 20);
    wr(THRA, 0x80);                      // waits in THR
    wr(CRA, C_SBRK);
    x1(384 * 23);
    c0 = find(lga, 0, 0);
    want = frame(0x13, 0x01, 384, 384);
    std::vector<uint8_t> f2 = frame(0x13, 0x80, 384, 384);
    want.insert(want.end(), f2.begin(), f2.end());
    ck("break with a character in THR: both characters go first", match_at(lga, c0, want));
    ck("... then the break", lga.back() == 0);
    wr(CRA, C_EBRK);
    x1(384 * 3);
    // idle, a character written and a break asked for together: the
    // character still goes first
    mark();
    wr(THRA, 0x01);
    wr(CRA, C_SBRK);
    x1(384 * 13);
    c0 = find(lga, 0, 0);
    ck("character and start break together: the character first",
       match_at(lga, c0, frame(0x13, 0x01, 384, 384)));
    ck("... then the break", lga.back() == 0);
    wr(CRA, C_EBRK);
    x1(384 * 3);

    // not accepted while the transmitter is disabled
    wr(CRA, TXDIS);
    x1(384);
    mark();
    wr(CRA, C_SBRK);
    x1(384 * 4);
    ck("start break with the transmitter disabled: not accepted", find(lga, 0, 0) < 0);
    wr(CRA, TXEN);
    x1(384 * 4);
    ck("... and not remembered on enable", find(lga, 0, 0) < 0);
}

// ---- receiver ------------------------------------------------------------------

static void test_rx_basic() {
    printf("receiver: characters at the programmed rate (p. 2-194, p. 2-196)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xbb, RXEN);
    qa_idle(50);
    qa(frame(0x13, 0xa5, 384, 384));
    x1(50 + 384 * 9);
    ck("before the stop bit's middle: no RxRDY", !(peek(SRA) & RXRDY));
    x1(384);
    ckv("after it: RxRDY, no errors", peek(SRA) & (RXRDY | FFULL | 0xf0), RXRDY);
    ckv("ISR[1] (RxRDYA)", peek(ISR) & 2, 2);
    ckv("RHR", rd(RHRA), 0xa5);
    ck("read: RxRDY clear", !(peek(SRA) & RXRDY));
    // shorter characters: "most significant unused bits ... set to zero"
    struct { uint8_t mr1; uint8_t v; } fm[] = {
        {0x00, 0xff}, {0x05, 0xd5}, {0x02, 0x7f}, {0x07, 0x80}, {0x0b, 0x3c}, {0x0f, 0xc3}};
    for (auto &f : fm) {
        setup_a(f.mr1, 0x07, 0xbb, RXEN);
        qa_idle(50);
        qa(frame(f.mr1, f.v, 384, 384));
        x1(50 + 384 * 12);
        char w[96];
        uint8_t mask = (uint8_t)((1 << nbits(f.mr1)) - 1);
        snprintf(w, sizeof w, "MR1 %02x: %02x received as %02x, parity good", f.mr1, f.v, f.v & mask);
        uint8_t s = peek(SRA);
        ck(w, (s & (RXRDY | PE | FE)) == RXRDY && rd(RHRA) == (f.v & mask));
    }
    // 38.4K, 16X = X1 / 6
    setup_a(0x13, 0x07, 0xcc, RXEN);
    qa_idle(10);
    qa(frame(0x13, 0x69, 96, 96));
    qa(frame(0x13, 0x96, 96, 96));
    x1(10 + 96 * 21);
    ckv("38.4K: two characters back to back", rd(RHRA), 0x69);
    ckv("... second", rd(RHRA), 0x96);
}

static void test_rx_sampling() {
    printf("receiver: start-bit search and mid-bit sampling (p. 2-194)\n");
    hw_reset();
    // 9600 baud, 16X = 24 X1. A start transition is detected at the first
    // 16X sample that is low, 0..24 X1 after the line falls; the next 7
    // samples must be low; then each bit is sampled 16 clocks on. So every
    // bit k is sampled in [k*384 + 7*24, k*384 + 8*24) X1 from the falling
    // edge, whatever the phase. Hold each bit's level only there, its
    // complement for the rest of the bit: only that sampling reads it right.
    setup_a(0x13, 0x07, 0xbb, RXEN);
    for (uint8_t v : {0x5a, 0x01, 0xfe}) {
        qa_idle(30);
        std::vector<uint8_t> f = frame(0x13, v, 384, 384);
        for (size_t i = 0; i < f.size(); i++) {
            size_t k = i / 384, o = i % 384;
            bool mid = o >= 7 * 24 && o < 8 * 24;
            // the stop bit is left whole: marking after its middle would
            // be a new start transition
            rqa.push_back(k == 0 || k == 9 ? f[i] : (mid ? f[i] : !f[i]));
        }
        x1(30 + f.size() + 10);
        char w[80];
        snprintf(w, sizeof w, "only the middle sixteenth right: %02x, no errors", v);
        uint8_t s = peek(SRA);
        ck(w, (s & (RXRDY | FE | PE)) == RXRDY && rd(RHRA) == v);
    }
    // a false start: low for less than half a bit is not a start bit
    qa_idle(30);
    for (int i = 0; i < 6 * 24 - 24; i++) rqa.push_back(0);   // 5 clocks low at most
    qa_idle(384 * 12);
    x1(30 + 6 * 24 + 384 * 12);
    ck("a low glitch of under 6 16X clocks: nothing received", !(peek(SRA) & RXRDY));
}

static void test_rx_wrong_rate() {
    printf("receiver at the WRONG rate: a CR at 9600 into slower receivers (p. 2-194)\n");
    hw_reset();
    // CR = 0x0D sent 8N1 at 9600 (384 X1 a bit): low [0,1), high [1,2),
    // low [2,3), high [3,5), low [5,9), high from 9, in 9600-bit units.
    //
    // Receiver at 4800 (16X = X1/48 = 1/8 of a 9600 bit, its bit = 2 of
    // them). The start is detected at t0 in [0, 1/8); the next 7 samples
    // (to t0 + 7/8 < 1) are low, so it is valid; bit n is sampled at
    // t0 + 7/8 + 2n: n=1 [2.875,3) low, 2 [4.875,5) high, 3 [6.875,7) low,
    // 4 [8.875,9) low, 5..8 high; the stop bit (n=9) high. Data bits D0..D7
    // = 0,1,0,0,1,1,1,1: 0xF2, no framing error.
    // (the receiver must see the line marking before a start transition
    // counts, so the line idles for a few of its clocks first)
    setup_a(0x13, 0x07, 0x99, RXEN);
    qa_idle(400);
    qa(frame(0x13, 0x0d, 384, 384));
    qa_idle(384 * 12);
    x1(400 + 384 * 22);
    ckv("4800 receiver: the garbled byte is 0xF2, no errors",
        peek(SRA) & (RXRDY | FE | PE | RB), RXRDY);
    ckv("... RHR", rd(RHRA), 0xf2);
    ck("... and only one character", !(peek(SRA) & RXRDY));

    // Receiver at 1200 (16X = X1/192 = 1/2 of a 9600 bit). t0 in [0, 1/2);
    // t0 + 1 is in [1, 1.5), high: an invalid start. Searching again,
    // t0 + 2 is low, t0 + 3 high: invalid. Then t0 + 5 is low and t0 + 5.5
    // .. t0 + 8.5 stay inside [5, 9): a valid start. Bit n is sampled at
    // t0 + 8.5 + 8n, all past 9: high. 0xFF, stop high, no errors.
    setup_a(0x13, 0x07, 0x66, RXEN);
    qa_idle(800);
    qa(frame(0x13, 0x0d, 384, 384));
    qa_idle(3072 * 11);
    x1(800 + 384 * 10 + 3072 * 11);
    ckv("1200 receiver: 0xFF, no errors", peek(SRA) & (RXRDY | FE | PE | RB), RXRDY);
    ckv("... RHR", rd(RHRA), 0xff);
    ck("... only one character", !(peek(SRA) & RXRDY));

    // Receiver FASTER: 19200 (set 2, 16X = X1/12, bit = 192 X1 = 1/2 of a
    // 9600 bit). t0 in [0, 1/32); the start is valid (t0 + 7/32 < 1/2);
    // bit n sampled at t0 + 7/32 + n/2: D0 at [0.719,0.75) low, D1 [1.22,..)
    // high, D2 [1.72) high, D3 [2.22) low, D4 [2.72) low, D5 [3.22) high,
    // D6 [3.72) high, D7 [4.22) high; stop at [4.72) high: 0xE6.
    wr(ACR, 0x80);
    setup_a(0x13, 0x07, 0xcc, RXEN);
    qa_idle(100);
    qa(frame(0x13, 0x0d, 384, 384));
    qa_idle(384 * 4);
    x1(100 + 384 * 14);
    ckv("19200 receiver: first character 0xE6", rd(RHRA), 0xe6);
    wr(ACR, 0x00);
}

static void test_fifo_overrun() {
    printf("receive FIFO, FFULL and overrun (p. 2-194, p. 2-199)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xcc, RXEN);      // 38.4K: 96 X1 a bit, 960 a char
    qa_idle(10);
    for (uint8_t v : {0x11, 0x22, 0x33}) qa(frame(0x13, v, 96, 96));
    x1(10 + 960 * 3);
    ckv("three characters: RxRDY and FFULL", peek(SRA) & (RXRDY | FFULL), RXRDY | FFULL);
    ck("... no overrun yet", !(peek(SRA) & OE));
    qa(frame(0x13, 0x44, 96, 96));        // waits in the shift register
    x1(960);
    ck("a fourth: no overrun (it waits in the shift register)", !(peek(SRA) & OE));
    // the fifth: overrun "upon receipt of the start bit"
    qa(frame(0x13, 0x55, 96, 96));
    x1(96);
    ck("fifth character's start bit: overrun set", peek(SRA) & OE);
    x1(960 - 96);
    ckv("RHR: first", rd(RHRA), 0x11);
    // the waiting character moves in, so FFULL is not reset
    ck("after a read with one waiting: FFULL still set", peek(SRA) & FFULL);
    ckv("RHR: second", rd(RHRA), 0x22);
    ck("now a position is free: FFULL clear", !(peek(SRA) & FFULL));
    ckv("RHR: third", rd(RHRA), 0x33);
    // "the character previously in the shift register is lost"
    ckv("RHR: the fifth; the fourth was lost", rd(RHRA), 0x55);
    ck("empty: RxRDY clear", !(peek(SRA) & RXRDY));
    ck("overrun stays until reset error", peek(SRA) & OE);
    wr(CRA, C_ERR);
    ck("reset error status: overrun clear", !(peek(SRA) & OE));
    // FFULL as the interrupt source (MR1[6])
    setup_a(0x53, 0x07, 0xcc, RXEN);
    qa_idle(10);
    for (uint8_t v : {1, 2}) qa(frame(0x13, v, 96, 96));
    x1(10 + 960 * 2);
    ckv("MR1[6]=1, two characters: ISR[1] clear (FFULL not set)", peek(ISR) & 2, 0);
    qa(frame(0x13, 3, 96, 96));
    x1(960);
    ckv("third: ISR[1] = FFULL", peek(ISR) & 2, 2);
    rd(RHRA);
    ckv("read one: ISR[1] clear", peek(ISR) & 2, 0);
    ckv("... though RxRDY", peek(SRA) & RXRDY, RXRDY);
    // reset receiver flushes the FIFO and disables it
    wr(CRA, C_RXRST);
    ckv("reset receiver: FIFO flushed", peek(SRA) & (RXRDY | FFULL), 0);
    qa(frame(0x13, 0x66, 96, 96));
    x1(1100);
    ck("... and disabled: nothing more received", !(peek(SRA) & RXRDY));
}

static void test_rx_errors() {
    printf("parity, framing, break; character and block modes (p. 2-194, p. 2-196, p. 2-199)\n");
    hw_reset();
    // 7 bits even parity, character error mode
    setup_a(0x02, 0x07, 0xcc, RXEN);
    qa_idle(10);
    qa(frame(0x02, 0x41, 96, 96, true));          // bad parity
    qa(frame(0x02, 0x42, 96, 96, false, true));   // stop bit low (framing)
    qa_idle(96);
    qa(frame(0x02, 0x43, 96, 96));                // good
    x1(10 + 960 * 3 + 200);
    ckv("char mode, top = bad parity: PE", peek(SRA) & (PE | FE | RB), PE);
    ckv("... data", rd(RHRA), 0x41);
    ckv("next top = framing error: FE only", peek(SRA) & (PE | FE | RB), FE);
    ckv("... data", rd(RHRA), 0x42);
    ckv("next top good: no errors", peek(SRA) & (PE | FE | RB), 0);
    ckv("... data", rd(RHRA), 0x43);
    // force parity: the received bit must equal MR1[2]
    setup_a(0x0e, 0x07, 0xcc, RXEN);              // 7 bits, force parity 1
    qa_idle(10);
    qa(frame(0x0e, 0x20, 96, 96));
    std::vector<uint8_t> bad = frame(0x0e, 0x21, 96, 96, true);
    qa(bad);
    x1(10 + 2000);
    ckv("force parity 1, received 1: no PE", peek(SRA) & PE, 0);
    rd(RHRA);
    ckv("force parity 1, received 0: PE", peek(SRA) & PE, PE);
    rd(RHRA);
    // block mode (MR1[5]): the OR of everything that reached the top
    setup_a(0x22, 0x07, 0xcc, RXEN);
    qa_idle(10);
    qa(frame(0x02, 0x41, 96, 96, true));
    qa(frame(0x02, 0x42, 96, 96));
    x1(10 + 2000);
    rd(RHRA);
    ckv("block mode: PE stays after the bad character is read", peek(SRA) & PE, PE);
    rd(RHRA);
    ckv("... and after the FIFO is empty", peek(SRA) & PE, PE);
    wr(CRA, C_ERR);
    ckv("reset error status clears it", peek(SRA) & (PE | FE | RB), 0);
    // character mode: status goes with its character
    setup_a(0x02, 0x07, 0xcc, RXEN);
    qa_idle(10);
    qa(frame(0x02, 0x41, 96, 96, true));
    x1(10 + 1000);
    rd(RHRA);
    ckv("char mode: PE gone with its character", peek(SRA) & PE, 0);

    // break: all zeros without a stop bit; one FIFO entry; ISR[2] at the
    // start and again at the end; the end is half a bit of mark
    setup_a(0x13, 0x07, 0xcc, RXEN);
    wr(CRA, C_DBRK);
    qa_idle(10);
    for (int i = 0; i < 96 * 40; i++) rqa.push_back(0);
    x1(10 + 96 * 40);
    ckv("break: one character, RB", peek(SRA) & (RXRDY | FFULL | RB), RXRDY | RB);
    // the 2681 sheet does not say; Motorola's derivative: "Framing error
    // and break are exclusive" (MC68HC681 UM 4.3.9.2). Doc: unverified.
    ckv("... and not FE", peek(SRA) & FE, 0);
    ckv("... ISR[2] change in break", peek(ISR) & 4, 4);
    ckv("... RHR zero", rd(RHRA), 0x00);
    ck("... only one FIFO position used", !(peek(SRA) & RXRDY));
    wr(CRA, C_DBRK);
    ckv("reset break change interrupt: ISR[2] clear", peek(ISR) & 4, 0);
    qa_idle(40);                              // under half a bit of mark
    for (int i = 0; i < 96 * 2; i++) rqa.push_back(0);
    x1(40 + 96 * 2);
    ckv("mark for under half a bit: the break has not ended", peek(ISR) & 4, 0);
    qa_idle(60);                              // half a bit (8 16X clocks)
    x1(60);
    ckv("mark for half a bit: end of break, ISR[2] again", peek(ISR) & 4, 4);
    ck("... and no new character", !(peek(SRA) & RXRDY));
    wr(CRA, C_DBRK);
    qa_idle(200);
    qa(frame(0x13, 0x77, 96, 96));
    x1(200 + 1000);
    ckv("after the break, characters again", rd(RHRA), 0x77);
    // a break starting mid-character: that one has a framing error, and
    // if the line stays low half a bit after its stop sample, a new start
    // follows at once and the next character is the break (p. 2-194)
    wr(CRA, C_ERR);
    qa_idle(30);
    std::vector<uint8_t> f = frame(0x13, 0x0f, 96, 96);
    for (size_t i = 0; i < f.size(); i++) rqa.push_back(i < 96 * 5 ? f[i] : 0);
    for (int i = 0; i < 96 * 30; i++) rqa.push_back(0);
    qa_idle(200);
    x1(30 + f.size() + 96 * 30 + 200);
    ckv("break mid-character: first FE, data 0x0F",
        (peek(SRA) & (FE | RB)) | rd(RHRA) << 8, FE | 0x0f << 8);
    ckv("... then the break character", (peek(SRA) & (RB | RXRDY)) | rd(RHRA) << 8, RB | RXRDY);
}

static void test_rx_enable() {
    printf("receiver enable and disable (p. 2-194, p. 2-199)\n");
    hw_reset();
    // "The receiver looks for a high to low (mark to space) transition":
    // enabled with the line already spacing, nothing until it marks
    setup_a(0x13, 0x07, 0xcc, 0);
    for (int i = 0; i < 2000; i++) rqa.push_back(0);
    x1(100);
    wr(CRA, RXEN);
    x1(1900);
    ck("enabled on a spacing line: no character", !(peek(SRA) & RXRDY));
    qa_idle(20); qa(frame(0x13, 0x5e, 96, 96));
    x1(1100);
    ckv("then a real start: received", rd(RHRA), 0x5e);
    setup_a(0x13, 0x07, 0xcc, RXEN);
    qa_idle(10);
    qa(frame(0x13, 0x31, 96, 96));
    qa(frame(0x13, 0x32, 96, 96));
    x1(10 + 960 + 400);
    wr(CRA, RXDIS);                        // second character half received
    x1(1000);
    ckv("disable mid-character: that character is lost", peek(SRA) & (RXRDY | FFULL), RXRDY);
    ckv("FIFO characters can still be read", rd(RHRA), 0x31);
    qa(frame(0x13, 0x33, 96, 96));
    x1(1000);
    ck("disabled: no new characters", !(peek(SRA) & RXRDY));
    wr(CRA, RXEN);
    qa_idle(10);
    qa(frame(0x13, 0x34, 96, 96));
    x1(1100);
    ckv("enabled again", rd(RHRA), 0x34);
}

static void test_ct() {
    printf("counter/timer (p. 2-200, Table 4 p. 2-201)\n");
    hw_reset();
    wr(OPCR, 0x04);                        // OP3 = C/T output, open collector
    ck("OP3 is open collector as the C/T output", top->op_od & 8);
    // timer, X1, preload 4: square wave of period 8 X1
    wr(ACR, 0x60);
    wr(CTUR, 0x00); wr(CTLR, 0x04);
    rd(START);                              // new cycle with the preload
    mark();
    x1(64);
    int rises = 0, falls = 0;
    for (size_t i = 1; i < lgop.size(); i++) {
        rises += !(lgop[i - 1] & 8) && (lgop[i] & 8);
        falls += (lgop[i - 1] & 8) && !(lgop[i] & 8);
    }
    ckv("timer X1/4: 8 rising edges of OP3 in 64 X1", rises, 8);
    ckv("... 8 falling", falls, 8);
    {
        long a = -1, b = -1;
        for (size_t i = 1; i < lgop.size(); i++)
            if ((lgop[i - 1] & 8) && !(lgop[i] & 8)) { if (a < 0) a = (long)i; else if (b < 0) b = (long)i; }
        ckv("... period 8 X1", (unsigned)(b - a), 8);
        long r = -1;
        for (size_t i = a; i < lgop.size(); i++) if (lgop[i] & 8) { r = (long)i; break; }
        ckv("... half period 4 X1", (unsigned)(r - a), 4);
    }
    ckv("ISR[3] set once per cycle", peek(ISR) & 8, 8);
    rd(STOP);
    ckv("stop counter command clears ISR[3]", peek(ISR) & 8, 0);
    mark();
    x1(16);
    rises = 0;
    for (size_t i = 1; i < lgop.size(); i++) rises += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("... but does not stop the timer", rises, 2);
    ckv("... and ISR[3] sets again", peek(ISR) & 8, 8);
    // start: "terminate the current timing cycle and begin a new cycle";
    // issued while the output is low, it goes high at once
    wr(CTLR, 0x20);                         // 32: period 64
    for (int i = 0; i < 16 && (top->op & 8); i++) x1(1);
    ck("(the output is low here)", !(top->op & 8));
    rd(STOP);
    rd(START);
    ck("start with the output low: high at once", top->op & 8);
    mark();
    x1(31);                                 // the 32nd X1 ends the half period
    {
        bool high = true;
        for (auto v : lgop) high = high && (v & 8);
        ck("start: output high through the new half period (32 X1)", high);
    }
    x1(1);
    ck("... then low at the 32nd X1", !(lgop.back() & 8));
    ckv("first terminal count (output falls): no ISR[3]", peek(ISR) & 8, 0);
    x1(32);
    ckv("second (output rises): ISR[3], once per square-wave cycle", peek(ISR) & 8, 8);
    // X1/16, preload 2: period 64
    wr(ACR, 0x70); wr(CTLR, 0x02);
    rd(START);
    mark();
    x1(640);
    rises = 0;
    for (size_t i = 1; i < lgop.size(); i++) rises += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("timer X1/16, preload 2: 10 cycles in 640 X1", rises, 10);
    // IP2 and IP2/16
    wr(ACR, 0x40); wr(CTLR, 0x03);
    rd(START);
    mark();
    for (int i = 0; i < 12; i++) {        // 12 rising edges of IP2
        for (int k = 0; k < 4; k++) ipq.push_back(0x7b);
        for (int k = 0; k < 4; k++) ipq.push_back(0x7f);
    }
    x1(96 + 4);
    rises = 0;
    for (size_t i = 1; i < lgop.size(); i++) rises += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("timer on IP2, preload 3: 12 edges = 2 cycles", rises, 2);
    wr(ACR, 0x50); wr(CTLR, 0x01);
    rd(START);
    mark();
    for (int i = 0; i < 64; i++) {
        for (int k = 0; k < 2; k++) ipq.push_back(0x7b);
        for (int k = 0; k < 2; k++) ipq.push_back(0x7f);
    }
    x1(64 * 4 + 4);
    rises = 0;
    for (size_t i = 1; i < lgop.size(); i++) rises += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("timer on IP2/16, preload 1: 64 edges = 2 cycles", rises, 2);

    // counter mode, X1/16, preload 10: terminal count after 160 X1
    wr(ACR, 0x30);
    wr(CTUR, 0x00); wr(CTLR, 0x0a);
    rd(STOP);
    ck("counter stopped: output high", top->op & 8);
    rd(START);
    mark();
    // the X1/16 clock's first edge is 1..16 X1 after the start, so the
    // tenth is 145..160 X1 after it
    x1(140);
    ckv("counter: no ISR[3] before terminal count", peek(ISR) & 8, 0);
    ck("... OP3 high", top->op & 8);
    x1(30);
    ckv("counter reached 0000: ISR[3]", peek(ISR) & 8, 8);
    ck("... OP3 low", !(top->op & 8));
    {
        long t = -1;
        for (size_t i = 0; i < lgop.size(); i++) if (!(lgop[i] & 8)) { t = (long)i; break; }
        // lgop[i] is after the (i+1)th X1
        ck("... terminal count 145..160 X1 after start", t + 1 >= 145 && t + 1 <= 160);
    }
    x1(16 * 5);
    rd(STOP);
    ckv("stop: ISR[3] clear", peek(ISR) & 8, 0);
    ck("... OP3 high again", top->op & 8);
    unsigned c1 = peek(CTU) << 8 | peek(CTL);
    // it counted on past 0000: 10 - 15 or so wraps to FFF..
    ck("counts past terminal count (FFxx)", (c1 & 0xff00) == 0xff00);
    x1(200);
    unsigned c2 = peek(CTU) << 8 | peek(CTL);
    ckv("stopped: the count does not move", c2, c1);
    // counting from a new start, read the count mid-way
    wr(CTLR, 0x40);
    rd(START);
    x1(16 * 8 + 8);
    unsigned c3 = rd(CTU) << 8;
    c3 |= rd(CTL);                          // a real read of each: no side effect
    ck("CTU/CTL read the running count (0x40 - 8 or 9)", c3 == 0x38 || c3 == 0x37);
    rd(STOP);
    // a new preload takes effect only at the next start
    wr(CTLR, 0x05);
    x1(100);
    ckv("new CTLR does not change a stopped count", (unsigned)(peek(CTU) << 8 | peek(CTL)), c3);
    // counter on IP2
    wr(ACR, 0x00); wr(CTLR, 0x05);
    rd(START);
    for (int i = 0; i < 4; i++) { for (int k = 0; k < 3; k++) ipq.push_back(0x7b); for (int k = 0; k < 3; k++) ipq.push_back(0x7f); }
    x1(24 + 2);
    ckv("counter on IP2: 4 edges, count 1", (unsigned)(peek(CTU) << 8 | peek(CTL)), 1);
    ckv("... no ISR[3]", peek(ISR) & 8, 0);
    for (int k = 0; k < 3; k++) ipq.push_back(0x7b);
    for (int k = 0; k < 3; k++) ipq.push_back(0x7f);
    x1(6);
    ckv("... fifth edge: terminal count", peek(ISR) & 8, 8);
    rd(STOP);
    // counter on TxCA 1X: the transmitter's free-running 1X clock at 38.4K
    // is 96 X1; preload 3 -> terminal count after 288 X1 (+0..96)
    wr(CSRA, 0xcc);
    wr(ACR, 0x10); wr(CTLR, 0x03);
    rd(START);
    x1(190);
    ckv("counter on TxCA 1X: not yet at 190 X1", peek(ISR) & 8, 0);
    x1(200);
    ckv("... at 390 X1", peek(ISR) & 8, 8);
    rd(STOP);
    // counter on TxCB 1X at 9600: 384 X1 a bit, preload 2 -> 768 (+0..384)
    wr(CSRB, 0xbb);
    wr(ACR, 0x20); wr(CTLR, 0x02);
    rd(START);
    x1(380);
    ckv("counter on TxCB 1X: not yet at 380 X1", peek(ISR) & 8, 0);
    x1(780);
    ckv("... at 1160 X1", peek(ISR) & 8, 8);
    rd(STOP);

    // the timer as a baud rate clock (CSR code D): timer X1, preload 12 ->
    // square wave period 24 X1 -> 16X clock X1/24 -> a 9600 bit = 384 X1
    wr(ACR, 0x60); wr(CTUR, 0); wr(CTLR, 12);
    rd(START);
    tx_wave("C/T timer X1/24 as the 16X clock", 0x13, 0x07, 0xdd, 24, 0x6c);
}

static void test_ip_change() {
    printf("input port and change of state (p. 2-193, p. 2-200)\n");
    hw_reset();
    ip_idle = 0x55;
    x1(400);
    ckv("IP register: bit 7 reads 1, IP6..0 the pins", rd(IPR), 0xd5);
    rd(IPCR);
    ckv("IPCR: current state of IP3..0, no change", rd(IPCR), 0x05);
    // the change detectors sample at 38.4 kHz (X1/96) and need two
    // successive samples at the new level: a pulse under one sample period
    // can never be seen twice
    for (int i = 0; i < 90; i++) ipq.push_back(0x54);
    x1(90 + 300);
    ckv("IP0 low for 90 X1 (< 96): no change", peek(IPCR) & 0xf0, 0);
    // two sample periods (192 X1) are always seen twice
    for (int i = 0; i < 193; i++) ipq.push_back(0x54);
    x1(193 + 300);
    // it went low and came back: both changes set the same bit
    ckv("IP0 low for 193 X1: change on IP0 (IPCR[4])", peek(IPCR) & 0xf0, 0x10);
    ckv("ISR[7] off while ACR[0] is clear", peek(ISR) & 0x80, 0);
    rd(IPCR);
    ckv("reading IPCR clears the change bits", peek(IPCR) & 0xf0, 0);
    wr(ACR, 0x0f);
    ip_idle = 0x5a;                        // IP0 and IP1 and IP2 and IP3 change
    x1(400);
    ckv("IP3..0 changed: IPCR[7:4]", peek(IPCR), 0xfa);
    ckv("... with ACR[3:0] set: ISR[7]", peek(ISR) & 0x80, 0x80);
    rd(IPCR);
    ckv("read IPCR: ISR[7] clear", peek(ISR) & 0x80, 0);
    wr(ACR, 0x04);
    ip_idle = 0x5e;                        // IP2 only
    x1(400);
    ckv("IP2 changed with ACR[2]: ISR[7]", peek(ISR) & 0x80, 0x80);
    rd(IPCR);
    ip_idle = 0x5f;                        // IP0 only, ACR[0] off
    x1(400);
    ckv("IP0 changed, ACR[0] off: IPCR[4] but no ISR[7]",
        (peek(IPCR) & 0xf0) | (peek(ISR) & 0x80), 0x10);
    ip_idle = 0x5f & ~0x10;               // IP4 is not a change detector
    rd(IPCR);
    x1(400);
    ckv("IP4 changes: no IPCR bit", peek(IPCR) & 0xf0, 0);
    ckv("... but the IP register sees it", peek(IPR), 0xcf);
}

static void test_isr_imr() {
    printf("ISR, IMR and INTRN (p. 2-200, p. 2-201)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xcc, RXEN | TXEN);
    setup_b(0x13, 0x07, 0xcc, RXEN | TXEN);
    wr(ACR, 0x30);                         // counter mode, stopped
    rd(STOP);
    ckv("ISR: TxRDYA (0) and TxRDYB (4)", peek(ISR), 0x11);
    ck("IMR 0: INTRN released", top->intr_pull == 0);
    wr(IMR, 0x01);
    ck("IMR[0]: INTRN pulled (TxRDYA)", top->intr_pull == 1);
    wr(IMR, 0x10);
    ck("IMR[4]: INTRN pulled (TxRDYB)", top->intr_pull == 1);
    wr(IMR, 0xee);
    ck("IMR without 0 and 4: released", top->intr_pull == 0);
    ckv("IMR does not mask the ISR read", peek(ISR), 0x11);
    wr(THRA, 0x01);
    ckv("THR A loaded: ISR[0] clear", peek(ISR) & 1, 0);
    // receiver ready on each channel
    qa_idle(10); qa(frame(0x13, 0x81, 96, 96));
    qb(std::vector<uint8_t>(10, 1)); qb(frame(0x13, 0x82, 96, 96));
    x1(1100);
    ckv("ISR[1] and ISR[5]: RxRDYA, RxRDYB", peek(ISR) & 0x22, 0x22);
    wr(IMR, 0x02);
    ck("IMR[1]: pulled", top->intr_pull == 1);
    rd(RHRA);
    ck("read RHRA: released", top->intr_pull == 0);
    wr(IMR, 0x20);
    ck("IMR[5]: pulled", top->intr_pull == 1);
    rd(RHRB);
    ck("read RHRB: released", top->intr_pull == 0);
    // counter ready
    wr(ACR, 0x30); wr(CTUR, 0); wr(CTLR, 2);
    wr(IMR, 0x08);
    rd(START);
    x1(40);
    ck("IMR[3]: counter ready pulls INTRN", top->intr_pull == 1);
    rd(STOP);
    ck("stop counter: released", top->intr_pull == 0);
    // change in break, channel B (ISR[6])
    wr(IMR, 0x40);
    for (int i = 0; i < 96 * 15; i++) rqb.push_back(0);
    x1(96 * 15);
    ck("IMR[6]: break on B pulls INTRN", top->intr_pull == 1);
    ckv("... ISR[6]", peek(ISR) & 0x40, 0x40);
    wr(CRB, C_DBRK);
    ck("reset break change B: released", top->intr_pull == 0);
    x1(200);
    wr(CRB, C_DBRK);
    rd(RHRB);
    // input change (ISR[7])
    wr(ACR, 0x31);
    wr(IMR, 0x80);
    ip_idle = 0x7e;
    x1(300);
    ck("IMR[7]: input change pulls INTRN", top->intr_pull == 1);
    rd(IPCR);
    ck("read IPCR: released", top->intr_pull == 0);
    // writing IMR is a release too (p. 2-203 "Write IMR (clear of interrupt mask bit)")
    wr(IMR, 0x11);
    ck("TxRDYB with IMR[4]: pulled", top->intr_pull == 1);
    wr(IMR, 0x00);
    ck("IMR cleared: released", top->intr_pull == 0);
}

static void test_opr_opcr() {
    printf("output port: OPR set/reset and OPCR functions (p. 2-193, p. 2-200)\n");
    hw_reset();
    ckv("OPR 0: every OP pin high", top->op, 0xff);
    wr(SETOP, 0x81);
    ckv("set OPR bits 7, 0: OP7, OP0 low (complement)", top->op, 0x7e);
    wr(SETOP, 0x10);
    ckv("set bit 4, 0 = no change elsewhere", top->op, 0x6e);
    wr(RSTOP, 0x01);
    ckv("reset bit 0", top->op, 0x6f);
    wr(RSTOP, 0xff);
    ckv("reset all", top->op, 0xff);
    // OPCR[7:4]: TxRDYB, TxRDYA, RxB, RxA as open-collector, active low
    wr(SETOP, 0xf0);                       // would drive them low as port bits
    wr(OPCR, 0xf0);
    ckv("OPCR[7:4] set: OP7..4 open collector", top->op_od & 0xf0, 0xf0);
    ckv("no TxRDY/RxRDY: OP7..4 released (high)", top->op & 0xf0, 0xf0);
    setup_a(0x13, 0x07, 0xcc, RXEN | TXEN);
    ckv("TxRDYA: OP6 low", top->op & 0xf0, 0xb0);
    setup_b(0x13, 0x07, 0xcc, RXEN | TXEN);
    ckv("TxRDYB: OP7 low", top->op & 0xf0, 0x30);
    wr(IMR, 0x00);
    qa_idle(10); qa(frame(0x13, 0x55, 96, 96));
    x1(1100);
    ckv("RxRDYA: OP4 low (ISR[1], IMR not involved)", top->op & 0x10, 0x00);
    qb(std::vector<uint8_t>(10, 1)); qb(frame(0x13, 0x55, 96, 96));
    x1(1100);
    ckv("RxRDYB: OP5 low", top->op & 0x20, 0x00);
    rd(RHRA); rd(RHRB);
    ckv("read both: OP5, OP4 released", top->op & 0x30, 0x30);
    wr(OPCR, 0x00);
    ckv("OPCR cleared: OP7..4 follow OPR again (set: low)", top->op & 0xf0, 0x00);
    wr(RSTOP, 0xff);

    // OP2 and OP3 clocks. TxCA 16X at 9600 is X1/24.
    setup_a(0x13, 0x07, 0xbb, TXEN);
    wr(OPCR, 0x01);
    mark();
    x1(2400);
    int r = 0;
    for (size_t i = 1; i < lgop.size(); i++) r += !(lgop[i - 1] & 4) && (lgop[i] & 4);
    ckv("OP2 = TxCA 16X: 100 rising edges in 2400 X1 (9600 x 16)", r, 100);
    wr(OPCR, 0x02);
    mark();
    x1(3840);
    r = 0;
    for (size_t i = 1; i < lgop.size(); i++) r += !(lgop[i - 1] & 4) && (lgop[i] & 4);
    ckv("OP2 = TxCA 1X (free running): 10 rising edges in 3840 X1", r, 10);
    setup_a(0x13, 0x07, 0x99, RXEN);       // receiver at 4800: 768 X1 a bit
    wr(OPCR, 0x03);
    mark();
    x1(7680);
    r = 0;
    for (size_t i = 1; i < lgop.size(); i++) r += !(lgop[i - 1] & 4) && (lgop[i] & 4);
    ckv("OP2 = RxCA 1X at 4800 (free running): 10 rising edges in 7680 X1", r, 10);
    setup_b(0x13, 0x07, 0x8c, RXEN | TXEN); // B: rx 2400, tx 38.4K
    wr(OPCR, 0x08);
    mark();
    x1(960);
    r = 0;
    for (size_t i = 1; i < lgop.size(); i++) r += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("OP3 = TxCB 1X at 38.4K: 10 rising edges in 960 X1", r, 10);
    ck("... driven, not open collector", !(top->op_od & 8));
    wr(OPCR, 0x0c);
    mark();
    x1(15360);
    r = 0;
    for (size_t i = 1; i < lgop.size(); i++) r += !(lgop[i - 1] & 8) && (lgop[i] & 8);
    ckv("OP3 = RxCB 1X at 2400: 10 rising edges in 15360 X1", r, 10);
    wr(OPCR, 0x00);
}

static void test_rts_cts() {
    printf("RTS and CTS through OP0/OP1 and IP0/IP1 (p. 2-194, p. 2-195, p. 2-198)\n");
    hw_reset();
    // receiver RTS control, MR1[7]
    setup_a(0x93, 0x07, 0xcc, RXEN);
    wr(SETOP, 0x01);
    ck("OPR[0] set: RTSAN (OP0) low", !(top->op & 1));
    qa_idle(10);
    for (uint8_t v : {1, 2, 3}) qa(frame(0x13, v, 96, 96));
    x1(10 + 960 * 3);
    ck("FIFO full: RTSAN still asserted", !(top->op & 1));
    qa(frame(0x13, 4, 96, 96));
    x1(96);
    ck("a valid start bit with the FIFO full: RTSAN negated", top->op & 1);
    x1(960);
    rd(RHRA);
    ck("read one, the waiting one moves in: still full, still negated", top->op & 1);
    rd(RHRA);
    ck("a position free: RTSAN asserted again", !(top->op & 1));
    ck("OPR[0] was not reset by it", !(top->op & 1));
    wr(CRA, C_RXRST);
    // transmitter RTS control, MR2[5]: OPR[0] reset one bit time after the
    // last character if the transmitter is disabled
    setup_a(0x13, 0x27, 0xbb, TXEN);
    wr(SETOP, 0x01);
    x1(5);
    wr(THRA, 0x24);
    x1(384 * 14);
    ck("auto RTS: with the transmitter still enabled, OPR[0] stays set", !(top->op & 1));
    mark();
    wr(THRA, 0x42);
    x1(50);
    wr(CRA, TXDIS);
    x1(384 * 13);
    long t0 = find(lga, 0, 0);
    long end = t0 + 384 * 10;              // end of the stop bit
    long r = -1;
    for (size_t i = 0; i < lgop.size(); i++) if (lgop[i] & 1) { r = (long)i; break; }
    ckv("auto RTS: OP0 negated one bit time after the stop bit", (unsigned)(r - end), 384);
    ck("... OPR[0] itself was reset (a set leaves it low again)", top->op & 1);
    wr(SETOP, 0x01);
    ck("OPR[0] set again: low", !(top->op & 1));
    wr(RSTOP, 0x01);
    // CTS: MR2[4] and IP0
    setup_a(0x13, 0x17, 0xbb, TXEN);
    ip_idle = 0x7f;                        // CTSAN high: not clear to send
    x1(5);
    mark();
    wr(THRA, 0x0f);
    x1(384 * 12);
    ck("CTS enabled, IP0 high: nothing sent", find(lga, 0, 0) < 0);
    ckv("... and the character stays in THR", peek(SRA) & TXRDY, 0);
    ip_idle = 0x7e;
    x1(384 * 13);
    long s = find(lga, 0, 0);
    ck("IP0 low: the character goes", s >= 0 && match_at(lga, s, frame(0x13, 0x0f, 384, 384)));
    // IP1 is channel B's CTS
    setup_b(0x13, 0x17, 0xbb, TXEN);
    ip_idle = 0x7f;                        // IP1 high
    x1(5);
    mark();
    wr(THRB, 0x0f);
    x1(384 * 12);
    ck("channel B CTS on IP1 (high): nothing sent", find(lgb, 0, 0) < 0);
    ip_idle = 0x7f & ~2;
    x1(384 * 13);
    ck("IP1 low: sent", find(lgb, 0, 0) >= 0);
    // a change of CTS mid-character does not stop it
    ip_idle = 0x7c;
    x1(5);
    mark();
    wr(THRA, 0x33);
    x1(384 * 3);
    ip_idle = 0x7d;                        // IP0 high mid-character
    x1(384 * 10);
    s = find(lga, 0, 0);
    ck("CTSAN high mid-character: the character completes",
       s >= 0 && match_at(lga, s, frame(0x13, 0x33, 384, 384)));
    ip_idle = 0x7f;
}

static void test_channel_modes() {
    printf("channel modes: local loopback, auto echo, remote loopback (p. 2-197)\n");
    hw_reset();
    // local loopback: TxD held high, the receiver hears the transmitter
    setup_a(0x13, 0x87, 0xcc, RXEN | TXEN);
    x1(5);
    mark();
    wr(THRA, 0x5c);
    qa(std::vector<uint8_t>(1200, 0));     // the real RxDA pin: ignored
    x1(1200);
    ck("local loop: TxDA held high", find(lga, 0, 0) < 0);
    ckv("... the character comes back in RHR", rd(RHRA), 0x5c);
    ckv("... and nothing from the RxDA pin", peek(SRA) & (RXRDY | RB), 0);
    // auto echo: received data goes out on TxDA; TxRDY/TxEMT inactive
    setup_a(0x13, 0x47, 0xcc, RXEN | TXEN);
    ckv("auto echo, transmitter enabled: TxRDY and TxEMT inactive", peek(SRA) & (TXRDY | TXEMT), 0);
    mark();
    qa_idle(10);
    std::vector<uint8_t> f = frame(0x13, 0xb4, 96, 96);
    qa(f);
    x1(10 + f.size() + 50);
    long s = find(lga, 0, 0);
    // reclocked on the receive 16X clock: each edge 1..6 X1 late
    bool same = s >= 10 && s <= 10 + 6;
    for (size_t i = 0; same && i < f.size(); i++) {
        size_t k = i / 96, o = i % 96;
        if (o < 8) continue;               // around an edge
        same = lga[s + i] == f[k * 96];
    }
    ck("auto echo: the received character reappears on TxDA", same);
    ckv("... and is received normally", rd(RHRA), 0xb4);
    // remote loopback: echoed, not given to the CPU
    setup_a(0x13, 0xc7, 0xcc, RXEN);
    mark();
    qa_idle(10);
    qa(frame(0x13, 0x4b, 96, 96, true));   // a parity error too (none here: 8N)
    x1(10 + 1100);
    ck("remote loop: echoed on TxDA", find(lga, 0, 0) >= 10);
    ckv("... not received by the CPU", peek(SRA) & (RXRDY | 0xf0), 0);
    // back to normal
    setup_a(0x13, 0x07, 0xcc, RXEN | TXEN);
    qa_idle(10); qa(frame(0x13, 0x12, 96, 96));
    x1(1100);
    ckv("normal again", rd(RHRA), 0x12);
}

static void test_ext_clocks() {
    printf("external 1X and 16X clocks on IP3..IP6 (p. 2-191, p. 2-198)\n");
    hw_reset();
    // channel A transmitter on IP3 1X (CSRA[3:0] = 1111): data changes on
    // the FALLING edge of TxCA; receiver on IP4 1X (1111): sampled on the
    // RISING edge of RxCA. Clock period 8 X1: low 4, high 4.
    setup_a(0x13, 0x07, 0xff, RXEN | TXEN);
    mark();
    wr(THRA, 0x96);
    // drive IP3 and IP4 together and the bits on RxDA, each bit 8 X1,
    // changing while the clock is low (just after its falling edge)
    uint8_t rv = 0xa6;
    std::vector<uint8_t> rb = {1, 1, 0};
    for (int i = 0; i < 8; i++) rb.push_back((rv >> i) & 1);
    rb.push_back(1); rb.push_back(1); rb.push_back(1);
    // RxDA changes two X1 after each falling edge, so a receiver sampling
    // on the falling edge reads every bit one clock late; and RxCA (IP4)
    // stops, high, right after the rising edge that samples the stop bit,
    // so only a receiver on the rising edge has finished the character.
    // TxCA (IP3) runs on for the transmitter.
    rb.resize(12);                        // idle, idle, start, 8 data, stop
    rqa.push_back(1); rqa.push_back(1);
    for (size_t k = 0; k < 24; k++) {
        uint8_t d = k < rb.size() ? rb[k] : 1;
        for (int j = 0; j < 8; j++) {
            uint8_t clkl = j < 4 ? 0 : 1;
            uint8_t ip4 = k < rb.size() ? clkl : 1;
            ipq.push_back((uint8_t)((0x7f & ~0x18) | (clkl ? 0x08 : 0) | (ip4 ? 0x10 : 0)));
            rqa.push_back(d);
        }
    }
    x1(24 * 8 + 4);
    ckv("1X receive on IP4: the byte", rd(RHRA), rv);
    long s = find(lga, 0, 0);
    // every TxD change must be at a falling edge of IP3: X1 index 8k + 0
    bool at_fall = s >= 0;
    for (size_t i = 1; i < lga.size(); i++)
        if (lga[i] != lga[i - 1] && (i % 8) != 0) at_fall = false;
    ck("1X transmit on IP3: TxD changes only at TxCA's falling edges", at_fall);
    std::vector<uint8_t> fr = frame(0x13, 0x96, 8, 8);
    ck("... and carries 0x96, a bit per TxCA clock", match_at(lga, s, fr));
    // 16X external on IP4 (1110): a 16X clock of period 4 X1 -> 64 X1 a bit
    setup_a(0x13, 0x07, 0xee, RXEN | TXEN);
    for (int i = 0; i < 64 * 14; i++) {
        uint8_t c = (i % 4) < 2 ? 0 : 0x18;
        ipq.push_back((uint8_t)((0x7f & ~0x18) | c));
    }
    qa_idle(20);
    qa(frame(0x13, 0x3e, 64, 64));
    mark();
    wr(THRA, 0xc1);
    x1(64 * 14);
    ckv("16X receive on IP4 (64 X1 a bit): the byte", rd(RHRA), 0x3e);
    s = find(lga, 0, 0);
    ck("16X transmit on IP3: 64 X1 a bit", s >= 0 && match_at(lga, s, frame(0x13, 0xc1, 64, 64)));
    // channel B on IP5/IP6 1X
    setup_b(0x13, 0x07, 0xff, TXEN);
    mark();
    wr(THRB, 0x01);
    for (int i = 0; i < 16 * 8; i++) {       // IP5 only; IP6 stays high
        uint8_t c = (i % 8) < 4 ? 0 : 0x20;
        ipq.push_back((uint8_t)((0x7f & ~0x20) | c));
    }
    x1(16 * 8);
    s = find(lgb, 0, 0);
    ck("channel B 1X on IP5: 0x01, 8 X1 a bit", s >= 0 && match_at(lgb, s, frame(0x13, 0x01, 8, 8)));
    wr(CSRB, 0x00); wr(CSRA, 0x00);
    // the 1X transmitter's stop bits: MR2[3] = 1 is two (p. 2-198)
    setup_a(0x13, 0x08, 0xff, TXEN);
    mark();
    wr(THRA, 0x00);
    for (int i = 0; i < 26 * 8; i++) {
        uint8_t c = (i % 8) < 4 ? 0 : 0x08;
        ipq.push_back((uint8_t)((0x7f & ~0x08) | c));
    }
    x1(16);                                // the first has gone to the shift register
    wr(THRA, 0x00);
    x1(26 * 8 - 16);
    s = find(lga, 0, 0);
    long e = s >= 0 ? find(lga, s, 1) : -1;
    long n = e >= 0 ? find(lga, e, 0) : -1;
    ckv("1X, MR2[3] = 1: two stop bits (16 X1) between back-to-back characters",
       (unsigned)((e - s) << 8 | (n - e)), 72 << 8 | 16);
}

static void test_multidrop() {
    printf("multidrop (wake-up) mode (p. 2-194, p. 2-199)\n");
    hw_reset();
    // receiver disabled: only address characters (A/D = 1) are loaded,
    // with the A/D bit in the parity error position
    setup_a(0x1b, 0x07, 0xcc, 0);
    qa_idle(10);
    qa(frame(0x1b, 0x10, 96, 96));         // data (A/D = 0)
    qa(frame(0x1f, 0x21, 96, 96));         // address (A/D = 1)
    qa(frame(0x1b, 0x32, 96, 96));         // data
    x1(10 + 1056 * 3 + 20);
    ckv("disabled, multidrop: only the address character", peek(SRA) & (RXRDY | FFULL | PE), RXRDY | PE);
    ckv("... data bits", rd(RHRA), 0x21);
    ck("... the data characters were discarded", !(peek(SRA) & RXRDY));
    // enabled: all characters, A/D bit in SR[5]
    wr(CRA, RXEN);
    qa_idle(10);
    qa(frame(0x1b, 0x43, 96, 96));
    qa(frame(0x1f, 0x54, 96, 96));
    x1(10 + 1056 * 2 + 20);
    ckv("enabled: data character, SR[5] = A/D 0", (peek(SRA) & PE) | rd(RHRA) << 8, 0x43 << 8);
    ckv("... address character, SR[5] = A/D 1", (peek(SRA) & PE) | rd(RHRA) << 8, PE | 0x54 << 8);
}

static void test_two_channels() {
    printf("two channels at once, different rates (p. 2-193)\n");
    hw_reset();
    setup_a(0x13, 0x07, 0xbb, RXEN | TXEN);   // 9600
    setup_b(0x13, 0x07, 0x55, RXEN | TXEN);   // 600: 16X = X1/384, bit 6144
    x1(5);
    mark();
    wr(THRA, 0x3a);
    wr(THRB, 0xa3);
    qa_idle(1000); qa(frame(0x13, 0x77, 384, 384));
    qb(std::vector<uint8_t>(1000, 1)); qb(frame(0x13, 0x88, 6144, 6144));
    x1(1000 + 6144 * 11);
    long sa = find(lga, 0, 0), sb = find(lgb, 0, 0);
    ck("A transmits at 9600", match_at(lga, sa, frame(0x13, 0x3a, 384, 384)));
    ck("B transmits at 600 at the same time", match_at(lgb, sb, frame(0x13, 0xa3, 6144, 6144)));
    ckv("A received", rd(RHRA), 0x77);
    ckv("B received", rd(RHRB), 0x88);
}

static void test_bus() {
    printf("bus (p. 2-190, Table 1 p. 2-195)\n");
    hw_reset();
    top->cs = 1; top->rw = 1; top->addr = 1; top->eval();
    ck("selected read: dout_oe", top->dout_oe == 1);
    top->rw = 0; top->eval();
    ck("selected write: no dout_oe", top->dout_oe == 0);
    top->cs = 0; top->rw = 1; top->eval();
    ck("not selected: no dout_oe", top->dout_oe == 0);
    // an access without the strobe does nothing
    wr(MRA, 0x13); wr(MRA, 0x07);
    wr(CRA, C_PTR);
    top->cs = 1; top->rw = 1; top->addr = MRA; top->eval();
    clk1();
    ckv("MR read without stb does not move the pointer", rd(MRA), 0x13);
    top->cs = 1; top->rw = 0; top->addr = CTLR; top->din = 0x99; top->eval();
    clk1();
    top->cs = 0;
    // write-only registers: CSR at 1 reads SR, ACR at 4 reads IPCR, IMR at 5 reads ISR
    wr(IMR, 0xff);
    ck("address 5 reads ISR, not the IMR written", peek(ISR) != 0xff);
    wr(CSRA, 0xbb);
    ck("address 1 reads SR, not the CSR written", peek(SRA) != 0xbb);
    // a write with cs low does nothing
    top->cs = 0; top->rw = 0; top->addr = SETOP; top->din = 0xff; top->stb = 1;
    clk1();
    ckv("write strobe without chip select: OPR unchanged", top->op, 0xff);
    // CTUR/CTLR are write-only: 6 and 7 read the counter
    wr(ACR, 0x30); wr(CTUR, 0x12); wr(CTLR, 0x34);
    rd(START);
    rd(STOP);
    ckv("6/7 read the count the start loaded (0x1234)", (unsigned)(peek(CTU) << 8 | peek(CTL)), 0x1234);
    // address 0xD write is OPCR, read is the input port
    wr(OPCR, 0x04);
    ck("address D write is OPCR (OP3 open collector)", top->op_od == 0x08);
    wr(OPCR, 0x00);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vscn2681;
    top->rxda = 1; top->rxdb = 1; top->ip = 0x7f;

    test_reset();
    test_mr_pointer();
    test_tx_rates();
    test_tx_formats();
    test_tx_status_and_enable();
    test_tx_cmds();
    test_rx_basic();
    test_rx_sampling();
    test_rx_wrong_rate();
    test_fifo_overrun();
    test_rx_errors();
    test_rx_enable();
    test_ct();
    test_ip_change();
    test_isr_imr();
    test_opr_opcr();
    test_rts_cts();
    test_channel_modes();
    test_ext_clocks();
    test_multidrop();
    test_two_channels();
    test_bus();

    printf("tb_scn2681: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
