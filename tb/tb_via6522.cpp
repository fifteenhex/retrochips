// tb_via6522.cpp - the 6522 core, checked against the datasheet.
//
//     make check-via6522
//
// Every expectation below is derived from the R6522 data sheet (Rockwell
// document 29000 D47, 1978) and written out where it is used, so a
// failure says which statement of the data sheet the core contradicts.
// None of the numbers was obtained by running the core and copying what
// it did.
//
// Reads come in two kinds. `rd()` is a bus read: it happens on a PHI2
// tick and has the register's side effects. `peek()` looks at the read
// value with CS low, so it has none -- which is how a counter can be
// followed tick by tick without the reads disturbing the flags.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vvia6522.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vvia6522 *top;
static int fails, checks;

enum { ORB = 0, ORA = 1, DDRB = 2, DDRA = 3, T1CL = 4, T1CH = 5, T1LL = 6,
       T1LH = 7, T2CL = 8, T2CH = 9, SR = 10, ACR = 11, PCR = 12, IFR = 13,
       IER = 14, ORA_NH = 15 };
enum { I_CA2 = 1, I_CA1 = 2, I_SR = 4, I_CB2 = 8, I_CB1 = 16, I_T2 = 32,
       I_T1 = 64, I_ANY = 128 };

static const int DIV = 4;  // core clocks per PHI2 period

// The world outside the chip. Undriven pins read as these.
static uint8_t ext_pa = 0xff, ext_pb = 0xff;
static uint8_t pa_force = 0, pb_force = 0;  // bits held by the outside
static int ext_ca1 = 1, ext_ca2 = 1, ext_cb1 = 1, ext_cb2 = 1;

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

// The chip wins on the bits it drives unless the outside forces them.
static void resolve() {
    uint8_t da = top->pa_oe & ~pa_force, db = top->pb_oe & ~pb_force;
    top->pa_in = (top->pa_out & da) | (ext_pa & ~da);
    top->pb_in = (top->pb_out & db) | (ext_pb & ~db);
    top->ca1 = ext_ca1;
    top->ca2_in = top->ca2_oe ? top->ca2_out : ext_ca2;
    top->cb1_in = top->cb1_oe ? top->cb1_out : ext_cb1;
    top->cb2_in = top->cb2_oe ? top->cb2_out : ext_cb2;
}

static void clk(bool tick) {
    top->phi2_en = tick;
    resolve();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->phi2_en = 0;
    top->cs = 0;
    resolve();
    top->eval();
}

// One PHI2 period; the tick is its first core clock.
static void phi2(int n = 1) {
    for (int i = 0; i < n; i++) {
        clk(true);
        for (int j = 1; j < DIV; j++) clk(false);
    }
}

static uint8_t peek(int r) {
    top->cs = 0; top->rs = r; resolve(); top->eval();
    return top->dout;
}
static uint8_t rd(int r) {
    top->cs = 1; top->rw = 1; top->rs = r; resolve(); top->eval();
    uint8_t v = top->dout;
    clk(true);
    for (int j = 1; j < DIV; j++) clk(false);
    return v;
}
static void wr(int r, uint8_t v) {
    top->cs = 1; top->rw = 0; top->rs = r; top->din = v;
    clk(true);
    for (int j = 1; j < DIV; j++) clk(false);
}
static unsigned t1() { return peek(T1CL) | peek(T1CH) << 8; }
static unsigned t2() { return peek(T2CL) | peek(T2CH) << 8; }

static void reset() {
    top->rst = 1;
    phi2(3);
    top->rst = 0;
    phi2(2);
}

// ---------------------------------------------------------------------

static void test_reset_and_registers() {
    printf("registers\n");
    reset();
    ckv("DDRA cleared by reset", peek(DDRA), 0);
    ckv("DDRB cleared by reset", peek(DDRB), 0);
    ckv("ACR cleared by reset", peek(ACR), 0);
    ckv("PCR cleared by reset", peek(PCR), 0);
    ckv("IFR cleared by reset", peek(IFR), 0);
    ckv("IER reads with bit 7 set", peek(IER), 0x80);
    ck("/IRQ released after reset", !top->irq_pull);

    // Eleven read/write registers hold eleven different values: a
    // decode that aliased any two of them fails here.
    wr(DDRA, 0x11); wr(DDRB, 0x22); wr(T1LL, 0x33); wr(T1LH, 0x44);
    wr(T2CL, 0x55); wr(SR, 0x66); wr(ACR, 0x01); wr(PCR, 0x0e);
    ckv("DDRA holds its value", peek(DDRA), 0x11);
    ckv("DDRB holds its value", peek(DDRB), 0x22);
    ckv("T1L-L holds its value", peek(T1LL), 0x33);
    ckv("T1L-H holds its value", peek(T1LH), 0x44);
    ckv("SR holds its value", peek(SR), 0x66);
    ckv("ACR holds its value", peek(ACR), 0x01);
    ckv("PCR holds its value", peek(PCR), 0x0e);
    // T1C-L write goes to the latch, not the counter.
    wr(T1CL, 0x77);
    ckv("T1C-L write lands in T1L-L", peek(T1LL), 0x77);

    // "/RES clears all internal registers except T1, T2 and SR."
    reset();
    ckv("reset leaves the T1 latch alone", peek(T1LL), 0x77);
    ckv("reset leaves SR alone", peek(SR), 0x66);
    ckv("reset clears DDRA", peek(DDRA), 0);
}

static void test_ports() {
    printf("ports\n");
    reset();
    // Port A reads the PINS, whatever the direction.
    wr(DDRA, 0xf0); wr(ORA, 0xa5);
    ckv("PA drives ORA on output bits", top->pa_out & top->pa_oe, 0xa0);
    pa_force = 0x80; ext_pa = 0x0f;   // outside holds PA7 low
    phi2(3);
    ckv("IRA reads the pin level, not ORA", peek(ORA), 0x2f);
    pa_force = 0; ext_pa = 0xff;
    // Port B reads ORB on output bits even when the pin disagrees.
    wr(DDRB, 0x0f); wr(ORB, 0x05);
    pb_force = 0x0f; ext_pb = 0xf0;   // outside holds PB3..0 at 0
    phi2(3);
    ckv("IRB reads ORB on output bits, pins on inputs", peek(ORB), 0xf5);
    pb_force = 0; ext_pb = 0xff;
    // The pins are read DURING the cycle, not as of the last tick: a
    // change two core clocks old (the metastability flops) shows on a
    // read before any PHI2 tick has passed. (Data sheet: IRA "reflects
    // the levels on the PA lines" when read.)
    wr(DDRA, 0x00);
    ext_pa = 0x96; clk(false); clk(false);
    ckv("port A read sees a pin change before the next tick", peek(ORA), 0x96);
    ext_pb = 0x69; clk(false); clk(false);
    ckv("port B read sees a pin change before the next tick", peek(ORB) & ~peek(DDRB) & 0xf0, 0x60);
    ext_pa = 0xff; ext_pb = 0xff; phi2(3);
    // Register F is port A too.
    phi2(3);
    ckv("register F reads port A", peek(ORA_NH), peek(ORA));
    wr(ORA_NH, 0x5a);
    ckv("register F writes ORA", top->pa_out, 0x5a);
}

static void test_timer1() {
    printf("timer 1\n");
    reset();
    const unsigned N = 10;
    wr(T1LL, N); wr(T1CH, 0);
    // After the write tick the counter holds N and decrements once per
    // tick: N, N-1, ... 0, then FFFF with IFR6 set on that tick.
    bool seq = true;
    for (unsigned k = 0; k <= N; k++) {
        if (t1() != N - k) seq = false;
        if (k <= N && (peek(IFR) & I_T1)) seq = false;
        phi2();
    }
    ck("T1 counts N..0, one per PHI2, flag still clear", seq);
    ckv("T1 shows FFFF one tick after 0", t1(), 0xffff);
    ck("IFR6 sets on the 0->FFFF tick (N+1 after the write)",
       peek(IFR) & I_T1);
    // One-shot: no second interrupt. Clear and run another full span.
    rd(T1CL);
    ck("reading T1C-L clears IFR6", !(peek(IFR) & I_T1));
    phi2(0x10010);
    ck("one-shot mode does not interrupt again", !(peek(IFR) & I_T1));
    ckv("one-shot counter keeps counting down past FFFF",
        t1() != 0xffff, 1);

    // Free-running: period N+2.
    wr(ACR, 0x40);
    wr(T1CH, 0);
    int first = -1, second = -1;
    for (int k = 1; k < 40 && second < 0; k++) {
        phi2();
        if (peek(IFR) & I_T1) {
            if (first < 0) first = k; else second = k;
            rd(T1CL);
            k++;  // that read was a tick too
        }
    }
    ckv("free-running: first interrupt N+1 ticks after the write",
        first, N + 1);
    ckv("free-running: next interrupt N+2 ticks later", second - first, N + 2);

    // Writing T1L-H clears IFR6 without loading the counter.
    phi2(30);
    ck("free-running flag set again", peek(IFR) & I_T1);
    unsigned before = t1();
    wr(T1LH, 0);
    ck("writing T1L-H clears IFR6", !(peek(IFR) & I_T1));
    ck("writing T1L-H does not load the counter", t1() != N || before == N + 1);

    // PB7: one-shot drives low on the T1C-H write, high on timeout.
    reset();
    wr(ACR, 0x80); wr(T1LL, 4); wr(T1CH, 0);
    ck("ACR7 makes PB7 an output regardless of DDRB", top->pb_oe & 0x80);
    ckv("one-shot PB7 low after T1C-H write", top->pb_out >> 7, 0);
    phi2(4);
    ckv("one-shot PB7 still low at count 0", top->pb_out >> 7, 0);
    phi2(1);
    ckv("one-shot PB7 high at timeout", top->pb_out >> 7, 1);
    // Free-running: PB7 inverts at each timeout.
    wr(ACR, 0xc0); wr(T1CH, 0);
    int toggles = 0, last = top->pb_out >> 7;
    for (int k = 0; k < 4 * 6 + 2; k++) {
        phi2();
        if ((top->pb_out >> 7) != last) { toggles++; last = top->pb_out >> 7; }
    }
    ckv("free-running PB7 toggles once per N+2 ticks", toggles, 4);
}

static void test_timer2() {
    printf("timer 2\n");
    reset();
    const unsigned N = 7;
    wr(T2CL, N); wr(T2CH, 0);
    bool seq = true;
    for (unsigned k = 0; k <= N; k++) {
        if (t2() != N - k) seq = false;
        if (peek(IFR) & I_T2) seq = false;
        phi2();
    }
    ck("T2 counts N..0 one per PHI2", seq);
    ck("IFR5 sets on the 0->FFFF tick", peek(IFR) & I_T2);
    rd(T2CL);
    ck("reading T2C-L clears IFR5", !(peek(IFR) & I_T2));
    phi2(0x10010);
    ck("T2 interrupts once per load", !(peek(IFR) & I_T2));
    wr(T2CH, 0);
    ck("writing T2C-H clears IFR5 and rearms", !(peek(IFR) & I_T2));

    // Pulse counting: ACR5 = 1 counts falling edges on PB6.
    reset();
    wr(ACR, 0x20); wr(T2CL, 3); wr(T2CH, 0);
    phi2(20);
    ckv("pulse mode does not count PHI2", t2(), 3);
    for (int i = 0; i < 2; i++) {
        ext_pb = 0xbf; phi2(3); ext_pb = 0xff; phi2(3);
    }
    ckv("two PB6 pulses count 3 -> 1", t2(), 1);
    ck("no interrupt before zero", !(peek(IFR) & I_T2));
    ext_pb = 0xbf; phi2(3); ext_pb = 0xff; phi2(3);
    ckv("third pulse reaches zero", t2(), 0);
    ck("IFR5 sets when the pulse count reaches zero", peek(IFR) & I_T2);
    ext_pb = 0xff;
}

static void test_interrupts() {
    printf("interrupt logic\n");
    reset();
    wr(T1LL, 2); wr(T1CH, 0);
    phi2(5);
    ck("flag sets with IER clear", peek(IFR) & I_T1);
    ck("IFR7 clear while no enabled flag", !(peek(IFR) & I_ANY));
    ck("/IRQ not pulled while masked", !top->irq_pull);
    wr(IER, 0x80 | I_T1);
    ckv("IER set: bit 7 = 1 sets the named bits", peek(IER), 0x80 | I_T1);
    ck("IFR7 follows an enabled flag", peek(IFR) & I_ANY);
    ck("/IRQ pulled once enabled", top->irq_pull);
    wr(IER, 0x80 | I_CA1);
    ckv("IER set leaves bits it does not name", peek(IER), 0x80 | I_T1 | I_CA1);
    wr(IER, 0x00 | I_CA1);
    ckv("IER clear leaves bits it does not name", peek(IER), 0x80 | I_T1);
    wr(IER, 0x00 | I_T1);
    ckv("IER clear: bit 7 = 0 clears the named bits", peek(IER), 0x80);
    ck("/IRQ released when disabled", !top->irq_pull);
    wr(IER, 0xff);
    wr(IFR, I_T1);
    ck("writing 1 to an IFR bit clears it", !(peek(IFR) & I_T1));
    ck("/IRQ released when the flag clears", !top->irq_pull);
}

static void test_ca_cb() {
    printf("control lines\n");
    reset();
    // CA1 negative edge (PCR0 = 0).
    ext_ca1 = 0; phi2(3);
    ck("CA1 falling edge sets IFR1 (PCR0=0)", peek(IFR) & I_CA1);
    rd(ORA_NH);
    ck("reading register F leaves IFR1 set", peek(IFR) & I_CA1);
    rd(ORA);
    ck("reading ORA clears IFR1", !(peek(IFR) & I_CA1));
    ext_ca1 = 1; phi2(3);
    ck("CA1 rising edge ignored (PCR0=0)", !(peek(IFR) & I_CA1));
    wr(PCR, 0x01);
    ext_ca1 = 0; phi2(3);
    ck("CA1 falling edge ignored (PCR0=1)", !(peek(IFR) & I_CA1));
    ext_ca1 = 1; phi2(3);
    ck("CA1 rising edge sets IFR1 (PCR0=1)", peek(IFR) & I_CA1);
    wr(ORA, 0);
    ck("writing ORA clears IFR1", !(peek(IFR) & I_CA1));

    // CA2 input, negative edge, cleared by ORA access (mode 000).
    wr(PCR, 0x00);
    ext_ca2 = 0; phi2(3);
    ck("CA2 falling edge sets IFR0 (mode 000)", peek(IFR) & I_CA2);
    rd(ORA);
    ck("ORA access clears IFR0 (mode 000)", !(peek(IFR) & I_CA2));
    ext_ca2 = 1; phi2(3);
    // Independent (mode 001): the access does not clear it.
    wr(PCR, 0x02);
    ext_ca2 = 0; phi2(3);
    rd(ORA);
    ck("ORA access leaves IFR0 set (independent)", peek(IFR) & I_CA2);
    wr(IFR, I_CA2);
    ext_ca2 = 1; phi2(3);
    // Positive edge (mode 010).
    wr(PCR, 0x04);
    ext_ca2 = 0; phi2(3);
    ck("CA2 falling edge ignored (mode 010)", !(peek(IFR) & I_CA2));
    ext_ca2 = 1; phi2(3);
    ck("CA2 rising edge sets IFR0 (mode 010)", peek(IFR) & I_CA2);

    // CA2 handshake output (100): low on ORA read or write, high again
    // on the CA1 active edge.
    wr(PCR, 0x08);
    ck("CA2 is an output in mode 100", top->ca2_oe);
    ckv("CA2 idles high", top->ca2_out, 1);
    rd(ORA);
    ckv("CA2 low after ORA read (handshake)", top->ca2_out, 0);
    phi2(5);
    ckv("CA2 stays low until CA1", top->ca2_out, 0);
    ext_ca1 = 0; phi2(3); ext_ca1 = 1; phi2(1);
    ckv("CA2 high after CA1 active edge", top->ca2_out, 1);
    // Pulse output (101): low for one cycle after an ORA access.
    wr(PCR, 0x0a);
    wr(ORA, 0x12);
    ckv("CA2 pulse: low in the cycle after the ORA write", top->ca2_out, 0);
    phi2(1);
    ckv("CA2 pulse: high one cycle later", top->ca2_out, 1);
    wr(PCR, 0x0c);
    ckv("CA2 manual low (110)", top->ca2_out, 0);
    wr(PCR, 0x0e);
    ckv("CA2 manual high (111)", top->ca2_out, 1);

    // CB2 handshake responds to ORB WRITES only.
    wr(PCR, 0x80);
    rd(ORB);
    ckv("CB2 handshake ignores an ORB read", top->cb2_out, 1);
    wr(ORB, 0);
    ckv("CB2 low after an ORB write", top->cb2_out, 0);
    ext_cb1 = 0; phi2(3); ext_cb1 = 1; phi2(1);
    ckv("CB2 high after CB1 active edge", top->cb2_out, 1);
    ck("CB1 falling edge set IFR4", peek(IFR) & I_CB1);
    rd(ORB);
    ck("ORB access clears IFR4", !(peek(IFR) & I_CB1));

    // Input latching on port A (ACR0).
    reset();
    wr(ACR, 0x01);
    ext_pa = 0x3c; phi2(3);
    ext_ca1 = 0; phi2(3);
    ext_pa = 0xc3; phi2(3);
    ckv("ACR0: IRA returns PA as of the CA1 edge", peek(ORA), 0x3c);
    wr(ACR, 0x00);
    ckv("latch off: IRA returns the pins", peek(ORA), 0xc3);
    ext_ca1 = 1; ext_pa = 0xff; phi2(3);
    // Port B latching on CB1 (ACR1).
    wr(ACR, 0x02);
    ext_pb = 0x5a; phi2(3);
    ext_cb1 = 0; phi2(3);
    ext_pb = 0xa5; phi2(3);
    ckv("ACR1: IRB returns PB as of the CB1 edge", peek(ORB), 0x5a);
    ext_cb1 = 1; ext_pb = 0xff; phi2(3);
}

static void test_shift() {
    printf("shift register\n");
    reset();
    // Mode 7: shift out under external CB1. MSB first, a bit on each
    // falling edge, IFR2 after the eighth.
    wr(ACR, 0x1c); wr(SR, 0xb4);
    ck("mode 7: CB2 is an output", top->cb2_oe);
    ck("mode 7: CB1 is an input", !top->cb1_oe);
    unsigned got = 0;
    for (int i = 0; i < 8; i++) {
        if (i == 7) ck("no SR flag before the eighth edge", !(peek(IFR) & I_SR));
        ext_cb1 = 0; phi2(3);
        got = got << 1 | top->cb2_out;
        ext_cb1 = 1; phi2(3);
    }
    ckv("mode 7 shifts out MSB first", got, 0xb4);
    ck("mode 7 sets IFR2 after eight bits", peek(IFR) & I_SR);
    rd(SR);
    ck("reading SR clears IFR2", !(peek(IFR) & I_SR));

    // Mode 3: shift in under external CB1, CB2 sampled on rising edges.
    wr(ACR, 0x0c); rd(SR);
    const unsigned in = 0x96;
    for (int i = 7; i >= 0; i--) {
        ext_cb2 = (in >> i) & 1;
        ext_cb1 = 0; phi2(3);
        ext_cb1 = 1; phi2(3);
    }
    ckv("mode 3 shifts in MSB first on CB1 rising edges", peek(SR), in);
    ck("mode 3 sets IFR2 after eight bits", peek(IFR) & I_SR);
    ext_cb2 = 1;

    // Mode 6: shift out at PHI2 rate. CB1 is the clock: low for one
    // tick, high for one, eight times, then it stays high.
    reset();
    wr(ACR, 0x18); wr(SR, 0xc5);
    ck("mode 6: CB1 is an output", top->cb1_oe);
    int falls = 0, lastc = top->cb1_out; got = 0;
    for (int k = 0; k < 40; k++) {
        phi2();
        if (lastc && !top->cb1_out) { falls++; got = got << 1 | top->cb2_out; }
        lastc = top->cb1_out;
    }
    ckv("mode 6 produces exactly eight clocks", falls, 8);
    ckv("mode 6 data on CB2, MSB first", got, 0xc5);
    ck("mode 6 sets IFR2", peek(IFR) & I_SR);
    ckv("CB1 idles high afterwards", top->cb1_out, 1);

    // Mode 2: shift in at PHI2 rate, sampling CB2.
    wr(ACR, 0x08);
    ext_cb2 = 0;
    rd(SR);
    phi2(20);
    ckv("mode 2 shifts eight zeros in", peek(SR), 0x00);
    ck("mode 2 sets IFR2", peek(IFR) & I_SR);
    ext_cb2 = 1;

    // Mode 5: shift out at the T2 rate. Each half clock is N+2 ticks.
    reset();
    const int N = 3;
    wr(T2CL, N); wr(ACR, 0x14); wr(SR, 0xff);
    int edges[4], ne = 0; lastc = top->cb1_out;
    // The low byte of T2 is a free-running divider; where it stands
    // when SR is written is not specified, so the first edge may take up
    // to 256 ticks. Only the spacing of later edges is checked.
    for (int k = 1; k < 600 && ne < 4; k++) {
        phi2();
        if (top->cb1_out != lastc) { edges[ne++] = k; lastc = top->cb1_out; }
    }
    ck("mode 5 produces clock edges", ne == 4);
    ckv("mode 5 half period is N+2 ticks", edges[2] - edges[1], N + 2);
    ckv("mode 5 half period is N+2 ticks (again)", edges[3] - edges[2], N + 2);
    // Mode 4 runs on with no interrupt.
    wr(ACR, 0x10); rd(SR);
    phi2(200);
    ck("mode 4 never sets IFR2", !(peek(IFR) & I_SR));
    int moves = 0; lastc = top->cb1_out;
    for (int k = 0; k < 20; k++) { phi2(); if (top->cb1_out != lastc) moves++; lastc = top->cb1_out; }
    ck("mode 4 is still clocking after 200 ticks", moves > 0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vvia6522;
    test_reset_and_registers();
    test_ports();
    test_timer1();
    test_timer2();
    test_interrupts();
    test_ca_cb();
    test_shift();
    top->final();
    delete top;
    printf("\ntb_via6522: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
