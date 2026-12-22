// tb_mc68901.cpp - the MC68901 core, checked against the data sheet.
//
//     make check-mc68901
//
// Every expectation is derived from Motorola's MC68901 data sheet ADI-984
// (January 1984; section and figure numbers below) or, where marked TS,
// the 1988 Technical Summary (M68000 Family Reference pp. 8-40..8-66),
// and written out where it is used. None was obtained by running the
// core and copying what it did. Where neither document settles something
// and a check tests the model's choice, the comment says UNVERIFIED
// (doc/mc68901.md lists them).
//
// Time: one XTAL cycle is one core clock with `xtal_en` set. A bus
// access is a core clock with `xtal_en` clear. The USART's TC and RC are
// pins driven here as square waves of a few core clocks.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc68901.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <functional>
#include <deque>
#include <vector>

static Vmc68901 *top;
static int fails, checks;

// register numbers, RS5..RS1 (Table 1-1)
enum { GPIP, AER, DDR, IERA, IERB, IPRA, IPRB, ISRA, ISRB, IMRA, IMRB, VR,
       TACR, TBCR, TCDCR, TADR, TBDR, TCDR, TDDR, SCR, UCR, RSR, TSR, UDR };
// interrupt channels (Table 3-1, Figure 3-4): bit in the A:B pair
enum { CH_I0 = 0, CH_I1, CH_I2, CH_I3, CH_TD, CH_TC, CH_I4, CH_I5, CH_TB,
       CH_TXERR, CH_TXE, CH_RXERR, CH_RXF, CH_TA, CH_I6, CH_I7 };
// RSR (Figure 6-3) and TSR (Figure 6-4)
enum { RSR_BF = 0x80, RSR_OE = 0x40, RSR_PE = 0x20, RSR_FE = 0x10,
       RSR_B = 0x08, RSR_FS = 0x08, RSR_CIP = 0x04, RSR_M = 0x04,
       RSR_SS = 0x02, RSR_RE = 0x01 };
enum { TSR_BE = 0x80, TSR_UE = 0x40, TSR_AT = 0x20, TSR_END = 0x10,
       TSR_B = 0x08, TSR_H = 0x04, TSR_L = 0x02, TSR_TE = 0x01 };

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

// ---- the USART's clock pins: TC = RC, a square wave -------------------
static int sclk_half = 0;   // core clocks per half period; 0 = stopped
static int sclk_ph;
static bool sclk_lvl;
// SO observer: called on every rising TC edge with the SO level
static std::function<void(bool)> on_tc_rise;
// bits for SI, one per clock period, changed on the falling edge as a
// synchronous transmitter would (divide-by-one needs SI in step with RC)
static std::deque<int> si_bits;

static void clk(bool x) {
    top->xtal_en = x;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->xtal_en = 0;
    top->acc = 0;
    top->iack = 0;
    top->ds_rise = 0;
    if (sclk_half) {
        if (++sclk_ph >= sclk_half) {
            sclk_ph = 0;
            sclk_lvl = !sclk_lvl;
            top->tc = sclk_lvl;
            top->rc = sclk_lvl;
            if (sclk_lvl && on_tc_rise) on_tc_rise(top->so);
            if (!sclk_lvl && !si_bits.empty()) {
                top->si = si_bits.front();
                si_bits.pop_front();
            }
        }
    }
    top->eval();
}
static void xtal(long n) { for (long i = 0; i < n; i++) clk(true); }
static void idle(long n) { for (long i = 0; i < n; i++) clk(false); }

static uint8_t peek(int a) {
    top->cs = 0; top->addr = a; top->eval();
    return top->dout;
}
static uint8_t rd(int a) {
    top->cs = 1; top->rw = 1; top->addr = a; top->acc = 1; top->eval();
    uint8_t v = top->dout;
    clk(false);
    top->cs = 0;
    return v;
}
static void wr(int a, uint8_t v) {
    top->cs = 1; top->rw = 0; top->addr = a; top->din = v; top->acc = 1;
    clk(false);
    top->cs = 0;
}
// the timer data registers read back the counter captured at the last
// rising edge of /DS (5.2.1): this is that edge
static void ds() { top->ds_rise = 1; clk(false); }
static uint8_t rd_timer(int a) { ds(); return rd(a); }

static uint16_t ipr() { return peek(IPRA) << 8 | peek(IPRB); }
static bool pend(int ch) { return (ipr() >> ch) & 1; }
static void enable(int ch) {
    if (ch >= 8) { wr(IERA, peek(IERA) | 1 << (ch - 8)); wr(IMRA, peek(IMRA) | 1 << (ch - 8)); }
    else         { wr(IERB, peek(IERB) | 1 << ch);       wr(IMRB, peek(IMRB) | 1 << ch); }
}
static void clear_ints() {
    wr(IERA, 0); wr(IERB, 0); wr(IMRA, 0); wr(IMRB, 0);
    wr(ISRA, 0); wr(ISRB, 0);
}
// a pin change: let it through the two synchronising flops
static void settle() { idle(3); }
static void gpip(uint8_t v) { top->gpip_in = v; settle(); }

static void por() {
    top->por = 1; idle(3); top->por = 0; idle(1);
}

// XTAL cycles until pred() holds, at most max; -1 if never
static long until(std::function<bool()> pred, long max) {
    for (long i = 0; i <= max; i++) {
        if (pred()) return i;
        clk(true);
    }
    return -1;
}
// core clocks (USART tests) until pred() holds
static long until_c(std::function<bool()> pred, long max) {
    for (long i = 0; i <= max; i++) {
        if (pred()) return i;
        clk(false);
    }
    return -1;
}
// one interrupt acknowledge: returns the vector (top->irq must be set)
static uint8_t iack() {
    top->eval();
    uint8_t v = top->vec;
    top->iack = 1;
    clk(false);
    return v;
}

// ---- serial line helpers --------------------------------------------
// TC = RC period, in core clocks
static int tcp() { return 2 * sclk_half; }
// drive SI for `bits` bit cells of `div` TC periods each
static void si_hold(bool lvl, int cells, int div) {
    top->si = lvl;
    idle((long)cells * div * tcp());
}
// one asynchronous character on SI: start, data LSB first, parity, stops
static void si_char(unsigned d, int nbits, int par, int stops, int div) {
    si_hold(0, 1, div);
    for (int i = 0; i < nbits; i++) si_hold((d >> i) & 1, 1, div);
    if (par >= 0) si_hold(par, 1, div);
    si_hold(1, stops, div);
}
static int odd_par(unsigned d, int n) {
    int ones = 0;
    for (int i = 0; i < n; i++) ones += (d >> i) & 1;
    return !(ones & 1);
}

// SO decoder: samples at TC rising edges, 16 per bit, mid-bit
struct Rx {
    void reset(int n, int p) { nbits = n; par = p; state = 0; chars.clear(); }
    int div = 16, nbits = 8, par = 0, stop_cells = 1;
    int state = 0, t = 0;
    std::vector<unsigned> chars;   // data | parity << 8 | stop << 9
    unsigned cur = 0;
    void feed(bool so) {
        if (state == 2) { if (so) state = 0; return; }   // wait for a mark
        if (state == 0) {
            if (!so) { state = 1; t = 0; cur = 0; }
            return;
        }
        t++;
        int half = div / 2;
        if (t < half || (t - half) % div) return;
        int k = (t - half) / div;     // 0 start, 1..n data, parity, stop
        if (k == 0) { if (so) state = 0; return; }
        if (k <= nbits) { cur |= (unsigned)so << (k - 1); return; }
        if (par && k == nbits + 1) { cur |= (unsigned)so << 8; return; }
        cur |= (unsigned)so << 9;
        chars.push_back(cur);
        state = so ? 0 : 2;
    }
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc68901;
    top->gpip_in = 0; top->tai = 0; top->tbi = 0;
    top->si = 1; top->tc = 0; top->rc = 0;
    por();

    // ================================================================
    printf("reset values (2.2.3; TS p. 8-46)\n");
    ckv("GPIP reads the input pins (all inputs after reset)", peek(GPIP), 0);
    gpip(0xA5);
    ckv("GPIP with every line an input reads the pins", peek(GPIP), 0xA5);
    ckv("DDR cleared: every line high impedance", top->gpip_oe, 0);
    ckv("VR cleared (TS: initialized to $00)", peek(VR), 0x00);
    ckv("IERA/IERB cleared", peek(IERA) | peek(IERB), 0);
    ckv("IMRA/IMRB cleared", peek(IMRA) | peek(IMRB), 0);
    ckv("timer outputs low", top->tao | top->tbo | top->tco | top->tdo, 0);
    ckv("RSR cleared (receiver disabled)", peek(RSR), 0);
    ckv("TSR: TE clear (transmitter disabled), END set", peek(TSR) & (TSR_TE | TSR_END), TSR_END);
    ck("SO high impedance after a device reset (TS p. 8-43)", !top->so_oe);
    ck("/IRQ negated", !top->irq);
    gpip(0);

    // ================================================================
    printf("register access (Table 1-1 and the register figures)\n");
    wr(AER, 0x5A);   ckv("AER read/write", peek(AER), 0x5A);
    wr(DDR, 0xC3);   ckv("DDR read/write", peek(DDR), 0xC3);
    wr(IERA, 0x81);  ckv("IERA read/write", peek(IERA), 0x81);
    wr(IERB, 0x42);  ckv("IERB read/write", peek(IERB), 0x42);
    wr(IMRA, 0x24);  ckv("IMRA read/write", peek(IMRA), 0x24);
    wr(IMRB, 0x18);  ckv("IMRB read/write", peek(IMRB), 0x18);
    wr(VR, 0xFF);    ckv("VR: V7-V4 and S; bits 2-0 read zero (Figure 3-2)", peek(VR), 0xF8);
    wr(TACR, 0xFF);  ckv("TACR: bits 7-5 read zero, the reset bit is not stored (Figure 5-3)", peek(TACR), 0x0F);
    wr(TBCR, 0xF5);  ckv("TBCR likewise", peek(TBCR), 0x05);
    wr(TCDCR, 0xFF); ckv("TCDCR: bits 7 and 3 read zero", peek(TCDCR), 0x77);
    wr(UCR, 0xFF);   ckv("UCR: bit 0 reads zero (Figure 6-2)", peek(UCR), 0xFE);
    wr(UCR, 0x00);   // 8-bit words
    wr(SCR, 0xA6);   ckv("SCR with 8-bit words keeps all eight bits", peek(SCR), 0xA6);
    wr(UCR, 0x60);   // 5-bit words
    wr(SCR, 0xFF);   ckv("SCR with 5-bit words: unused bits zeroed (6.1.2)", peek(SCR), 0x1F);
    wr(UCR, 0x64);   // 5-bit words, parity
    wr(SCR, 0xFF);   ckv("SCR with 5 bits and parity keeps the parity bit (6.1.2)", peek(SCR), 0x3F);
    wr(UCR, 0x20);   // 7-bit words
    wr(SCR, 0xFF);   ckv("SCR with 7-bit words", peek(SCR), 0x7F);
    wr(UCR, 0x40);   // 6-bit words
    wr(SCR, 0xFF);   ckv("SCR with 6-bit words", peek(SCR), 0x3F);
    ckv("no register at RS = 18 (reads zero, UNVERIFIED)", peek(0x18), 0);
    wr(TACR, 0); wr(TBCR, 0); wr(TCDCR, 0); wr(UCR, 0); wr(VR, 0);
    wr(AER, 0); wr(DDR, 0); clear_ints();
    ckv("a register is driven only on a read", (unsigned)top->dout_oe, 0);
    top->cs = 1; top->rw = 1; top->eval();
    ckv("dout_oe with cs and read", (unsigned)top->dout_oe, 1);
    top->cs = 0; top->eval();

    // ================================================================
    printf("GPIP port (4.2.1, 4.2.3)\n");
    wr(DDR, 0xF0);
    wr(GPIP, 0xA5);
    ckv("DDR drives the output enables", top->gpip_oe, 0xF0);
    ckv("the data register is what the output lines carry", top->gpip_out, 0xA5);
    gpip(0x3C);
    ckv("read: outputs from the data register, inputs from the pins", peek(GPIP), 0xAC);
    wr(DDR, 0); gpip(0);

    // ================================================================
    printf("GPIP interrupts (4.2.2, 3.3)\n");
    wr(AER, 0x01);                     // I0: rising edge
    wr(IERB, 0x01); wr(IMRB, 0x01);
    gpip(0x01);
    ck("I0 rising with AER=1 sets IPRB bit 0", pend(CH_I0));
    ck("and asserts /IRQ (enabled, unmasked)", top->irq);
    wr(IPRB, 0xFE);
    ck("writing 0 to the bit clears it (3.3.2)", !pend(CH_I0));
    ck("and negates /IRQ", !top->irq);
    gpip(0x00);
    ck("I0 falling with AER=1 does not interrupt", !pend(CH_I0));
    wr(AER, 0x00); idle(1);
    ck("AER 1->0 with the line low IS a transition (the note to 4.2.2)", pend(CH_I0));
    wr(IPRB, 0xFE);
    wr(AER, 0x01); idle(1);
    ck("AER 0->1 with the line low is not", !pend(CH_I0));
    wr(AER, 0x00); idle(1);
    wr(IPRB, 0xFE);
    gpip(0x01);
    ck("AER=0: the rising edge does not interrupt", !pend(CH_I0));
    gpip(0x00);
    ck("AER=0: the falling edge does", pend(CH_I0));
    wr(IPRB, 0xFF);
    ck("writing ones to IPR has no effect (3.3.2)", pend(CH_I0));
    wr(IMRB, 0x00);
    ck("masked: the pending bit stays (3.3.3)", pend(CH_I0));
    ck("but /IRQ is negated", !top->irq);
    gpip(0x01); gpip(0x00);
    ck("a masked channel still records an interrupt", pend(CH_I0));
    wr(IMRB, 0x01);
    ck("unmasked again, the pending interrupt requests", top->irq);
    wr(IERB, 0x00);
    ck("disabling a channel clears its pending bit (3.3.1)", !pend(CH_I0));
    gpip(0x01); gpip(0x00);
    ck("a disabled channel ignores interrupts", !pend(CH_I0));
    // every line, both registers
    wr(AER, 0xFF); wr(IERA, 0xC0); wr(IERB, 0xCF);
    gpip(0xFF);
    ckv("I7,I6 -> IPRA bits 7,6; I5,I4,I3..I0 -> IPRB bits 7,6,3..0 (Figure 3-4)",
        ipr(), 0xC0CF);
    wr(IPRA, 0); wr(IPRB, 0); gpip(0);
    // the output lines: their input buffer sees what they drive
    wr(DDR, 0x02); wr(GPIP, 0x02); idle(1);
    ck("an output line's own transition interrupts (UNVERIFIED)", pend(CH_I1));
    wr(GPIP, 0); wr(DDR, 0);
    clear_ints(); wr(IPRA, 0); wr(IPRB, 0); wr(AER, 0);

    // ================================================================
    printf("priority, vectors, end of interrupt (3.1, 3.4)\n");
    wr(VR, 0x40);                      // vectors $40..$4F, automatic EOI
    wr(AER, 0xFF);
    enable(CH_I0); enable(CH_I3); enable(CH_I7);
    gpip(0x89);                        // I7, I3, I0
    ck("three pending: /IRQ", top->irq);
    ckv("the vector is VR[7:4] and channel 15 (I7, highest)", top->vec, 0x4F);
    ckv("IACK passes $4F", iack(), 0x4F);
    ck("its pending bit is cleared", !pend(CH_I7));
    ckv("automatic EOI: no in-service bit (3.4.2)", peek(ISRA) | peek(ISRB), 0);
    ckv("next: I3 is channel 3", iack(), 0x43);
    ckv("then I0", iack(), 0x40);
    ck("/IRQ negated with nothing pending", !top->irq);
    gpip(0x00);
    wr(IPRA, 0); wr(IPRB, 0);
    // software EOI
    wr(VR, 0x58);                      // V = 5, S = 1
    gpip(0x08);                        // I3
    ckv("software EOI: vector $53", iack(), 0x53);
    ckv("and I3's in-service bit is set (3.4.3)", peek(ISRB), 0x08);
    ck("nothing else pending: /IRQ negated", !top->irq);
    gpip(0x00); gpip(0x01);            // I0: lower priority
    ck("a lower channel sets its pending bit", pend(CH_I0));
    ck("but may not request while I3 is in service", !top->irq);
    gpip(0x00); gpip(0x08);            // I3 again
    ck("the channel in service records a second interrupt", pend(CH_I3));
    ck("but makes no request until its in-service bit clears", !top->irq);
    gpip(0x00); gpip(0x80);            // I7: higher
    ck("a higher channel requests", top->irq);
    ckv("and is acknowledged over the one in service", iack(), 0x5F);
    ckv("both in service", (peek(ISRA) << 8) | peek(ISRB), 0x8008);
    ck("now nothing may request (I3 and I0 are below I7)", !top->irq);
    wr(ISRA, 0xFF);
    ckv("writing ones to ISR changes nothing (3.4.3)", peek(ISRA), 0x80);
    wr(ISRA, 0x7F);
    ckv("writing 0 clears I7's in-service bit", peek(ISRA), 0x00);
    ck("I3 is still in service, its second interrupt waits", !top->irq);
    wr(ISRB, 0xF7);
    ck("I3 in-service cleared: its pending interrupt requests", top->irq);
    ckv("and is passed first (above I0)", iack(), 0x53);
    wr(ISRB, 0xF7);
    ckv("then I0", iack(), 0x50);
    ckv("I0 in service", peek(ISRB), 0x01);
    wr(VR, 0x50);
    ckv("clearing S forces the in-service bits low (Figure 3-2)", peek(ISRB), 0x00);
    // an IACK with nothing to acknowledge changes nothing
    wr(VR, 0x58);
    top->iack = 1; clk(false);
    ckv("IACK with no request sets no in-service bit", peek(ISRA) | peek(ISRB), 0);
    gpip(0x00);
    // disabling does not touch the in-service bit (3.3.1)
    gpip(0x08);
    iack();
    wr(IERB, 0x00);
    ckv("disabling a channel leaves its in-service bit", peek(ISRB), 0x08);
    gpip(0x00);
    clear_ints(); wr(IPRA, 0); wr(IPRB, 0); wr(VR, 0); wr(AER, 0);

    // ================================================================
    printf("timers, delay mode (5.1.1, Figure 5-3)\n");
    // "if delay mode with a divide-by-10 prescaler is selected and the
    // timer data register is loaded with 100 (decimal), ... After 1,000
    // timer clocks, a time out pulse will be produced ... The output line
    // will complete one full period every 2,000 cycles of the timer clock."
    enable(CH_TA);
    wr(TADR, 100);
    wr(TACR, 0x02);
    long t = until([] { return pend(CH_TA); }, 2000);
    ckv("divide-by-10, data 100: the first time out after 1000 XTAL cycles", t, 1000);
    ck("TAO toggled high", top->tao);
    wr(IPRA, 0);
    t = until([] { return pend(CH_TA); }, 2000);
    ckv("and every 1000 after", t, 1000);
    ck("TAO low again: one period in 2000 cycles", !top->tao);
    wr(TACR, 0x10 | 0x02);
    ck("writing the reset bit holds TAO low (Figure 5-3)", !top->tao);
    wr(IPRA, 0);
    t = until([] { return pend(CH_TA); }, 2000);
    ck("TAO toggles again after the reset bit", top->tao && t == 1000);
    wr(TACR, 0x12);
    ck("the reset bit forces TAO low from high", !top->tao);
    wr(TACR, 0); clear_ints(); wr(IPRA, 0);
    // every prescaler, on timer D (5.1.1: data 01 times out on every
    // count pulse)
    {
        const int pre[8] = {0, 4, 10, 16, 50, 64, 100, 200};
        enable(CH_TD);
        wr(TDDR, 1);
        for (int m = 1; m < 8; m++) {
            wr(TCDCR, m);
            wr(IPRB, 0);
            until([] { return pend(CH_TD); }, 300);
            wr(IPRB, 0);
            long tt = until([] { return pend(CH_TD); }, 300);
            char msg[80];
            snprintf(msg, sizeof msg, "timer D mode %d: data 01 times out every %d XTAL", m, pre[m]);
            ckv(msg, tt, pre[m]);
        }
        wr(TCDCR, 0);
        clear_ints(); wr(IPRB, 0);
    }
    // timer C: the high field of TCDCR
    enable(CH_TC);
    wr(TCDR, 3);
    wr(TCDCR, 0x10);                   // C: divide by 4
    t = until([] { return pend(CH_TC); }, 100);
    ckv("timer C, divide-by-4, data 3: 12 XTAL", t, 12);
    ck("TCO toggled", top->tco);
    wr(TCDCR, 0); clear_ints(); wr(IPRB, 0);
    // data 00: 256 count pulses (5.1.1)
    enable(CH_TB);
    wr(TBDR, 0);
    wr(TBCR, 0x01);
    t = until([] { return pend(CH_TB); }, 2000);
    ckv("data 00: a time out every 256 count pulses (4 x 256)", t, 1024);
    ck("TBO toggled", top->tbo);
    wr(TBCR, 0); clear_ints(); wr(IPRA, 0);
    // writing the data register (5.2.1)
    wr(TADR, 50);
    ckv("stopped: the write loads the main counter too", rd_timer(TADR), 50);
    wr(TACR, 0x01);                    // divide by 4
    xtal(40);                          // ten count pulses
    ckv("ten count pulses later the counter reads 40", rd_timer(TADR), 40);
    wr(TADR, 7);
    ckv("written while running: the counter carries on (5.2.1)", rd_timer(TADR), 40);
    xtal(4);
    ckv("one more pulse: 39", rd_timer(TADR), 39);
    enable(CH_TA);
    t = until([] { return pend(CH_TA); }, 400);
    ckv("the time out comes after 39 pulses", t, 39 * 4);
    // the reload takes the new value: 7 pulses to the next one
    wr(IPRA, 0);
    t = until([] { return pend(CH_TA); }, 400);
    ckv("and then the new data, 7, sets the period", t, 28);
    // the capture: a read without a /DS edge returns the old capture
    ds();
    uint8_t c0 = rd(TADR);
    xtal(8);
    ckv("no /DS edge since: TADR still reads the old capture (5.2.1)", rd(TADR), c0);
    ds();
    ck("after a /DS edge it reads the counter", rd(TADR) != c0);
    // stopping: the counter holds, the prescaler residue is lost
    wr(TACR, 0);
    uint8_t held = rd_timer(TADR);
    xtal(100);
    ckv("stopped: the main counter is not affected", rd_timer(TADR), held);
    wr(TADR, 2);
    wr(IPRA, 0);
    xtal(2);                           // half a prescale period
    wr(TACR, 0);                       // (already stopped) -- start fresh:
    wr(TACR, 0x01);
    t = until([] { return pend(CH_TA); }, 100);
    ckv("restarted: a full 2 x 4 XTAL to the time out", t, 8);
    wr(TACR, 0x01);
    xtal(3);                           // three quarters of a prescale period
    wr(TACR, 0x00);
    wr(TACR, 0x01);                    // the residue is lost
    wr(IPRA, 0);
    t = until([] { return pend(CH_TA); }, 100);
    ckv("stop and start: the residue is lost, 8 XTAL again", t, 8);
    wr(TACR, 0); clear_ints(); wr(IPRA, 0);

    // ================================================================
    printf("timers A and B, event count and pulse width (5.1.2, 5.1.3)\n");
    wr(AER, 0x10);                     // TAI active high / rising
    wr(TADR, 3);
    wr(TACR, 0x08);                    // event count
    enable(CH_TA); enable(CH_I4);
    for (int i = 0; i < 2; i++) { top->tai = 1; xtal(4); top->tai = 0; xtal(4); }
    ckv("event count: two rising edges, counter 3 -> 1", rd_timer(TADR), 1);
    ck("no time out yet", !pend(CH_TA));
    top->tai = 1; xtal(4); top->tai = 0; xtal(4);
    ck("the third edge times out", pend(CH_TA));
    ckv("and reloads", rd_timer(TADR), 3);
    ck("event count mode does not route TAI to channel 6 (TS Figure 7)", !pend(CH_I4));
    gpip(0x10);
    ck("I4 still interrupts in event count mode (TS p. 8-50)", pend(CH_I4));
    gpip(0x00);
    wr(IPRA, 0); wr(IPRB, 0);
    wr(AER, 0x00);                     // falling edges count
    top->tai = 1; xtal(4); top->tai = 0; xtal(4);
    ckv("AER bit 4 = 0: the falling edge counts", rd_timer(TADR), 2);
    xtal(450);
    ckv("no count without edges (the prescaler is disabled)", rd_timer(TADR), 2);
    wr(TACR, 0); wr(IPRA, 0); wr(IPRB, 0);
    // pulse width: AER = 1, timer runs while TAI is high
    wr(AER, 0x10);
    wr(TADR, 200);
    wr(TACR, 0x09);                    // pulse width, divide by 4
    idle(1);                           // (entering the mode may interrupt)
    wr(IPRB, 0);
    xtal(40);
    ckv("pulse width: TAI inactive, the timer does not run", rd_timer(TADR), 200);
    // a pulse 40 XTAL cycles wide at divide-by-4 is 10 count pulses; the
    // measurement accuracy is +2 tCLK to -(tpsc + 4 tCLK) (7.8), i.e. the
    // indicated width is 32..42 cycles: 8 to 10 counts
    top->tai = 1;
    xtal(40);
    ck("the rising edge of TAI does not interrupt in pulse width mode", !pend(CH_I4));
    top->tai = 0;
    xtal(4);
    {
        int n = 200 - rd_timer(TADR);
        ck("a 40-cycle pulse measures 8..10 counts (7.8 accuracy)", n >= 8 && n <= 10);
    }
    ck("the falling edge (the opposite one) interrupts on channel 6 (5.1.2)", pend(CH_I4));
    {
        uint8_t v = rd_timer(TADR);
        xtal(40);
        ckv("TAI inactive: the count stays", rd_timer(TADR), v);
    }
    wr(IPRB, 0);
    gpip(0x10); gpip(0x00);
    ck("I4 does not interrupt in pulse width mode (TS Figure 7)", !pend(CH_I4));
    wr(TACR, 0);
    wr(TADR, 200);
    wr(AER, 0x00);                     // now active low
    wr(TACR, 0x09);
    wr(IPRB, 0);
    xtal(40);
    ckv("AER 0: the timer runs while TAI is low (10 counts in 40)", rd_timer(TADR), 190);
    wr(TACR, 0); wr(IPRB, 0); wr(IPRA, 0);
    // entering pulse width mode can itself interrupt (5.1.2 note)
    wr(AER, 0x10); gpip(0x00); top->tai = 0; xtal(3);
    wr(IPRB, 0);
    wr(TACR, 0x09); idle(1);
    ck("entering pulse width mode with TAI low and AER 1 interrupts (UNVERIFIED that it must)", pend(CH_I4));
    wr(TACR, 0); wr(IPRB, 0);
    // timer B: TBI and channel 3
    wr(AER, 0x08);
    wr(TBDR, 2); wr(TBCR, 0x08);
    enable(CH_TB); enable(CH_I3);
    top->tbi = 1; xtal(4);
    ckv("TBI rising counts with AER bit 3 = 1 (5.1.3)", rd_timer(TBDR), 1);
    top->tbi = 0; xtal(4);
    ckv("and its falling edge does not", rd_timer(TBDR), 1);
    wr(TBCR, 0); wr(TBDR, 2); wr(TBCR, 0x08);
    top->tbi = 1; xtal(4); top->tbi = 0; xtal(4);
    top->tbi = 1; xtal(4); top->tbi = 0; xtal(4);
    ck("timer B event count on TBI", pend(CH_TB));
    wr(TBCR, 0x09); wr(IPRB, 0);
    top->tbi = 1; xtal(8); top->tbi = 0; xtal(4);
    ck("timer B pulse width: TBI's falling edge on channel 3", pend(CH_I3));
    wr(TBCR, 0); clear_ints(); wr(IPRA, 0); wr(IPRB, 0); wr(AER, 0);

    // ================================================================
    printf("RESET pin (2.2.3)\n");
    wr(TADR, 0x5A); wr(TCDR, 0x33); wr(VR, 0x48); wr(DDR, 0xFF); wr(AER, 0xFF);
    wr(IERA, 0xFF); wr(IMRA, 0xFF); wr(TACR, 0x01); wr(TCDCR, 0x10);
    xtal(409);
    wr(TSR, TSR_H | TSR_TE);
    top->res = 1; idle(2); top->res = 0; idle(1);
    ckv("VR cleared", peek(VR), 0);
    ckv("DDR cleared", peek(DDR), 0);
    ckv("AER cleared", peek(AER), 0);
    ckv("IERA cleared", peek(IERA), 0);
    ckv("TACR cleared (timers stopped)", peek(TACR), 0);
    ckv("timer outputs low", top->tao | top->tbo | top->tco | top->tdo, 0);
    ckv("TSR: TE cleared, H kept (the TSR is not cleared)", peek(TSR) & (TSR_H | TSR_TE), TSR_H);
    ck("SO high impedance after the reset (TS p. 8-43)", !top->so_oe);
    // the data register kept $5A: the period after the next reload is
    // $5A count pulses
    enable(CH_TA);
    wr(TACR, 0x01);
    until([] { return pend(CH_TA); }, 2000);
    wr(IPRA, 0);
    t = until([] { return pend(CH_TA); }, 2000);
    ckv("TADR kept $5A across the reset: 90 x 4 XTAL", t, 360);
    wr(TACR, 0); clear_ints(); wr(IPRA, 0);
    wr(TSR, 0);

    // ================================================================
    printf("USART transmitter, asynchronous (6.3, Figure 6-4)\n");
    sclk_half = 2;                     // TC = RC period: 4 core clocks
    Rx rxd;
    on_tc_rise = [&](bool so) { rxd.feed(so); };
    wr(UCR, 0x88);                     // divide by 16, 8 bits, 1 stop, no parity
    enable(CH_TXE); enable(CH_TXERR);
    ckv("TSR after reset: BE set (nothing in the buffer)", peek(TSR) & TSR_BE, TSR_BE);
    ck("/TR asserted while the buffer is empty (2.1.8.2)", !top->tr_n);
    wr(UDR, 0x55);
    ck("writing UDR clears BE", !(peek(TSR) & TSR_BE));
    ck("/TR negated with the buffer full", top->tr_n);
    wr(TSR, TSR_H | TSR_TE);           // H = 1: SO high until it starts
    ck("TE set clears END (Figure 6-4)", !(peek(TSR) & TSR_END));
    ck("SO driven high by H until the first bit", top->so && top->so_oe);
    long c = until_c([] { return pend(CH_TXE); }, 4000);
    ck("the word moves to the shift register: BE and its interrupt", c > 0 && (peek(TSR) & TSR_BE));
    // "a one bit will always be transmitted prior to the word" (6.3):
    // H holds SO high for the first bit time and the one bit follows, so
    // the start bit cannot begin before two bit times
    ck("the start bit comes after the one bit (at least 2 x 16 TC)", c >= 2 * 16 * tcp());
    until_c([&] { return rxd.chars.size() >= 1; }, 2000);
    ckv("SO carries $55: start, 8 data LSB first, stop", rxd.chars.size() ? rxd.chars[0] : 999, 0x55 | 1 << 9);
    c = until_c([] { return pend(CH_TXERR); }, 400);
    ck("the word ends with the buffer empty: underrun (6.3)", c >= 0 && (peek(TSR) & TSR_UE));
    ck("SO marks after the underrun", top->so);
    rd(TSR);
    ck("reading the TSR clears UE", !(peek(TSR) & TSR_UE));
    wr(IPRA, 0);
    // back to back
    rxd.chars.clear();
    wr(UDR, 0x0F);
    until_c([] { return pend(CH_TXE); }, 2000);
    wr(UDR, 0xF0);
    wr(IPRA, 0);
    until_c([&] { return rxd.chars.size() >= 2; }, 4000);
    ckv("two words: the first", rxd.chars.size() > 0 ? rxd.chars[0] : 999, 0x0F | 1 << 9);
    ckv("and the second", rxd.chars.size() > 1 ? rxd.chars[1] : 999, 0xF0 | 1 << 9);
    until_c([] { return pend(CH_TXERR); }, 2000);
    rd(TSR); wr(IPRA, 0);
    // 7 bits, even parity, 2 stop bits
    rxd.chars.clear();
    rxd.nbits = 7; rxd.par = 1;
    wr(UCR, 0x80 | 0x20 | 0x18 | 0x04 | 0x02);
    wr(UDR, 0x53);                     // 1010011: four ones
    until_c([&] { return rxd.chars.size() >= 1; }, 4000);
    ckv("7 bits, even parity: $53 has four ones, parity bit 0",
        rxd.chars.size() ? rxd.chars[0] : 999, 0x53 | 0 << 8 | 1 << 9);
    rxd.chars.clear();
    wr(UCR, 0x80 | 0x20 | 0x18 | 0x04);  // odd parity
    wr(UDR, 0x53);
    until_c([&] { return rxd.chars.size() >= 1; }, 4000);
    ckv("odd parity: parity bit 1", rxd.chars.size() ? rxd.chars[0] : 999, 0x53 | 1 << 8 | 1 << 9);
    // stop bit length: two stop bits leave SO high for 2 x 16 TC
    {
        until_c([] { return pend(CH_TXERR); }, 4000);
        rd(TSR); wr(IPRA, 0);
        wr(UCR, 0x80 | 0x60 | 0x18);   // 5 bits, 2 stop bits
        rxd.reset(5, 0);
        wr(UDR, 0x00);
        until_c([] { return !top->so; }, 4000);      // start bit
        long low = until_c([] { return top->so; }, 4000);
        ckv("5 data bits of zero after the start: low for 6 x 16 TC", low, 6 * 16 * tcp());
        long high = until_c([] { return pend(CH_TXERR); }, 4000);
        ck("two stop bits: 2 x 16 TC to the underrun", high >= 2 * 16 * tcp() - 8 && high <= 2 * 16 * tcp() + 8);
        rd(TSR); wr(IPRA, 0);
    }
    // disabling (Figure 6-4 END, 6.3)
    wr(UCR, 0x88);
    rxd.reset(8, 0);
    wr(UDR, 0xC3);
    until_c([] { return pend(CH_TXE); }, 4000);
    wr(IPRA, 0);
    wr(TSR, TSR_H);                    // TE = 0 mid-word
    ck("TE cleared mid-word: END not set yet", !(peek(TSR) & TSR_END));
    c = until_c([] { return (peek(TSR) & TSR_END) != 0; }, 4000);
    ck("the word in progress is completed (6.3)", rxd.chars.size() == 1 && rxd.chars[0] == (0xC3 | 1 << 9));
    ck("then END sets, with a transmit-error interrupt", pend(CH_TXERR));
    ck("and no underrun", !(peek(TSR) & TSR_UE));
    wr(IPRA, 0);
    wr(UDR, 0x11);
    idle(16 * 16 * tcp());
    ck("disabled: a written word stays in the buffer", !(peek(TSR) & TSR_BE) && !pend(CH_TXE));
    wr(TSR, TSR_L);
    ck("disabled with L: SO driven low", !top->so && top->so_oe);
    wr(TSR, 0);
    ck("disabled with H = L = 0: SO high impedance", !top->so_oe);
    wr(TSR, TSR_TE);
    until_c([] { return pend(CH_TXE); }, 4000);
    wr(TSR, 0);
    until_c([] { return (peek(TSR) & TSR_END) != 0; }, 4000);
    wr(IPRA, 0);
    wr(TSR, TSR_TE);
    idle(4);
    wr(TSR, 0); idle(1);
    ck("disabled with nothing in progress: END at once", (peek(TSR) & TSR_END) != 0);
    wr(IPRA, 0);
    // break (6.3, TSR B)
    wr(TSR, TSR_H | TSR_TE);
    idle(3 * 16 * tcp());
    wr(TSR, TSR_H | TSR_TE | TSR_B);
    idle(4);
    ck("B with the shift register empty: SO low at once", !top->so);
    wr(IPRA, 0);
    until_c([] { return pend(CH_TXERR); }, 4000);
    wr(IPRA, 0);
    c = until_c([] { return pend(CH_TXERR); }, 4000);
    ckv("an interrupt at every character boundary: 10 x 16 TC (TS p. 8-55)",
        c, 10 * 16 * tcp() - 1);
    ck("the TSR is not affected by them (no UE)", !(peek(TSR) & TSR_UE));
    ck("SO still low", !top->so);
    wr(UDR, 0x81);
    idle(12 * 16 * tcp());
    ck("B set: BE cannot be set (Figure 6-4)", !(peek(TSR) & TSR_BE));
    wr(TSR, TSR_H | TSR_TE);           // end the break
    rxd.chars.clear();
    until_c([&] { return rxd.chars.size() >= 1; }, 8000);
    ckv("the word written during the break is sent after it", rxd.chars.size() ? rxd.chars[0] : 999, 0x81 | 1 << 9);
    until_c([] { return pend(CH_TXERR) && (peek(TSR) & TSR_UE); }, 4000);
    rd(TSR);
    wr(TSR, 0);
    until_c([] { return (peek(TSR) & TSR_END) != 0; }, 4000);
    clear_ints(); wr(IPRA, 0);

    // ================================================================
    printf("USART receiver, asynchronous (6.2, Figure 6-3)\n");
    wr(UCR, 0x88);
    enable(CH_RXF); enable(CH_RXERR);
    top->si = 1;
    si_char(0x3A, 8, -1, 1, 16);
    ck("receiver disabled (RE = 0): nothing received", !(peek(RSR) & RSR_BF));
    wr(RSR, RSR_RE);
    idle(64);
    si_char(0x3A, 8, -1, 1, 16);
    ck("a word: BF set", (peek(RSR) & RSR_BF) != 0);
    ck("buffer full interrupt on channel 12", pend(CH_RXF) && !pend(CH_RXERR));
    ck("/RR asserted with the buffer full (2.1.8.1)", !top->rr_n);
    ckv("UDR holds it", rd(UDR), 0x3A);
    ck("reading UDR clears BF (Figure 6-3)", !(peek(RSR) & RSR_BF));
    ck("/RR negated", top->rr_n);
    wr(IPRA, 0);
    // CIP while assembling
    top->si = 0;
    idle(6 * tcp());
    ck("CIP set once a start bit is detected", (peek(RSR) & RSR_CIP) != 0);
    idle(10 * tcp());
    for (int i = 0; i < 8; i++) si_hold(1, 1, 16);
    si_hold(1, 1, 16);
    ck("CIP cleared at the end of the word", !(peek(RSR) & RSR_CIP));
    rd(UDR); wr(IPRA, 0);
    // a false start: low for two receiver clocks
    top->si = 0; idle(2 * tcp()); top->si = 1; idle(40 * tcp());
    ck("a low glitch of two clocks starts no word (6.1.1)", !(peek(RSR) & RSR_BF) && !(peek(RSR) & RSR_CIP));
    // parity: 7 bits even
    wr(UCR, 0x80 | 0x20 | 0x08 | 0x04 | 0x02);
    si_char(0x41, 7, 0, 1, 16);        // two ones: even parity 0 -- correct
    ck("good parity: no PE", (peek(RSR) & (RSR_BF | RSR_PE)) == RSR_BF);
    ckv("7-bit word, upper bit zero", rd(UDR), 0x41);
    wr(IPRA, 0);
    si_char(0x41, 7, 1, 1, 16);        // wrong parity
    ck("bad parity: PE set", (peek(RSR) & RSR_PE) != 0);
    ck("an error word interrupts on the error channel only (6.2.1)", pend(CH_RXERR) && !pend(CH_RXF));
    rd(UDR); wr(IPRA, 0);
    wr(IERA, peek(IERA) & ~(1 << (CH_RXERR - 8)));
    si_char(0x41, 7, 1, 1, 16);
    ck("error channel disabled: the buffer full channel takes it", pend(CH_RXF));
    rd(UDR); wr(IPRA, 0);
    enable(CH_RXERR);
    si_char(0x41, 7, 0, 1, 16);
    ck("the next good word clears PE (Figure 6-3)", (peek(RSR) & RSR_PE) == 0);
    rd(UDR); wr(IPRA, 0);
    // frame error: a non-zero word with no stop bit
    wr(UCR, 0x88);
    si_hold(0, 1, 16);
    for (int i = 0; i < 8; i++) si_hold((0x0F >> i) & 1, 1, 16);
    si_hold(0, 1, 16);
    si_hold(1, 2, 16);
    ck("no stop bit after $0F: FE (Figure 6-3)", (peek(RSR) & RSR_FE) != 0);
    ck("FE interrupts on the error channel (TS p. 8-53)", pend(CH_RXERR));
    ckv("the word is still delivered", rd(UDR), 0x0F);
    wr(IPRA, 0);
    // overrun
    si_char(0x11, 8, -1, 1, 16);
    si_char(0x22, 8, -1, 1, 16);
    ck("a second word with the buffer full: OE not yet set", !(peek(RSR) & RSR_OE));
    ckv("neither the buffer nor the RSR is overwritten", rd(UDR), 0x11);
    ck("OE set after the buffer is read (Figure 6-3)", (peek(RSR) & RSR_OE) != 0);
    ck("with an error interrupt", pend(CH_RXERR));
    wr(IPRA, 0);
    si_char(0x33, 8, -1, 1, 16);
    ck("no new word is assembled until the RSR is read", !(peek(RSR) & RSR_BF));
    rd(RSR);
    ck("reading the RSR clears OE", !(peek(RSR) & RSR_OE));
    si_char(0x44, 8, -1, 1, 16);
    ckv("then words arrive again", rd(UDR), 0x44);
    wr(IPRA, 0);
    // break
    si_hold(0, 14, 16);
    ck("a break: B set (Figure 6-3)", (peek(RSR) & RSR_B) != 0);
    ck("with an error interrupt", pend(CH_RXERR));
    ck("a break is not put in the buffer (UNVERIFIED)", !(peek(RSR) & RSR_BF));
    wr(IPRA, 0);
    rd(RSR); idle(4);
    ck("B stays while the line is low, read or not", (peek(RSR) & RSR_B) != 0);
    si_hold(1, 2, 16);
    ck("line high and RSR read since the break: B clears", !(peek(RSR) & RSR_B));
    ck("with an end of break interrupt", pend(CH_RXERR));
    wr(IPRA, 0);
    si_hold(0, 14, 16);
    si_hold(1, 2, 16);
    ck("line high but the RSR not read: B stays", (peek(RSR) & RSR_B) != 0);
    rd(RSR); idle(2);
    ck("then the read clears it", !(peek(RSR) & RSR_B));
    wr(IPRA, 0);
    // a break with the buffer full: only B, after the buffer is read (6.2.3)
    si_char(0x55, 8, -1, 1, 16);
    si_hold(0, 14, 16);
    si_hold(1, 2, 16);
    ck("break while the buffer is full: no overrun", !(peek(RSR) & (RSR_OE | RSR_B)));
    rd(UDR);
    ck("B set when the buffer is read (6.2.3 case 1)", (peek(RSR) & (RSR_B | RSR_OE)) == RSR_B);
    rd(RSR); idle(4);
    wr(IPRA, 0);
    // case 2: overrun then break: both
    si_char(0x66, 8, -1, 1, 16);
    si_char(0x77, 8, -1, 1, 16);
    si_hold(0, 14, 16);
    si_hold(1, 2, 16);
    rd(UDR);
    ckv("word, word, break, then a read: B and OE (6.2.3 case 2)",
        peek(RSR) & (RSR_B | RSR_OE), RSR_B | RSR_OE);
    rd(RSR); idle(4); rd(RSR);
    wr(IPRA, 0);
    // RE = 0 clears every flag
    si_char(0x12, 8, -1, 1, 16);
    wr(RSR, 0);
    ckv("RE = 0: all flags cleared (Figure 6-3)", peek(RSR), 0);
    wr(RSR, RSR_RE);
    // divide by one: data sampled on every rising RC edge
    wr(UCR, 0x08);
    si_bits.push_back(0);
    for (int i = 0; i < 8; i++) si_bits.push_back((0xA9 >> i) & 1);
    si_bits.push_back(1);
    until_c([] { return si_bits.empty(); }, 1000);
    idle(2 * tcp());
    ckv("divide by one: one bit per receiver clock", rd(UDR), 0xA9);
    wr(UCR, 0x88);
    wr(IPRA, 0);
    // the transmitter's divide-by-one
    rxd.div = 1; rxd.chars.clear();
    wr(UCR, 0x08);
    wr(TSR, TSR_H | TSR_TE);
    wr(UDR, 0x96);
    until_c([&] { return rxd.chars.size() >= 1; }, 2000);
    ckv("divide-by-one transmitter: one bit per TC", rxd.chars.size() ? rxd.chars[0] : 999, 0x96 | 1 << 9);
    wr(TSR, 0);
    until_c([] { return (peek(TSR) & TSR_END) != 0; }, 400);
    rxd.div = 16;
    wr(UCR, 0x88);
    clear_ints(); wr(IPRA, 0);

    // ================================================================
    printf("loopback and auto-turnaround (Figure 6-4)\n");
    wr(RSR, RSR_RE);
    rd(UDR); rd(RSR);
    top->si = 0;                       // SI is not used in loopback
    wr(TSR, TSR_H | TSR_L | TSR_TE);
    wr(UDR, 0xE7);
    c = until_c([] { return (peek(RSR) & RSR_BF) != 0; }, 8000);
    ck("loopback: the word is received", c > 0);
    ckv("with the transmitted value", rd(UDR), 0xE7);
    wr(TSR, TSR_H | TSR_L);
    until_c([] { return (peek(TSR) & TSR_END) != 0; }, 4000);
    ck("loopback, transmitter disabled: SO forced high", top->so && top->so_oe);
    top->si = 1;
    wr(TSR, TSR_H);
    wr(RSR, 0);
    wr(TSR, TSR_AT | TSR_H | TSR_TE);
    wr(UDR, 0x01);
    until_c([] { return (peek(TSR) & TSR_BE) != 0; }, 4000);
    wr(TSR, TSR_AT | TSR_H);           // disable with AT set
    ck("AT: the receiver is not enabled until the word ends", !(peek(RSR) & RSR_RE));
    until_c([] { return (peek(TSR) & TSR_END) != 0; }, 4000);
    ck("AT: the receiver is enabled when the last word is done", (peek(RSR) & RSR_RE) != 0);
    ck("and AT clears", !(peek(TSR) & TSR_AT));
    wr(RSR, 0); wr(TSR, 0);

    // ================================================================
    printf("USART synchronous format (6.1.2, Figure 6-3 F/S, M, SS)\n");
    wr(UCR, 0x00);                     // divide by 1, 8 bits, synchronous
    wr(SCR, 0x16);
    clear_ints(); wr(IPRA, 0);
    enable(CH_RXF); enable(CH_RXERR);
    wr(RSR, RSR_RE);
    ck("synchronous, F/S = 0: searching", !(peek(RSR) & RSR_FS));
    // In the synchronous format every receiver clock is a bit, so the
    // stream on SI must not pause: it is queued whole, one bit per RC
    // period, and the checks are made as it passes. A slower clock (16
    // core clocks a period) leaves room to look between two samples.
    sclk_half = 8;
    long pushed = 0;
    auto sq = [&](unsigned d, int n) {
        for (int i = 0; i < n; i++) { si_bits.push_back((d >> i) & 1); pushed++; }
    };
    // run until bit `n` (counting from 1) has been sampled and the next not
    auto at_bit = [&](long n) {
        until_c([&] { return pushed - (long)si_bits.size() >= n + 1; }, 100000);
    };
    sq(0x2D, 5);                       // noise: bits 1..5
    sq(0x16, 8);                       // sync: 6..13
    sq(0x16, 8);                       // sync: 14..21
    sq(0xC4, 8);                       // data: 22..29
    sq(0x16, 8);                       // sync: 30..37
    sq(0xFF, 8);                       // 38..45
    sq(0xFF, 4);                       // fill
    at_bit(12);
    ck("one bit short of the sync character: still searching", !(peek(RSR) & RSR_FS));
    at_bit(13);
    ck("a match sets F/S", (peek(RSR) & RSR_FS) != 0);
    ck("and interrupts on the receive error channel (Figure 6-3 F/S)", pend(CH_RXERR));
    ck("SS = 0: the sync character is not loaded", !(peek(RSR) & RSR_BF));
    wr(IPRA, 0);
    at_bit(21);
    ck("a second sync character is stripped too", !(peek(RSR) & RSR_BF));
    at_bit(28);
    ck("seven bits of a word: nothing yet", !(peek(RSR) & RSR_BF));
    at_bit(29);
    ck("a data word is loaded", (peek(RSR) & RSR_BF) != 0);
    ck("buffer full interrupt", pend(CH_RXF));
    ck("M clear: it does not match SCR", !(peek(RSR) & RSR_M));
    ckv("its value", rd(UDR), 0xC4);
    wr(RSR, RSR_RE | RSR_SS | RSR_FS);  // keep F/S: writing it 0 searches
    at_bit(37);
    ck("SS = 1: a matching word is loaded with M set", (peek(RSR) & (RSR_BF | RSR_M)) == (RSR_BF | RSR_M));
    rd(UDR);
    wr(RSR, RSR_RE);                   // F/S = 0: search again
    ck("writing F/S = 0 returns to search", !(peek(RSR) & RSR_FS));
    at_bit(45);
    ck("searching: data is not loaded", !(peek(RSR) & RSR_BF));
    until_c([] { return si_bits.empty(); }, 10000);
    sclk_half = 2;
    wr(RSR, 0);
    // transmitter: SCR while there is nothing to send
    {
        std::vector<int> bits;
        on_tc_rise = [&](bool so) { bits.push_back(so); };
        wr(TSR, TSR_H | TSR_TE);
        idle(40 * tcp());
        // after the one bit, words of SCR: find $16 LSB first
        bool found = false;
        for (size_t i = 0; i + 16 <= bits.size(); i++) {
            unsigned a = 0, b = 0;
            for (int k = 0; k < 8; k++) { a |= bits[i + k] << k; b |= bits[i + 8 + k] << k; }
            if (a == 0x16 && b == 0x16) { found = true; break; }
        }
        ck("synchronous transmitter sends SCR continuously when idle (6.3)", found);
        bits.clear();
        wr(UDR, 0xA5);
        idle(30 * tcp());
        found = false;
        for (size_t i = 0; i + 8 <= bits.size(); i++) {
            unsigned a = 0;
            for (int k = 0; k < 8; k++) a |= bits[i + k] << k;
            if (a == 0xA5) { found = true; break; }
        }
        ck("a written word is sent in place of SCR", found);
        ck("followed by an underrun (UE) as SCR fills in", (peek(TSR) & TSR_UE) != 0);
        wr(TSR, 0);
        idle(20 * tcp());
        on_tc_rise = [&](bool so) { rxd.feed(so); };
    }

    printf("tb_mc68901: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
