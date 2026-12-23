// tb_mc6840.cpp - the MC6840 core, checked against the user's manual.
//
//     make check-mc6840
//
// Every expectation is derived from Motorola's MC6840 user's manual,
// "Programmable Timer Fundamentals and Applications" (MC6840UM, AD-1;
// "p." below is its chapter-page), and written out where it is used. None
// was obtained by running the core. Where the manual is silent and the
// model makes a choice, the check says "(model's choice)" and the choice
// is in doc/mc6840.md's unverified list.
//
// Time. One E cycle is one core clock with `e_en`. EVERY E is a clock to
// a timer on the internal clock ("INTERNAL CLOCK (ENABLE)", p.3-4),
// including the E of a register access, so a test counts accesses as
// E cycles. "k" is the number of E cycles since the E of a counter
// initialisation; a state "at k" is the state after the k-th E.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc6840.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <functional>
#include <vector>

static Vmc6840 *top;
static int fails, checks;

// Control register bits (p.3-3..3-5, Figure 4-3 p.4-3).
constexpr int B0 = 0x01, INT = 0x02, DUAL = 0x04, MEAS = 0x08, B4 = 0x10, B5 = 0x20,
              IE = 0x40, OE = 0x80;
// modes (bits 5..3), p.4-3
constexpr int CONT_W = 0, CONT = B4, SS_W = B5, SS = B5 | B4;
constexpr int FREQ_LT = MEAS, PW_LT = MEAS | B4, FREQ_GT = MEAS | B5, PW_GT = MEAS | B5 | B4;
// status (p.3-10)
constexpr int F1 = 1, F2 = 2, F3 = 4, IRQ = 0x80;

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

static int c_n = 7, g_n = 0;                    // pin levels, bit 0 = timer 1
static std::function<void()> wiring;            // board wiring evaluated before each E

static void clk1(bool e) {
    if (wiring) { top->eval(); wiring(); }
    top->c_n = c_n; top->g_n = g_n;
    top->e_en = e;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->e_en = 0;
    top->cs = 0;
    top->eval();
}
static void E(int n = 1) { for (int i = 0; i < n; i++) clk1(true); }
static void noe() { clk1(false); }                // a core clock between two E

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
// what a read would return, with no E (no side effect, no time)
static uint8_t peek(int rs) {
    top->cs = 0; top->rs = rs; top->eval();
    return top->dout;
}
static unsigned st() { return peek(1); }
static unsigned outs() { top->eval(); return top->o; }
static unsigned irq() { top->eval(); return top->irq_pull; }

static void hw_reset() {
    top->rst = 1;
    clk1(false); clk1(true); clk1(false);
    top->rst = 0;
    clk1(false);
}

// Latch write through the MSB buffer: two E cycles (p.3-2, p.3-3).
static void latch(int t, unsigned v) {
    wr(2 * t, v >> 8);
    wr(2 * t + 1, v & 0xff);
}
// A 16-bit counter read: MSB, then the LSB buffer (p.3-3). Two E cycles.
static unsigned counter(int t) {
    unsigned hi = rd(2 * t);
    return hi << 8 | rd(2 * t + 1);
}

// Run n E cycles; v[k] = f() after the k-th (v[0] = before the first).
static std::vector<unsigned> run(int n, const std::function<unsigned()> &f) {
    std::vector<unsigned> v{f()};
    for (int k = 1; k <= n; k++) { E(); v.push_back(f()); }
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc6840;
    top->c_n = 7; top->g_n = 0;

    // ==== hardware reset (p.3-1, p.3-3) ===================================
    printf("hardware reset\n");
    hw_reset();
    ckv("status: no flags, no composite interrupt", st(), 0);
    ckv("/IRQ released", irq(), 0);
    ckv("outputs low (CRx7 cleared)", outs(), 0);
    // Latches set to $FFFF; timers held preset (CR1 bit 0 set), so each
    // counter holds its latch and does not count.
    E(5);
    ckv("timer 1 counter holds the reset latch $FFFF", counter(1), 0xffff);
    ckv("timer 2 counter holds the reset latch $FFFF", counter(2), 0xffff);
    ckv("timer 3 counter holds the reset latch $FFFF", counter(3), 0xffff);
    // CR2 bit 0 is cleared, so address 0 is CR3 (p.3-3, p.4-1): a write
    // there of 0x82 does not release the timers (CR1 bit 0 stays set).
    wr(0, OE | INT);
    E(5);
    ckv("address 0 after reset is CR3: timers still preset", counter(1), 0xffff);
    ckv("... and timer 3, configured, still preset", counter(3), 0xffff);

    // ==== register paths: MSB buffer, latches, LSB buffer (p.3-1..3-3) ====
    printf("register paths\n");
    hw_reset();
    // One MSB buffer at three addresses: written at 2, used by timer 2's
    // latch at 5.
    wr(2, 0x12);
    wr(5, 0x34);
    wr(6, 0x56);
    wr(3, 0x78);
    ckv("MSB buffer written at RS=2 goes to timer 2's latch", counter(2), 0x1234);
    ckv("MSB buffer written at RS=6 goes to timer 1's latch", counter(1), 0x5678);
    ckv("timer 3 latch untouched", counter(3), 0xffff);
    // One LSB buffer at three addresses: loaded by the MSB read of any counter.
    rd(4);
    ckv("LSB buffer read at RS=7 after timer 2's MSB read", rd(7), 0x34);
    ckv("... and at RS=3", rd(3), 0x34);
    rd(2);
    ckv("LSB buffer after timer 1's MSB read", rd(5), 0x78);
    ckv("status bits 6..3 read 0", st() & 0x78, 0);
    top->cs = 1; top->rw = 1; top->eval();
    ckv("dout_oe on a selected read", top->dout_oe, 1);
    top->rw = 0; top->eval();
    ckv("no dout_oe on a write", top->dout_oe, 0);
    top->cs = 0; top->rw = 1; top->eval();
    ckv("no dout_oe unselected", top->dout_oe, 0);

    // The LSB buffer holds the counter's low byte as it was at the MSB read.
    hw_reset();
    latch(1, 0x0320);
    wr(1, B0);
    wr(0, INT);                       // CR1: run, internal clock (init, k=0)
    E(0x103);                         // k=0x103: 0x0320 - 0x103 = 0x021d
    unsigned hi = rd(2);              // k=0x104: reads 0x021d's MSB, LSB 0x1d buffered
    E(40);
    ckv("counter MSB read: the counter's, not the latch's", hi, 0x02);
    ckv("LSB buffer holds the low byte of the MSB read's E", rd(3), 0x1d);

    // ==== continuous, 16 bit (p.1-1, p.3-5) ===============================
    // A = (N+1) clock periods; output low for the first time out, then a
    // change of state at each; interrupt at each time out.
    printf("continuous 16-bit, N = 5\n");
    {
        hw_reset();
        latch(1, 5);
        wr(1, B0);
        wr(0, OE | IE | INT);            // reset released: initialisation, k = 0
        auto ov = run(18, [] { return outs() & 1; });
        auto fv = run(0, [] { return st(); });
        bool ok = true;
        for (int k = 0; k <= 18; k++) ok &= ov[k] == (unsigned)((k / 6) & 1);
        ck("O1 square wave, (N+1) = 6 E per half period", ok);
        ckv("flag and composite set", fv[0], F1 | IRQ);
        ckv("/IRQ pulled", irq(), 1);
    }
    {
        hw_reset();
        latch(1, 5);
        wr(1, B0);
        wr(0, IE | INT);
        auto fv = run(6, [] { return st(); });
        ck("no flag before the first time out (k < 6)", fv[5] == 0);
        ckv("flag at the time out, k = N+1 = 6", fv[6], F1 | IRQ);
        ckv("CR1 bit 7 clear: O1 held low", outs() & 1, 0);
    }

    // Gate (p.3-5): counting needs the gate low; a falling gate initialises.
    printf("continuous mode gate\n");
    {
        hw_reset();
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | INT);                 // k = 0
        E(4);                            // k = 4: counter 9 - 4 = 5
        g_n = 1;                         // gate high: counter disabled
        E(10);
        ckv("gate high: no time out", st(), 0);
        ckv("gate high: counter held at 5", counter(1), 5);
        g_n = 0;
        E();                             // falling gate: initialisation, k = 0
        auto fv = run(10, [] { return st() & F1; });
        ck("falling gate initialises: no flag until k = 10", fv[9] == 0);
        ckv("... flag at k = N+1 = 10", fv[10], F1);
        // a falling gate clears the flag when CRx3 = 0 (p.3-10)
        g_n = 1; E();
        ckv("flag kept while the gate is high", st() & F1, F1);
        g_n = 0; E();
        ckv("falling gate clears the flag (CR13 = 0)", st() & F1, 0);
    }

    // Latch write initialises with CRx4 = 0 only (p.3-5, p.3-6).
    printf("latch write initialisation\n");
    {
        hw_reset();
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | INT | CONT_W);        // k = 0
        E(2);                            // k = 2
        latch(1, 3);                     // k = 3 (MSB), k = 4 (LSB: initialisation)
        auto fv = run(8, [] { return st() & F1; });
        ck("CR14 = 0: no flag at k = 7", fv[3] == 0);
        ckv("... time out N+1 = 4 E after the write", fv[4], F1);
        latch(1, 3);                     // write again: initialises, clears the flag
        ckv("CR14 = 0: latch write clears the flag", st() & F1, 0);
    }
    {
        hw_reset();
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | INT | CONT);          // CR14 = 1, k = 0
        E(2);
        latch(1, 3);                     // k = 3, 4: no initialisation
        auto fv = run(10, [] { return st() & F1; });   // k = 4 .. 14
        ck("CR14 = 1: latch write does not initialise (no flag at k = 8)", fv[4] == 0);
        ck("... no flag before k = 10", fv[5] == 0);
        ckv("... time out at k = 10 on the old count", fv[6], F1);
        latch(1, 3);                     // k = 15, 16
        ckv("CR14 = 1: latch write leaves the flag", st() & F1, F1);
        // The new latch is loaded at the time out at k = 10, so the next
        // ones are at 14, 18, 22 (with the old latch, 20). Clear the flag
        // between them and watch k = 22.
        E(2);                            // k = 17, 18
        rd(1); rd(2); rd(3);             // k = 19, 20, 21
        auto f2 = run(1, [] { return st() & F1; });
        ckv("flag cleared by status then counter read, k = 21", f2[0], 0);
        ckv("... reloaded from the new latch: time out at k = 22", f2[1], F1);
    }

    // ==== continuous, dual 8 bit (p.3-6) ==================================
    // B = (L+1)(M+1) periods between time outs; the output is high for the
    // last C = L periods of each, going low at the time out.
    printf("continuous dual 8-bit, M = 2, L = 3\n");
    {
        hw_reset();
        latch(1, 0x0203);
        wr(1, B0);
        wr(0, OE | IE | DUAL | INT);     // k = 0
        auto v = run(36, [] { return (outs() & 1) | (st() & F1) << 1; });
        bool ok = true;
        for (int k = 0; k <= 36; k++) {
            int ph = k % 12;
            ok &= (v[k] & 1) == (unsigned)(ph >= 9 && k > 0);
        }
        ck("O1 high for k mod 12 in 9..11 (B = 12, C = 3)", ok);
        ck("no flag before the first time out", (v[11] & 2) == 0);
        ck("flag at k = B = 12", (v[12] & 2) != 0);
    }
    printf("continuous dual 8-bit, M = 0, L = 4\n");
    {
        hw_reset();
        latch(1, 0x0004);
        wr(1, B0);
        wr(0, OE | DUAL | INT);
        auto v = run(15, [] { return outs() & 1; });
        bool ok = true;
        for (int k = 1; k <= 15; k++) ok &= v[k] == (unsigned)(k % 5 != 0);
        ck("O1 low for one period at each time out (B = 5, C = 4)", ok);
    }

    // ==== single shot (p.1-1, p.3-6, p.3-7, p.3-8) ========================
    printf("single shot 16-bit, N = 4\n");
    {
        hw_reset();
        g_n = 1;                         // the gate need not be low
        latch(1, 4);
        wr(1, B0);
        wr(0, OE | IE | SS_W | INT);     // k = 0
        auto v = run(15, [] { return (outs() & 1) | (st() & F1) << 1; });
        bool ok = true;
        for (int k = 0; k <= 15; k++) ok &= (v[k] & 1) == (unsigned)(k >= 1 && k <= 4);
        ck("O1: low for D = 1 count, high to the time out at A = 5, then low", ok);
        ck("no flag before k = 5", (v[4] & 2) == 0);
        ck("flag at k = 5", (v[5] & 2) != 0);
        // the count recycles: clear the flag, the next time out at k = 20
        rd(1); rd(2);                    // k = 16, 17
        ckv("flag cleared", st() & F1, 0);
        auto f = run(3, [] { return (st() & F1) | (outs() & 1) << 4; });
        ck("interrupt again at the next time out, k = 20", f[2] == 0 && f[3] == F1);
        ck("no second pulse on O1", f[1] == 0 && f[2] == 0 && f[3] == F1);
        // a falling gate retriggers: one more pulse
        g_n = 0; E(); g_n = 1;           // initialisation, k = 0
        auto o = run(8, [] { return outs() & 1; });
        ok = true;
        for (int k = 0; k <= 8; k++) ok &= o[k] == (unsigned)(k >= 1 && k <= 4);
        ck("falling gate: another single shot", ok);
        // retrigger during the shot: the pulse restarts (p.3-7)
        latch(1, 4);                     // CR14 = 0: initialisation at the LSB write, k = 0
        E(2);                            // k = 2: high
        g_n = 0; E(); g_n = 1;           // k = 0 again
        o = run(6, [] { return outs() & 1; });
        ok = o[0] == 0;
        for (int k = 1; k <= 6; k++) ok &= o[k] == (unsigned)(k <= 4);
        ck("initialisation during the shot restarts it", ok);
    }
    {
        hw_reset();
        g_n = 1;
        latch(1, 4);
        wr(1, B0);
        wr(0, OE | SS | INT);            // CR14 = 1: no write initialisation
        E(10);
        latch(1, 4);
        auto o = run(6, [] { return outs() & 1; });
        bool ok = true;
        for (unsigned x : o) ok &= x == 0;
        ck("CR14 = 1: a latch write fires no shot", ok);
        g_n = 0; E(); g_n = 1;
        o = run(5, [] { return outs() & 1; });
        ck("... a falling gate does", o[1] == 1 && o[4] == 1 && o[5] == 0);
    }
    {
        hw_reset();
        g_n = 1;
        latch(1, 4);
        wr(1, B0);
        wr(0, SS_W | INT);               // CR17 = 0
        auto o = run(10, [] { return outs() & 1; });
        bool ok = true;
        for (unsigned x : o) ok &= x == 0;
        ck("single shot with CR17 = 0: O1 held low", ok);
    }
    printf("single shot dual 8-bit, M = 1, L = 2\n");
    {
        hw_reset();
        g_n = 1;
        latch(1, 0x0102);
        wr(1, B0);
        wr(0, OE | IE | SS_W | DUAL | INT);   // k = 0
        auto v = run(24, [] { return (outs() & 1) | (st() & F1) << 1; });
        bool ok = true;
        for (int k = 0; k <= 24; k++) ok &= (v[k] & 1) == (unsigned)(k == 4 || k == 5);
        ck("O1 high for C = 2 before the time out at B = 6, once", ok);
        ck("flag at k = 6", (v[5] & 2) == 0 && (v[6] & 2) != 0);
    }
    g_n = 0;

    // ==== prescaler, CR3 bit 0 (p.3-3) ====================================
    printf("prescaler\n");
    {
        hw_reset();
        latch(1, 2); latch(2, 2); latch(3, 2);
        wr(0, OE | INT | B0);            // CR3: divide by 8
        wr(1, OE | INT | B0);            // CR2 (bit 0: select CR1)
        wr(0, OE | INT);                 // CR1: run, k = 0
        auto v = run(50, [] { return outs(); });
        bool ok1 = true, ok2 = true, ok3 = true;
        for (int k = 0; k <= 50; k++) {
            ok1 &= (v[k] & 1) == (unsigned)((k / 3) & 1);
            ok2 &= ((v[k] >> 1) & 1) == (unsigned)((k / 3) & 1);
            ok3 &= ((v[k] >> 2) & 1) == (unsigned)((k / 24) & 1);
        }
        ck("timer 3 with CR30 = 1: 8 x (N+1) = 24 E per time out", ok3);
        ck("timer 2 (CR20 = 1) not divided: 3 E", ok2);
        ck("timer 1 not divided: 3 E", ok1);
    }
    {
        hw_reset();
        latch(3, 2);
        wr(0, OE | INT);                 // CR3: no prescaler
        wr(1, B0);
        wr(0, 0);
        auto v = run(9, [] { return outs() >> 2 & 1; });
        bool ok = true;
        for (int k = 0; k <= 9; k++) ok &= v[k] == (unsigned)((k / 3) & 1);
        ck("timer 3 with CR30 = 0: 3 E per time out", ok);
    }
    {
        // the prescaler divides the external clock too (p.3-3)
        hw_reset();
        c_n = 7;
        latch(3, 0);
        wr(0, IE | B0);                  // CR3: external clock, divide by 8, IRQ
        wr(1, B0);
        wr(0, 0);
        int first = -1;
        for (int n = 1; n <= 12 && first < 0; n++) {
            c_n = 3; E(); c_n = 7; E();
            if (st() & F3) first = n;
        }
        ckv("timer 3, N = 0, external /8: time out on the 8th clock cycle", first, 8);
    }

    // ==== external clock, CRx1 = 0 (p.3-4) ================================
    printf("external clock\n");
    {
        hw_reset();
        c_n = 7;
        latch(1, 3);
        wr(1, B0);
        wr(0, IE);                       // CR1: external clock, continuous, k = 0
        E(20);
        ckv("no /C1 transitions: no count, whatever E does", counter(1), 3);
        // clock cycles of 4 E: low 2, high 2. N + 1 = 4 cycles to the time out.
        auto cyc = [](int n) { for (int i = 0; i < n; i++) { c_n = 6; E(2); c_n = 7; E(2); } };
        cyc(3);
        ckv("three /C1 cycles: no time out", st() & F1, 0);
        c_n = 6; E();
        unsigned at_fall = st() & F1;
        E(); c_n = 7; E(2);
        ckv("four /C1 cycles: time out (N+1 = 4)", st() & F1, F1);
        ckv("counted on the high-to-low transition (model's choice)", at_fall, F1);
        // A low that is not there at an E is not seen: the input is sampled.
        rd(1); rd(2);
        ckv("flag cleared", st() & F1, 0);
        // five, so that counting them would not come back round to 3
        for (int i = 0; i < 5; i++) { c_n = 6; noe(); c_n = 7; noe(); E(); }
        ckv("pulses between two E samples are not counted", counter(1), 3);
    }

    // ==== cascade, Figure 4-1 / 4-2 (p.4-1, p.4-2) ========================
    // O3 -> /C2, O2 -> /C1; timer 3 on E. The composite interrupt (timer 1)
    // comes at 4 x (L1+1)(L2+1)(L3+1) E: Figure 4-2's "71.599172 seconds"
    // is 4 x 17 x 257 x 4097 us.
    printf("cascade (Figure 4-2, scaled)\n");
    {
        hw_reset();
        wiring = [] { c_n = (top->o >> 1 & 1) | (top->o >> 2 & 1) << 1 | 4; };
        latch(1, 1); latch(2, 2); latch(3, 2);
        wr(0, OE | INT);                 // CR3 = $82
        wr(1, OE | B0);                  // CR2 = $81
        wr(0, IE);                       // CR1 = $40: go, k = 0
        // Each stage's output reaches the next clock input at the next E,
        // so the first interrupt is late by the two stages; the interval
        // between two interrupts carries no such offset.
        int when = -1, again = -1;
        for (int k = 1; k <= 200 && when < 0; k++) { E(); if (irq()) when = k; }
        rd(1); rd(2);
        for (int k = when + 3; k <= 400 && again < 0; k++) { E(); if (irq()) again = k; }
        ckv("first composite interrupt at 72 + 2 stages of latency", when, 74);
        ckv("composite interrupt every 4 x 2 x 3 x 3 = 72 E", again - when, 72);
        wiring = nullptr;
        c_n = 7;
    }

    // ==== interrupt flags and their clearing (p.3-10) =====================
    printf("flags, enables, clearing\n");
    {
        hw_reset();
        latch(2, 5);
        latch(3, 5);
        wr(0, INT);                      // CR3: no interrupt enable
        wr(1, IE | INT | B0);            // CR2
        wr(0, 0);                        // CR1: go (timer 1 external, idle), k = 0
        E(6);
        ckv("timer 2 and 3 flags set at k = 6; composite from timer 2 only",
            st(), F2 | F3 | IRQ);
        ckv("/IRQ follows the composite", irq(), 1);
        g_n = 6;                         // stop timers 2 and 3 (continuous: gate high)
        rd(4); rd(5);
        ckv("counter read with no status read first: flag kept", st() & F2, F2);
        rd(1); rd(2); rd(3);
        ckv("status, then another timer's counter: flag kept", st() & F2, F2);
        rd(1); rd(4);
        ckv("status ... then its own counter: timer 2 cleared", st() & F2, 0);
        ckv("... timer 3 not", st() & F3, F3);
        ckv("composite dropped with timer 2 (timer 3 masked)", st() & IRQ, 0);
        ckv("/IRQ released", irq(), 0);
        rd(1); rd(7);
        ckv("status then timer 3's LSB buffer address: not a counter read", st() & F3, F3);
        rd(1); rd(6);
        ckv("status then timer 3's counter: cleared", st() & F3, 0);
        // a flag that sets between the status read and the counter read
        // is not cleared
        g_n = 0; E();                    // timers 2, 3: falling gate, k = 0
        E(2);
        rd(1);                           // k = 3: flags clear
        E(2);                            // k = 4, 5
        E();                             // k = 6: time out
        rd(4);                           // k = 7
        ckv("flag set between status and counter read: kept", st() & F2, F2);
        g_n = 6;
        rd(1); rd(4);
        ckv("cleared by a new status read and counter read", st() & F2, 0);
        // internal reset clears every flag (p.3-1, p.3-10)
        ckv("timer 3 flag still set", st() & F3, F3);
        wr(0, B0);                       // CR1 bit 0
        ckv("internal reset clears the flags", st(), 0);
        g_n = 0;
    }

    // ==== internal reset, CR1 bit 0 (p.3-1, p.3-4) ========================
    printf("internal reset\n");
    {
        hw_reset();
        latch(1, 0x0100);
        latch(3, 3);
        wr(0, OE | INT);                 // CR3
        wr(1, B0);
        wr(0, OE | INT);                 // CR1: go
        E(10);
        wr(0, OE | INT | B0);            // all timers preset
        E(20);
        ckv("held preset: counter 1 = its latch", counter(1), 0x0100);
        ckv("held preset: counter 3 = its latch", counter(3), 3);
        ckv("outputs low while preset (model's choice)", outs(), 0);
        latch(3, 2);
        ckv("latch written during the reset is the preset (model's choice)", counter(3), 2);
        wr(0, OE | INT);                 // release, k = 0
        auto v = run(9, [] { return outs() >> 2 & 1; });
        bool ok = true;
        for (int k = 0; k <= 9; k++) ok &= v[k] == (unsigned)((k / 3) & 1);
        ck("CR3 unchanged by the internal reset; latch retained", ok);
    }

    // ==== frequency comparison, "<" (p.3-8, p.4-3) ========================
    printf("frequency comparison <\n");
    auto gate_low = [](int t) { g_n &= ~(1 << (t - 1)); };
    auto gate_high = [](int t) { g_n |= 1 << (t - 1); };
    {
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | FREQ_LT | INT);
        E(10);
        ckv("no counting before the first falling gate", counter(1), 9);
        // period 6 < N+1 = 10
        gate_low(1); E();                // k = 0: initialise, enable
        E(2); gate_high(1); E(3);        // k = 5
        ckv("no flag inside the period", st() & F1, 0);
        gate_low(1); E();                // k = 6: second falling edge
        ckv("period 6 < 10: flag at the second falling gate", st(), F1 | IRQ);
        E(5);
        gate_high(1); E(2); gate_low(1); E(2);
        ckv("counter stopped: 9 - 6 = 3 (the period in clocks)", counter(1), 3);
        ckv("... and the read sequence cleared the flag? not without status", st() & F1, F1);
        rd(1); rd(2);
        ckv("status then counter: flag cleared", st() & F1, 0);
        // with the flag gone and the counter disabled, the next falling
        // gate starts a new measurement
        gate_high(1); E(2);
        gate_low(1); E();                // k = 0
        E(3); gate_high(1); E(3); gate_low(1); E(); // k = 7
        ckv("new measurement: period 7 < 10, flag", st() & F1, F1);
        rd(1);
        ckv("counter 9 - 7 = 2", counter(1), 2);
        // period 14 > 10: no flag; the falling edge after a time out
        // starts a new measurement
        gate_high(1); E(2);
        gate_low(1); E();                // k = 0
        E(6); gate_high(1); E(7);        // k = 13
        gate_low(1); E();                // k = 14: time out at 10 happened
        ckv("period 14 > 10: no flag", st() & F1, 0);
        E(2); gate_high(1); E(2);        // k' = 4
        gate_low(1); E();                // k' = 5: second falling edge
        ckv("the edge after the time out started a measurement: 5 < 10, flag", st() & F1, F1);
    }

    // ==== frequency comparison, ">" (p.3-9, p.4-3) ========================
    printf("frequency comparison >\n");
    {
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | FREQ_GT | INT);
        for (int i = 0; i < 6; i++) { gate_low(1); E(3); gate_high(1); E(3); }
        ckv("period 6 < 10: no flag", st() & F1, 0);
        gate_low(1); E();                // k = 0: initialise
        auto f = run(12, [] { return st() & F1; });
        ck("period > 10: no flag before the time out", f[9] == 0);
        ckv("... flag at the time out, k = N+1 = 10", f[10], F1);
        gate_high(1); E(); gate_low(1); E(); gate_high(1); E();
        ckv("falling gate with the flag set: no initialisation, flag kept", st() & F1, F1);
        ckv("counter stopped at the reload, 9", counter(1), 9);
    }

    // ==== pulse width comparison, "<" (p.1-2, p.3-9, p.5-8) ================
    printf("pulse width comparison <\n");
    {
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | PW_LT | INT);
        gate_low(1); E();                // k = 0
        E(4); gate_high(1); E();         // k = 5: rising edge
        ckv("low for 5 < 10: flag at the rising gate", st() & F1, F1);
        E(5);
        rd(1);
        ckv("decremented once per clock the gate was low: 9 - 5 = 4", counter(1), 4);
        ckv("flag cleared", st() & F1, 0);
        gate_low(1); E();                // k = 0
        E(11); gate_high(1); E();        // k = 12
        ckv("low for 12 > 10: no flag", st() & F1, 0);
        E(5);
        ckv("counting stops with the gate high: 9, time out at 10, 8, 7", counter(1), 7);
    }

    // ==== pulse width comparison, ">" (p.3-9) ==============================
    printf("pulse width comparison >\n");
    {
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | PW_GT | INT);
        gate_low(1); E();                // k = 0
        E(4); gate_high(1); E();         // k = 5
        ckv("low for 5 < 10: no flag", st() & F1, 0);
        ckv("counter 9 - 5 = 4", counter(1), 4);
        gate_low(1); E();                // k = 0
        auto f = run(10, [] { return st() & F1; });
        ck("held low: no flag before k = 10", f[9] == 0);
        ckv("held low: flag at the time out, k = 10", f[10], F1);
        gate_high(1); E();
        ckv("flag kept at the rising gate", st() & F1, F1);
    }

    // ==== comparison modes: latch write, gate with flag, output ============
    printf("comparison modes: latch write, output\n");
    {
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, IE | PW_GT | INT);
        gate_low(1); E();                // measurement starts
        E(3);
        latch(1, 9);                     // a write disables the counter (p.3-9)
        E(20);
        ckv("latch write during the measurement: counter stopped, no flag", st() & F1, 0);
        ckv("... counter held (9 - 4 = 5, then stopped)", counter(1), 5);
    }
    {
        // the output in the comparison modes (p.3-9 NOTE): low during the
        // first time out, high at its completion, a change at each after
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, OE | PW_LT | INT);
        gate_low(1); E();                // k = 0
        auto v = run(25, [] { return outs() & 1; });
        bool ok = true;
        for (int k = 0; k <= 25; k++) ok &= v[k] == (unsigned)((k / 10) & 1);
        ck("O1 low to the first time out, then toggling", ok);
        hw_reset();
        g_n = 7;
        latch(1, 9);
        wr(1, B0);
        wr(0, OE | PW_GT | INT);
        gate_low(1); E();                // k = 0
        v = run(12, [] { return outs() & 1; });
        ok = true;
        for (int k = 0; k <= 12; k++) ok &= v[k] == (unsigned)(k >= 10);
        ck("pulse width >: O1 low to the time out, high at it", ok);
    }
    {
        // a latch write does not clear a flag in a comparison mode (p.3-10:
        // only with CRx3 = 0 and CRx4 = 0); nor does a falling gate
        hw_reset();
        g_n = 7;
        latch(1, 2);
        wr(1, B0);
        wr(0, IE | FREQ_LT | INT);       // CR14 = 0, CR13 = 1
        gate_low(1); E(); gate_high(1); E(); gate_low(1); E();  // period 2 < 3
        ckv("flag", st() & F1, F1);
        latch(1, 2);
        ckv("latch write with CR13 = 1: flag kept", st() & F1, F1);
        gate_high(1); E(); gate_low(1); E();
        ckv("falling gate with CR13 = 1: flag kept", st() & F1, F1);
    }

    // ==== a time out in each timer, interrupt enables ======================
    printf("each timer, each enable\n");
    for (int t = 1; t <= 3; t++) {
        for (int ie = 0; ie <= 1; ie++) {
            hw_reset();
            g_n = 0;
            latch(t, 1);
            uint8_t c = INT | (ie ? IE : 0) | OE;
            if (t == 3) wr(0, c);
            wr(1, B0 | (t == 2 ? c : 0));
            wr(0, t == 1 ? c : 0);        // k = 0
            E(2);                         // k = 2: time out
            char w[96];
            snprintf(w, sizeof w, "timer %d, CR%d6 = %d: status", t, t, ie);
            ckv(w, st(), (1u << (t - 1)) | (ie ? IRQ : 0));
            snprintf(w, sizeof w, "timer %d, CR%d6 = %d: /IRQ", t, t, ie);
            ckv(w, irq(), ie);
            snprintf(w, sizeof w, "timer %d: its own output went high", t);
            ckv(w, outs(), 1u << (t - 1));
        }
    }

    printf("tb_mc6840: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
