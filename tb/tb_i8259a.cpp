// tb_i8259a.cpp - the 8259A core: initialisation, every OCW, the
// resolver's modes, the edge-sense rules, both INTA protocols, poll, and
// a master and a slave cascaded through CAS.
//
//     make check-i8259a
//
// Every expectation is from the data sheet (1983 Intel Microprocessors
// and Peripherals Handbook, pp. 2-120..2-137) and the page is in the
// check's text. The top is tb/i8259a_tb_top.sv: two cores, m_ and s_;
// this file is the board between them.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8259a_tb_top.h"
#include "verilated.h"
#include <cstdio>

static Vi8259a_tb_top *top;
static int fails, checks;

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

// ---- the board ----------------------------------------------------------
//
// ir[c]: what the outside world puts on chip c's IR pins. With `pair`
// set, the slave's INT is on master IR `slave_ir`, and the master's CAS
// outputs (when it drives them) are the slave's CAS inputs. SP/EN: the
// master's is tied high, the slave's low, unless a test says otherwise.
static unsigned ir[2];
static bool pair_on;
static int slave_ir = 3;
static int sp[2] = {1, 0};

static void board() {
    unsigned mir = ir[0];
    if (pair_on) {
        mir &= ~(1u << slave_ir);
        if (top->s_intr) mir |= 1u << slave_ir;
    }
    top->m_ir = mir;
    top->s_ir = ir[1];
    top->m_cas_in = 0;
    top->s_cas_in = (pair_on && top->m_cas_oe) ? top->m_cas_out : 0;
    top->m_sp_in = sp[0];
    top->s_sp_in = sp[1];
}

static void clk1() {
    board();
    top->clk = 0; top->eval();
    board();
    top->clk = 1; top->eval();
}
static void clks(int n) { for (int i = 0; i < n; i++) clk1(); }
// an IR change reaches the IRR through two synchronising flops and the
// request latch: four clocks is enough for one chip; a slave's INT then
// goes through the master's flops too, so eight
static void settle() { clks(8); }
static void set_ir(int c, unsigned v) { ir[c] = v; settle(); }

static void wr(int c, int a0, unsigned v) {
    if (c == 0) { top->m_cs = 1; top->m_wr = 1; top->m_a0 = a0; top->m_din = v; }
    else        { top->s_cs = 1; top->s_wr = 1; top->s_a0 = a0; top->s_din = v; }
    clk1();
    top->m_cs = top->m_wr = 0; top->s_cs = top->s_wr = 0;
    clk1();
}
// 0x100 = nothing driven
static unsigned rd(int c, int a0) {
    unsigned v;
    bool oe;
    if (c == 0) { top->m_cs = 1; top->m_rd = 1; top->m_a0 = a0; }
    else        { top->s_cs = 1; top->s_rd = 1; top->s_a0 = a0; }
    board(); top->eval();
    v  = c == 0 ? top->m_dout : top->s_dout;
    oe = c == 0 ? top->m_dout_oe : top->s_dout_oe;
    clk1();
    top->m_cs = top->m_rd = 0; top->s_cs = top->s_rd = 0;
    clk1();
    return oe ? v : 0x100;
}
// One /INTA pulse to both chips (they share the pin). Returns the byte on
// the bus, 0x100 if nobody drove it, 0x200 if both did.
static unsigned last_en[2];
static unsigned inta() {
    top->m_inta = 1; top->s_inta = 1;
    board(); top->eval();
    bool mo = top->m_dout_oe, so = top->s_dout_oe;
    unsigned v = mo ? top->m_dout : so ? top->s_dout : 0x100;
    last_en[0] = top->m_en_out; last_en[1] = top->s_en_out;
    if (mo && so) v = 0x200;
    clk1();
    top->m_inta = 0; top->s_inta = 0;
    clk1();
    return v;
}
static unsigned irr(int c) { wr(c, 0, 0x0a); return rd(c, 0); }   // OCW3 RR=1 RIS=0
static unsigned isr(int c) { wr(c, 0, 0x0b); return rd(c, 0); }   // OCW3 RR=1 RIS=1
static bool intr(int c) { board(); top->eval(); return c == 0 ? top->m_intr : top->s_intr; }

// ICW1..ICW4 (Figure 7, p. 2-127): icw3/icw4 < 0 means "not written"
static void init(int c, unsigned icw1, unsigned icw2, int icw3, int icw4) {
    wr(c, 0, icw1);
    wr(c, 1, icw2);
    if (icw3 >= 0) wr(c, 1, icw3);
    if (icw4 >= 0) wr(c, 1, icw4);
}
// a single 8259A, edge triggered, 8086 mode, vector base `base`
static void init86(unsigned base, bool aeoi = false, bool level = false) {
    init(0, 0x13 | (level ? 0x08 : 0), base, -1, 0x01 | (aeoi ? 0x02 : 0));
}
// the 8086 two-pulse acknowledge; returns the vector
static unsigned ack86() {
    unsigned b1 = inta();
    if (b1 != 0x100) { printf("  FAIL first 8086 INTA pulse drove %x\n", b1); fails++; checks++; }
    return inta();
}
static void reset_all() {
    pair_on = false; slave_ir = 3; sp[0] = 1; sp[1] = 0;
    ir[0] = ir[1] = 0;
    top->rst = 1; clks(4); top->rst = 0; clks(2);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8259a_tb_top;
    reset_all();

    // ===================================================================
    printf("initialisation (pp. 2-125..2-127)\n");
    init86(0x08);
    ckv("after ICW1 the IMR is clear (p. 2-125 (b)); A0 = 1 reads it (p. 2-132)", rd(0, 1), 0x00);
    wr(0, 1, 0xa5);
    ckv("OCW1 after the ICWs writes the IMR (p. 2-128)", rd(0, 1), 0xa5);
    wr(0, 1, 0x00);
    set_ir(0, 0x08);
    ckv("after initialisation a read at A0 = 0 is the IRR (p. 2-132)", rd(0, 0), 0x08);
    wr(0, 0, 0x0b);
    ckv("OCW3 RR=1 RIS=1: the ISR (p. 2-132)", rd(0, 0), 0x00);
    wr(0, 0, 0x08);
    ckv("OCW3 with RR=0 keeps the selection: still the ISR (Figure 8; p. 2-132)", rd(0, 0), 0x00);
    ckv("... and on the next read too, with no OCW3 (p. 2-132)", rd(0, 0), 0x00);
    wr(0, 0, 0x0a);
    ckv("OCW3 RR=1 RIS=0: the IRR again", rd(0, 0), 0x08);
    ckv("IRR read twice: no OCW3 needed (p. 2-132)", rd(0, 0), 0x08);
    wr(0, 0, 0x0b);
    wr(0, 1, 0x5a);
    init86(0x08);
    ckv("ICW1 written with IR3 high: IRR clear (edge latch reset, p. 2-125 (a))", irr(0), 0x00);
    wr(0, 0, 0x0b);                          // select the ISR again
    init86(0x08);
    set_ir(0, 0x00);
    set_ir(0, 0x08);
    ckv("ICW1 sets the status read to IRR: a read with no OCW3 is the IRR (p. 2-125 (e))", rd(0, 0), 0x08);
    ckv("ICW1 clears the IMR again (p. 2-125 (b))", rd(0, 1), 0x00);
    set_ir(0, 0);

    // A0 = 1 write order: SNGL and IC4
    reset_all();
    init(0, 0x12, 0x40, -1, -1);           // SNGL, no IC4: ICW2 only
    wr(0, 1, 0x33);
    ckv("SNGL=1 IC4=0: the write after ICW2 is OCW1 (Figure 6, p. 2-126)", rd(0, 1), 0x33);
    init(0, 0x10, 0x40, 0x00, -1);          // cascade, no IC4: ICW2, ICW3
    ckv("SNGL=0: ICW3 does not land in the IMR (p. 2-126)", rd(0, 1), 0x00);
    wr(0, 1, 0x44);
    ckv("... and the write after ICW3 is OCW1", rd(0, 1), 0x44);
    init(0, 0x11, 0x40, 0x00, 0x01);        // cascade with ICW4
    ckv("SNGL=0 IC4=1: ICW2, ICW3, ICW4, none in the IMR", rd(0, 1), 0x00);
    wr(0, 1, 0x81);
    ckv("... then OCW1", rd(0, 1), 0x81);
    init(0, 0x13, 0x40, -1, 0x01);
    ckv("SNGL=1 IC4=1: ICW4 follows ICW2 directly", rd(0, 1), 0x00);
    wr(0, 1, 0x18);
    ckv("... then OCW1", rd(0, 1), 0x18);
    wr(1, 1, 0x00);
    ckv("a write to the other chip's select reaches only that chip", rd(0, 1), 0x18);
    top->m_cs = 0; top->m_wr = 1; top->m_a0 = 1; top->m_din = 0xff; clk1();
    top->m_wr = 0; clk1();
    ckv("/WR without /CS writes nothing (p. 2-121)", rd(0, 1), 0x18);
    top->m_cs = 0; top->m_rd = 1; top->m_a0 = 1; board(); top->eval();
    ck("/RD without /CS drives nothing (p. 2-121)", !top->m_dout_oe);
    clk1(); top->m_rd = 0; clk1();

    // ===================================================================
    printf("8086 mode acknowledge (p. 2-124, 2-125)\n");
    reset_all();
    init86(0x20);
    ck("no request: INT low", !intr(0));
    set_ir(0, 0x08);
    ck("IR3 raised: INT high (p. 2-121)", intr(0));
    {
        unsigned b1 = inta();
        ckv("first INTA: the data bus is not driven (p. 2-124 step 4)", b1, 0x100);
        ckv("... the ISR bit is set on the first pulse (p. 2-124)", isr(0), 0x08);
        ckv("... and the IRR bit reset on it (p. 2-124 step 4)", irr(0), 0x00);
        unsigned b2 = inta();
        ckv("second INTA: T7..T3 and the level, 0x20 | 3 (p. 2-125)", b2, 0x23);
    }
    ckv("IR3 in service (p. 2-130)", isr(0), 0x08);
    ckv("the IRR bit is reset by the acknowledge (p. 2-124 step 4)", irr(0), 0x00);
    ck("INT low: same level in service (p. 2-130)", !intr(0));
    wr(0, 0, 0x20);
    ckv("non-specific EOI (OCW2 001) clears it (p. 2-130)", isr(0), 0x00);
    ck("edge mode, IR3 still high: no second request (p. 2-132)", !intr(0));
    set_ir(0, 0);
    for (int l = 0; l < 8; l++) {
        char m[96];
        set_ir(0, 1u << l);
        unsigned v = ack86();
        snprintf(m, sizeof m, "IR%d: vector 0x20 | %d (table, p. 2-125)", l, l);
        ckv(m, v, 0x20 | l);
        wr(0, 0, 0x20);
        set_ir(0, 0);
    }
    init86(0xff);
    set_ir(0, 0x20);
    ckv("ICW2 bits 2..0 are not in the vector: 0xff, IR5 -> 0xfd (p. 2-126)", ack86(), 0xfd);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("MCS-80/85 mode acknowledge (p. 2-124, 2-125)\n");
    reset_all();
    init(0, 0xf6, 0x12, -1, -1);            // A7..A5 = 111, ADI=1 (4), SNGL, no ICW4
    init86(0x08, true);                     // 8086 and AEOI first...
    init(0, 0xf6, 0x12, -1, -1);            // ...then IC4=0
    set_ir(0, 0x20);
    ck("IR5: INT", intr(0));
    ckv("IC4=0 after an 8086 ICW4: MCS-80 mode, first pulse CALL 0xCD (p. 2-125 (f))", inta(), 0xcd);
    ckv("second pulse, interval 4: A7 A6 A5 1 0 1 0 0 = 0xf4 (p. 2-125)", inta(), 0xf4);
    ckv("ISR set before the third pulse (p. 2-124 step 4)", isr(0), 0x20);
    ckv("third pulse: ICW2, A15..A8 (p. 2-125)", inta(), 0x12);
    ckv("normal EOI: ISR still set after the sequence (p. 2-124 step 7)", isr(0), 0x20);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    init(0, 0xf2, 0x34, -1, -1);            // A7..A5 = 111, ADI=0 (8)
    set_ir(0, 0x40);
    inta();
    ckv("interval 8, IR6: A7 A6 1 1 0 0 0 0, A5 not used = 0xf0 (p. 2-125)", inta(), 0xf0);
    ckv("third pulse 0x34", inta(), 0x34);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    init(0, 0x56, 0x00, -1, -1);            // A7..A5 = 010, interval 4
    for (int l = 0; l < 8; l += 7) {
        set_ir(0, 1u << l);
        inta();
        char m[96];
        snprintf(m, sizeof m, "interval 4, IR%d: 010 %d%d%d 00", l, l >> 2 & 1, l >> 1 & 1, l & 1);
        ckv(m, inta(), 0x40 | l << 2);
        inta();
        wr(0, 0, 0x20);
        set_ir(0, 0);
    }
    // AEOI in MCS-80 mode: reset at the end of the THIRD pulse
    init(0, 0x57, 0x00, -1, 0x02);          // IC4, ICW4 AEOI, uPM = 0
    set_ir(0, 0x02);
    ckv("ICW4 uPM=0: CALL on the first pulse (Figure 7)", inta(), 0xcd);
    inta();
    ckv("AEOI, MCS-80: ISR still set after the second pulse (p. 2-124 step 7)", isr(0), 0x02);
    inta();
    ckv("... and reset at the end of the third (p. 2-124 step 7)", isr(0), 0x00);
    set_ir(0, 0);

    // ===================================================================
    printf("AEOI, 8086 mode (p. 2-124 step 6, p. 2-130)\n");
    reset_all();
    init86(0x08, true);
    set_ir(0, 0x10);
    ckv("first pulse: nothing driven", inta(), 0x100);
    ckv("AEOI: ISR set between the pulses", isr(0), 0x10);
    ckv("second pulse: vector", inta(), 0x0c);
    ckv("AEOI: ISR reset at the end of the second pulse (p. 2-124)", isr(0), 0x00);
    set_ir(0, 0x14);                        // IR2 rises, IR4 stays high
    ck("AEOI, edge: the held IR4 makes no new request, IR2 does", intr(0));
    ckv("... IR2's vector", ack86(), 0x0a);
    ck("AEOI, edge: nothing left", !intr(0));
    set_ir(0, 0);

    // ===================================================================
    printf("fully nested mode (p. 2-130)\n");
    reset_all();
    init86(0x08);
    set_ir(0, 0x20);
    ckv("IR5 acknowledged", ack86(), 0x0d);
    set_ir(0, 0x60);
    ck("IR6 (lower) while IR5 in service: no INT (p. 2-130)", !intr(0));
    ckv("... but it is in the IRR", irr(0), 0x40);
    set_ir(0, 0x40);
    set_ir(0, 0x60);
    ck("IR5 again (same level) while in service: no INT (p. 2-130)", !intr(0));
    set_ir(0, 0x64);
    ck("IR2 (higher) while IR5 in service: INT (p. 2-130)", intr(0));
    ckv("... acknowledged as IR2", ack86(), 0x0a);
    ckv("ISR holds both", isr(0), 0x24);
    wr(0, 0, 0x20);
    ckv("non-specific EOI resets the highest IS bit, IR2 (p. 2-130)", isr(0), 0x20);
    wr(0, 0, 0x20);
    ckv("and then IR5", isr(0), 0x00);
    ck("IR5 cleared: a request is pending", intr(0));
    ckv("the IR5 edge inhibited while IR5 was in service was kept in the IRR (Figure 9): IR5", ack86(), 0x0d);
    wr(0, 0, 0x20);
    ckv("then the lower IR6", ack86(), 0x0e);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    set_ir(0, 0x92);
    ckv("IR1, IR4, IR7 together: IR0 highest, so IR1 (p. 2-130)", ack86(), 0x09);
    wr(0, 0, 0x20);
    ckv("then IR4", ack86(), 0x0c);
    wr(0, 0, 0x20);
    ckv("then IR7", ack86(), 0x0f);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // specific EOI
    set_ir(0, 0x40); ack86();
    set_ir(0, 0x42); ack86();
    ckv("IR6 then IR1 in service", isr(0), 0x42);
    wr(0, 0, 0x66);
    ckv("specific EOI on 6 (OCW2 011, L=6) resets only IR6 (p. 2-130)", isr(0), 0x02);
    wr(0, 0, 0x60 | 5);
    ckv("specific EOI on a level not in service changes nothing", isr(0), 0x02);
    wr(0, 0, 0x41);
    ckv("OCW2 010 is no operation, even with L = an in-service level (Figure 8)", isr(0), 0x02);
    wr(0, 0, 0x61);
    ckv("specific EOI on 1", isr(0), 0x00);
    set_ir(0, 0);

    // ===================================================================
    printf("rotation (pp. 2-129, 2-130)\n");
    reset_all();
    init86(0x08);
    wr(0, 1, 0x28);                          // mask IR3 and IR5 for now
    set_ir(0, 0x10); ack86();               // IR4 in service
    set_ir(0, 0x38);                        // IR3, IR5 pending (masked)
    wr(0, 0, 0xa0);                          // rotate on non-specific EOI
    ckv("rotate on non-specific EOI resets IR4 (p. 2-130)", isr(0), 0x00);
    wr(0, 1, 0x00);
    ckv("IR4 now lowest, IR5 highest: IR5 before IR3 (p. 2-130 example)", ack86(), 0x0d);
    wr(0, 0, 0x20);                          // plain EOI: no rotation
    ckv("then IR3", ack86(), 0x0b);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // set priority
    wr(0, 0, 0xc5);
    set_ir(0, 0x41);
    ckv("set priority, bottom = IR5: IR6 highest, before IR0 (p. 2-130)", ack86(), 0x0e);
    wr(0, 0, 0x20);
    ckv("then IR0", ack86(), 0x08);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // non-specific EOI follows the rotated order
    wr(0, 0, 0xc3);                          // bottom 3: 4 5 6 7 0 1 2 3
    set_ir(0, 0x04); ack86();
    set_ir(0, 0x44);
    ck("bottom = 3: IR6 is higher than the IR2 in service", intr(0));
    ack86();
    ckv("IR2 and IR6 in service", isr(0), 0x44);
    wr(0, 0, 0x20);
    ckv("non-specific EOI resets the HIGHEST priority IS bit, IR6 not IR2 (p. 2-130)", isr(0), 0x04);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // rotate on specific EOI
    wr(0, 0, 0xc7);                          // back to IR0 highest
    set_ir(0, 0x01); ack86();
    wr(0, 0, 0xe0 | 1);
    ckv("rotate on specific EOI, L=1: IR0 stays in service", isr(0), 0x01);
    wr(0, 0, 0xe0);
    ckv("rotate on specific EOI, L=0: resets IR0 (p. 2-130)", isr(0), 0x00);
    set_ir(0, 0);
    set_ir(0, 0x03);
    ckv("... and IR0 is now the bottom: IR1 before IR0 (p. 2-130)", ack86(), 0x09);
    wr(0, 0, 0x20);
    ckv("then IR0", ack86(), 0x08);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // a non-specific EOI with nothing in service rotates nothing
    wr(0, 0, 0xc7);
    wr(0, 0, 0xa0);
    set_ir(0, 0x81);
    ckv("rotate on non-specific EOI with no IS bit: priority unchanged, IR0 first", ack86(), 0x08);
    wr(0, 0, 0x20);
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0);

    // rotate in AEOI mode
    reset_all();
    init86(0x08, true);
    wr(0, 0, 0x80);                          // rotate in AEOI: set
    set_ir(0, 0x04);
    ckv("rotate in AEOI: IR2", ack86(), 0x0a);
    set_ir(0, 0x0e);                         // IR1, IR3 rise; IR2 held
    ckv("rotate in AEOI (R=1 SL=0 EOI=0): IR2 became lowest, IR3 before IR1 (p. 2-130)", ack86(), 0x0b);
    ckv("then IR1 (IR3 now lowest, IR4 highest)", ack86(), 0x09);
    set_ir(0, 0);
    wr(0, 0, 0x00);                          // rotate in AEOI: clear
    wr(0, 0, 0xc7);                          // IR0 highest again
    set_ir(0, 0x05);
    ckv("rotate in AEOI cleared (000): IR0", ack86(), 0x08);
    ckv("no rotation: IR2 next, IR0 was not made lowest", ack86(), 0x0a);
    set_ir(0, 0);
    set_ir(0, 0x05);
    ckv("... and IR0 is still the highest", ack86(), 0x08);
    ack86();
    set_ir(0, 0);
    // ICW1 restores IR7 as the bottom
    wr(0, 0, 0xc2);
    init86(0x08);
    set_ir(0, 0x09);
    ckv("ICW1 assigns IR7 priority 7: IR0 highest again (p. 2-125 (c))", ack86(), 0x08);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("masking (pp. 2-123, 2-130, 2-131)\n");
    reset_all();
    init86(0x08);
    wr(0, 1, 0x04);
    set_ir(0, 0x04);
    ck("IR2 masked: no INT (p. 2-128 OCW1)", !intr(0));
    ckv("the IRR is not affected by the IMR (p. 2-132)", irr(0), 0x04);
    set_ir(0, 0x24);
    ck("masking IR2 does not affect the lower IR5 (p. 2-123)", intr(0));
    ckv("IR5", ack86(), 0x0d);
    wr(0, 0, 0x20);
    wr(0, 1, 0x00);
    ck("unmasking IR2 lets its held request through", intr(0));
    ckv("IR2", ack86(), 0x0a);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // special mask mode
    set_ir(0, 0x08); ack86();               // IR3 in service
    set_ir(0, 0x28);                        // IR5 pending
    ck("IR3 in service: IR5 inhibited", !intr(0));
    wr(0, 0, 0x28);                          // ESMM=0 SMM=1: no effect
    wr(0, 1, 0x08);
    ck("OCW3 ESMM=0 SMM=1 does nothing (p. 2-128); IR3 masked, IR5 still inhibited", !intr(0));
    wr(0, 0, 0x68);                          // ESMM=1 SMM=1
    ck("special mask mode, IR3 masked: the lower IR5 is enabled (p. 2-131)", intr(0));
    ckv("IR5 acknowledged", ack86(), 0x0d);
    ckv("IR3 and IR5 in service", isr(0), 0x28);
    wr(0, 0, 0x20);
    ckv("SMM: non-specific EOI does not clear the masked IR3, clears IR5 (p. 2-130)", isr(0), 0x08);
    wr(0, 0, 0x20);
    ckv("... and with only the masked IR3 left, clears nothing", isr(0), 0x08);
    set_ir(0, 0x08);
    set_ir(0, 0x0a);                         // IR1, higher
    ckv("SMM: a higher unmasked IR1 too", ack86(), 0x09);
    wr(0, 0, 0x61);
    set_ir(0, 0x08);
    wr(0, 1, 0x00);
    set_ir(0, 0x48);                         // IR6
    ck("SMM, IR3 unmasked: its IS bit blocks the lower IR6 again", !intr(0));
    wr(0, 1, 0x08);
    ck("IR3 masked again: IR6 enabled", intr(0));
    wr(0, 0, 0x48);                          // ESMM=1 SMM=0: reset special mask
    ck("special mask mode reset (p. 2-131): IR3 in service blocks IR6", !intr(0));
    wr(0, 0, 0x20);
    ckv("normal mask mode: the non-specific EOI clears the masked IR3", isr(0), 0x00);
    wr(0, 1, 0x00);
    ckv("IR6", ack86(), 0x0e);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    wr(0, 0, 0x68);
    init86(0x08);
    set_ir(0, 0x08); ack86();
    set_ir(0, 0x28);
    wr(0, 1, 0x08);
    ck("ICW1 clears special mask mode (p. 2-125 (e))", !intr(0));
    wr(0, 1, 0x00);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("edge and level triggering (pp. 2-125, 2-131, 2-132)\n");
    reset_all();
    init86(0x08);
    set_ir(0, 0x02);
    ack86(); wr(0, 0, 0x20);
    ck("edge: IR1 held high after the EOI makes no new request (p. 2-132)", !intr(0));
    ckv("... and is not in the IRR (the edge latch was cleared, Figure 9)", irr(0), 0x00);
    set_ir(0, 0x00);
    ck("IR1 low: nothing yet", !intr(0));
    set_ir(0, 0x02);
    ck("IR1 low-to-high: a request (p. 2-132)", intr(0));
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0);
    // level
    init86(0x08, false, true);
    set_ir(0, 0x02);
    ck("level: IR1 high requests (p. 2-132)", intr(0));
    inta();
    ckv("level: the IRR bit is reset by the first pulse even with IR1 high (p. 2-124 step 4)", irr(0), 0x00);
    ckv("IR1", inta(), 0x09);
    ck("level, IR1 in service: no INT", !intr(0));
    wr(0, 0, 0x20);
    ck("level: IR1 still high at the EOI interrupts again (p. 2-132)", intr(0));
    ckv("level: the IRR shows it", irr(0), 0x02);
    set_ir(0, 0);
    ck("level: removed, no request", !intr(0));
    // the edge-sense latch and ICW1 (p. 2-125 (a))
    set_ir(0, 0x08);
    init86(0x08);
    ck("ICW1 written with IR3 already high, edge mode: no request (p. 2-125 (a))", !intr(0));
    ckv("... and IRR bit 3 clear", irr(0), 0x00);
    wr(0, 1, 0x00);
    init86(0x08);
    ck("... and still none after a second ICW1 with IR3 high", !intr(0));
    set_ir(0, 0x00);
    set_ir(0, 0x08);
    ck("IR3 low then high after initialisation: the request (p. 2-125 (a))", intr(0));
    ckv("IR3", ack86(), 0x0b);
    wr(0, 0, 0x20);
    set_ir(0, 0x00);
    init86(0x08);
    set_ir(0, 0x10);
    ck("an IR low during ICW1 that rises after it requests (Figure 9: low sets the edge latch)", intr(0));
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0x00);
    // IR4 rises so that the core still samples it LOW on the clock that
    // takes ICW1 and HIGH on the next: two synchronising flops, so the
    // pin moves one clock before the write
    ir[0] = 0x10; clk1();
    init86(0x08);
    settle();
    ck("IR low as ICW1 is taken and high the clock after: the latch's SET outlasts the clear, a request (Figure 9)", intr(0));
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0x08);
    init86(0x08, false, true);
    ck("ICW1 with IR3 high, LTIM=1: the level requests at once (p. 2-126)", intr(0));
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0);
    init86(0x08, false, true);
    set_ir(0, 0x08);
    init86(0x08);
    ck("level to edge by ICW1 with IR3 high: no request until a new edge", !intr(0));
    set_ir(0, 0);
    // a request that goes away before INTA: DEFAULT IR7
    init86(0x08);
    set_ir(0, 0x08);
    ck("IR3: INT", intr(0));
    set_ir(0, 0x00);
    ck("IR3 removed before INTA: INT falls with it (Figure 10)", !intr(0));
    ckv("the CPU acknowledges anyway: DEFAULT IR7, vector 0x0f (p. 2-132)", ack86(), 0x0f);
    ckv("a default IR7 sets no ISR bit (p. 2-132)", isr(0), 0x00);
    init86(0x08, false, true);
    set_ir(0, 0x08);
    set_ir(0, 0x00);
    ckv("level mode too: IR7 (p. 2-132 'in both the edge and level triggered modes')", ack86(), 0x0f);
    ckv("... no ISR bit", isr(0), 0x00);
    init86(0x08);
    set_ir(0, 0x80); ack86();
    set_ir(0, 0x00);
    set_ir(0, 0x80);                         // an edge, inhibited
    set_ir(0, 0x00);
    ckv("a default IR7 during a real IR7's service", ack86(), 0x0f);
    ckv("... leaves its ISR bit set (p. 2-132)", isr(0), 0x80);
    wr(0, 0, 0x20);
    // the IR may go away after the first INTA falls (Figure 10)
    set_ir(0, 0x08);
    inta();
    set_ir(0, 0x00);
    ckv("IR3 removed after the first INTA: still IR3 (Figure 10, 'earliest IR can be removed')", inta(), 0x0b);
    ckv("... in service", isr(0), 0x08);
    wr(0, 0, 0x20);
    // freeze: a higher request between the pulses does not change the vector
    set_ir(0, 0x20);
    inta();
    set_ir(0, 0x21);
    ckv("IR0 rising between the pulses: the frozen IR5 is the vector (p. 2-125, Figure 9)", inta(), 0x0d);
    ck("after the sequence the IR0 request is seen", intr(0));
    ckv("IR0", ack86(), 0x08);
    wr(0, 0, 0x20); wr(0, 0, 0x20);
    set_ir(0, 0);
    // the edge latch is rearmed during the freeze (Figure 9: set by IR low)
    set_ir(0, 0x08);
    inta();
    set_ir(0, 0x00);
    set_ir(0, 0x08);
    inta();
    ck("IR3 low and high again during the sequence: a new request after it", !!(irr(0) & 0x08));
    wr(0, 0, 0x20);
    ckv("IR3 again", ack86(), 0x0b);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("poll command (p. 2-131)\n");
    reset_all();
    init86(0x08);
    set_ir(0, 0x44);
    wr(0, 0, 0x0c);
    ckv("poll: I=1, W = 2 (p. 2-131)", rd(0, 0), 0x82);
    ckv("the poll sets the IS bit (p. 2-131)", isr(0), 0x04);
    ckv("... and clears the IRR bit", irr(0), 0x40);
    ckv("the next read is a status read again: the poll is one read (p. 2-132)", rd(0, 0), 0x40);
    wr(0, 0, 0x20);
    wr(0, 0, 0x0c);
    ckv("poll: IR6", rd(0, 0), 0x86);
    wr(0, 0, 0x20);
    wr(0, 0, 0x0c);
    ckv("poll with no request: I=0 (p. 2-131)", rd(0, 0) & 0x80, 0x00);
    ckv("... sets no IS bit", isr(0), 0x00);
    set_ir(0, 0x00);
    set_ir(0, 0x02);
    wr(0, 0, 0x0c);
    ckv("poll read at A0 = 1 is the poll word too ('the next RD pulse', p. 2-131)", rd(0, 1), 0x81);
    wr(0, 0, 0x20);
    set_ir(0, 0x00);
    set_ir(0, 0x10);
    wr(0, 0, 0x0f);                          // P=1, RR=1, RIS=1
    ckv("P=1 RR=1: polling overrides the status read (p. 2-132)", rd(0, 0), 0x84);
    ckv("... and the RIS of the same OCW3 holds for the next read: the ISR", rd(0, 0), 0x10);
    wr(0, 0, 0x20);
    set_ir(0, 0x00);
    // frozen from WR to RD
    set_ir(0, 0x20);
    wr(0, 0, 0x0c);
    set_ir(0, 0x21);                         // IR0 after the poll command
    ckv("the interrupt is frozen from WR to RD: IR5, not the later IR0 (p. 2-131)", rd(0, 0), 0x85);
    wr(0, 0, 0x20);
    ckv("after the poll IR0 is seen", irr(0), 0x01);
    wr(0, 0, 0x0c);
    rd(0, 0);
    wr(0, 0, 0x20);
    set_ir(0, 0x00);
    set_ir(0, 0x40);
    wr(0, 0, 0x0c);
    set_ir(0, 0x00);                         // removed after the poll command
    ckv("a request removed after the poll command is still polled (frozen)", rd(0, 0), 0x86);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // poll and in-service levels
    set_ir(0, 0x08); ack86();
    set_ir(0, 0x28);
    wr(0, 0, 0x0c);
    ckv("poll with IR3 in service: the lower IR5 is not polled (UNVERIFIED reading, doc)", rd(0, 0) & 0x80, 0x00);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("cascade, slave on master IR3, 8086 mode (pp. 2-126, 2-133)\n");
    reset_all();
    pair_on = true; slave_ir = 3;
    init(0, 0x11, 0x08, 0x08, 0x01);         // master: edge, cascade, IC4; IR3 has a slave
    init(1, 0x11, 0x70, 0x03, 0x01);         // slave: ID 3
    ck("master: CAS2..0 are outputs (SP = 1, p. 2-121)", top->m_cas_oe);
    ck("slave: CAS2..0 are inputs (SP = 0)", !top->s_cas_oe);
    ckv("CAS lines are normally low (p. 2-133)", top->m_cas_out, 0);
    set_ir(1, 0x20);
    settle();
    ck("slave IR5: slave INT (p. 2-133)", intr(1));
    ck("... reaches the master's IR3: master INT", intr(0));
    {
        unsigned b1 = inta();
        ckv("first INTA: nothing on the data bus (p. 2-125)", b1, 0x100);
        ckv("master puts the slave's ID (its IR3) on CAS after the first pulse (p. 2-133)", top->m_cas_out, 3);
        ck("... driven", top->m_cas_oe);
        unsigned b2 = inta();
        ckv("second INTA: the SLAVE's vector, 0x70 | 5; the master stays off (p. 2-126)", b2, 0x75);
    }
    ckv("CAS back to 000 after the last pulse (p. 2-133)", top->m_cas_out, 0);
    ckv("master ISR: IR3 (p. 2-133)", isr(0), 0x08);
    ckv("slave ISR: IR5", isr(1), 0x20);
    wr(1, 0, 0x20);
    ckv("EOI to the slave clears the slave only (p. 2-130, 'issued twice')", isr(1), 0x00);
    ckv("... the master's IR3 stays in service", isr(0), 0x08);
    wr(0, 0, 0x20);
    ckv("EOI to the master", isr(0), 0x00);
    set_ir(1, 0x00);
    // the master's own input
    set_ir(0, 0x02);
    {
        unsigned b1 = inta();
        ckv("master IR1 (no slave): first pulse, nothing driven", b1, 0x100);
        ckv("... CAS stays low: 'non slave inputs leave the cascade line inactive' (p. 2-133)", top->m_cas_out, 0);
        ckv("... the master drives its own vector 0x09", inta(), 0x09);
    }
    ckv("the slave set nothing", isr(1), 0x00);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // fully nested on the master: the slave is locked out while in service
    set_ir(1, 0x20);
    ack86();
    set_ir(1, 0x22);                         // slave IR1, higher than its IR5
    ck("slave: its IR1 is higher than its IR5 in service: slave INT", intr(1));
    ck("normal nested master: the slave's input is in service, master INT stays low (p. 2-133)", !intr(0));
    set_ir(0, 0x01);
    ck("master IR0 (higher than IR3): master INT", intr(0));
    ckv("... master's own vector", ack86(), 0x08);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    wr(1, 0, 0x20);                          // slave EOI (IR5)
    wr(0, 0, 0x20);                          // master EOI (IR3)
    settle();
    ck("after both EOIs the slave's pending IR1 interrupts the master", intr(0));
    ckv("... the slave's IR1", ack86(), 0x71);
    wr(1, 0, 0x20); wr(0, 0, 0x20);
    set_ir(1, 0);
    // slave ID mismatch: nobody answers byte 2
    init(1, 0x11, 0x70, 0x02, 0x01);         // slave now says ID 2
    set_ir(1, 0x10);
    settle();
    inta();
    ckv("slave ID 2, CAS = 3: the slave does not answer (p. 2-126 (b))", inta(), 0x100);
    ckv("... and sets no ISR bit", isr(1), 0x00);
    ckv("the master's IR3 is in service", isr(0), 0x08);
    wr(0, 0, 0x20);
    set_ir(1, 0);

    // ===================================================================
    printf("special fully nested mode (p. 2-133)\n");
    reset_all();
    pair_on = true; slave_ir = 3;
    init(0, 0x11, 0x08, 0x08, 0x11);         // SFNM, 8086
    init(1, 0x11, 0x70, 0x03, 0x01);
    set_ir(1, 0x20);
    settle();
    ckv("slave IR5", ack86(), 0x75);
    set_ir(1, 0x22);
    settle();
    ck("SFNM: a higher request from the slave in service reaches the CPU (p. 2-133 (a))", intr(0));
    ckv("... the slave's IR1", ack86(), 0x71);
    ckv("master ISR: still just IR3", isr(0), 0x08);
    ckv("slave ISR: IR1 and IR5", isr(1), 0x22);
    wr(1, 0, 0x20);
    ckv("non-specific EOI to the slave, then read its ISR: not empty (p. 2-133 (b))", isr(1), 0x20);
    wr(1, 0, 0x20);
    ckv("second EOI: the slave's ISR is empty", isr(1), 0x00);
    wr(0, 0, 0x20);
    ckv("then the EOI to the master (p. 2-133 (b))", isr(0), 0x00);
    set_ir(1, 0);
    set_ir(1, 0x20);
    settle();
    ack86();
    set_ir(0, 0x20);                         // master IR5, lower than IR3
    ck("SFNM: a lower master input is still blocked by IR3 in service", !intr(0));
    set_ir(0, 0);
    wr(1, 0, 0x20); wr(0, 0, 0x20);
    set_ir(1, 0);
    set_ir(0, 0x02); ack86();
    set_ir(0, 0x00); set_ir(0, 0x02);
    ck("SFNM: a master input with no slave is not re-entered (only slaves, p. 2-133 (a))", !intr(0));
    wr(0, 0, 0x20);
    ack86(); wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("cascade, slave on master IR2 (the PC/AT wiring)\n");
    reset_all();
    pair_on = true; slave_ir = 2;
    init(0, 0x11, 0x08, 0x04, 0x01);         // master: IR2 has a slave
    init(1, 0x11, 0x70, 0x02, 0x01);         // slave ID 2
    set_ir(1, 0x02);                         // slave IR1 (IRQ9)
    settle();
    inta();
    ckv("CAS = 2 after the first pulse", top->m_cas_out, 2);
    ckv("the slave's vector 0x71", inta(), 0x71);
    ckv("master ISR: IR2", isr(0), 0x04);
    ckv("slave ISR: IR1", isr(1), 0x02);
    wr(1, 0, 0x20); wr(0, 0, 0x20);
    set_ir(1, 0x00);
    set_ir(0, 0x08);                         // master IR3 is not a slave input any more
    inta();
    ckv("master IR3, no slave: CAS low", top->m_cas_out, 0);
    ckv("... the master's vector 0x0b", inta(), 0x0b);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    // a default IR7 from a slave
    set_ir(1, 0x10);
    settle();
    ck("slave IR4 requests", intr(0));
    set_ir(1, 0x00);
    settle();
    inta();
    ckv("master: its IR2 dropped too, so its own default IR7, CAS low", top->m_cas_out, 0);
    ckv("master vector 0x0f", inta(), 0x0f);
    // the slave's request drops between the pulses: the slave's default IR7
    set_ir(1, 0x10);
    settle();
    inta();
    set_ir(1, 0x00);
    settle();
    ckv("slave IR4 removed after the first pulse: the slave was frozen, still IR4", inta(), 0x74);
    wr(1, 0, 0x20); wr(0, 0, 0x20);
    set_ir(1, 0);

    // ===================================================================
    printf("cascade, MCS-80/85 mode (p. 2-124, 2-126)\n");
    reset_all();
    pair_on = true; slave_ir = 3;
    init(0, 0x34, 0x40, 0x08, -1);           // A7..A5=001, interval 4, cascade, no ICW4
    init(1, 0xd4, 0x50, 0x03, -1);           // A7..A5=110, interval 4, ID 3
    set_ir(1, 0x40);                         // slave IR6
    settle();
    ckv("first pulse: the MASTER releases CALL (p. 2-126 (a))", inta(), 0xcd);
    ckv("CAS = 3", top->m_cas_out, 3);
    ckv("second pulse: the slave's low address, 110 110 00 (p. 2-126)", inta(), 0xd8);
    ckv("CAS held to the third pulse (p. 2-133)", top->m_cas_out, 3);
    ckv("third pulse: the slave's ICW2 (p. 2-126)", inta(), 0x50);
    ckv("CAS low after it", top->m_cas_out, 0);
    ckv("master ISR IR3", isr(0), 0x08);
    ckv("slave ISR IR6", isr(1), 0x40);
    wr(1, 0, 0x20); wr(0, 0, 0x20);
    set_ir(1, 0);
    set_ir(0, 0x01);
    inta();
    ckv("master IR0 (no slave): master's low address 001 000 00", inta(), 0x20);
    ckv("master's ICW2", inta(), 0x40);
    wr(0, 0, 0x20);
    set_ir(0, 0);

    // ===================================================================
    printf("default IR7 on a master with a slave on IR7 (p. 2-124)\n");
    reset_all();
    init(0, 0x11, 0x08, 0x80, 0x01);         // IR7 has a slave
    set_ir(0, 0x01);
    set_ir(0, 0x00);
    inta();
    ckv("default IR7: the CAS lines look like IR7 was requested, 7 (p. 2-124)", top->m_cas_out, 7);
    ckv("... and the master leaves byte 2 to the slave: not driven", inta(), 0x100);
    ckv("CAS low after", top->m_cas_out, 0);

    // ===================================================================
    printf("buffered mode and SP/EN (pp. 2-121, 2-126, 2-133)\n");
    reset_all();
    sp[0] = 0;                               // the SP pin says slave...
    init(0, 0x11, 0x08, 0x00, 0x0d);         // ...BUF=1 M/S=1: master, 8086
    ck("BUF=1: SP/EN is an output (p. 2-126)", top->m_en_oe);
    ck("BUF=1 M/S=1: master whatever the pin says: CAS outputs (p. 2-126)", top->m_cas_oe);
    ck("EN high (inactive) while the bus is not driven", top->m_en_out);
    top->m_cs = 1; top->m_rd = 1; top->m_a0 = 1; board(); top->eval();
    ck("EN low while a read drives the bus (p. 2-133)", !top->m_en_out && top->m_dout_oe);
    clk1(); top->m_cs = top->m_rd = 0; clk1();
    set_ir(0, 0x10);
    inta();
    ck("first 8086 pulse: not driven, EN high", last_en[0]);
    inta();
    ck("second pulse: driven, EN low", !last_en[0]);
    wr(0, 0, 0x20);
    set_ir(0, 0);
    sp[0] = 1;
    init(0, 0x11, 0x08, 0x03, 0x09);         // BUF=1 M/S=0: slave ID 3
    ck("BUF=1 M/S=0: slave whatever the pin says: CAS inputs (p. 2-126)", !top->m_cas_oe);
    set_ir(0, 0x04);
    ckv("a buffered slave, CAS = 0 (not its ID): no byte", (inta(), inta()), 0x100);
    set_ir(0, 0);
    sp[0] = 0;
    init(0, 0x11, 0x08, 0x03, 0x05);         // BUF=0, M/S=1
    ck("BUF=0: M/S has no function, the SP pin (0) makes a slave (p. 2-126)", !top->m_cas_oe);
    ck("BUF=0: SP/EN is an input", !top->m_en_oe);
    sp[0] = 1;
    board(); top->eval();
    ck("SP = 1: master (p. 2-121)", top->m_cas_oe);
    init(0, 0x10, 0x08, 0x00, -1);
    ck("ICW1 with IC4=0 clears BUF (p. 2-125 (f)): SP/EN an input", !top->m_en_oe);

    printf("tb_i8259a: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
