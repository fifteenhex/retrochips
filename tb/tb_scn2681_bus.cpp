// tb_scn2681_bus.cpp - the SCN2681 behind its pins: CEN/RDN/WRN cycles,
// X1/CLK as a level, RESET, the serial and port pins.
//
//     make check-scn2681_bus
//
// Expectations are from the SCN2681 data sheet (Signetics 1986
// Microprocessor data manual, "p." = book page) and written out where
// used. The core's behaviour is tb_scn2681's business; this checks the
// cycle: when a write lands, when a read's side effects happen, which
// pins drive D7..D0, that CEN can be the strobe, that X1/CLK times the
// part.
//
// Time: the core clock is the unit. X1/CLK is a square wave of 10 core
// clocks (5 high, 5 low), so 96 X1 periods are 960 clocks.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vscn2681_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vscn2681_bus *top;
static int fails, checks;
static uint64_t cyc;
static std::vector<uint8_t> lg;   // TxDA after each clock, since mark()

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

static void clk1() {
    top->x1 = (cyc % 10) < 5;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    cyc++;
    lg.push_back(top->txda);
}
static void clks(int n) { for (int i = 0; i < n; i++) clk1(); }

static void idle_bus() { top->cen_n = 1; top->rdn = 1; top->wrn = 1; top->eval(); }

static void wr(int a, uint8_t v) {
    top->a = a; top->d_in = v; top->cen_n = 0; clks(2);
    top->wrn = 0; clks(6);
    top->wrn = 1; clks(2);
    idle_bus(); clks(4);
}
static uint8_t rd(int a) {
    top->a = a; top->cen_n = 0; clks(2);
    top->rdn = 0; clks(6);
    top->eval();
    uint8_t v = top->d_out;
    top->rdn = 1; clks(2);
    idle_bus(); clks(4);
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vscn2681_bus;
    top->rxda = 1; top->rxdb = 1; top->ip = 0x7f;
    idle_bus();
    top->reset = 1; clks(20); top->reset = 0; clks(20);

    printf("write and read cycles (p. 2-190, Figure 2 p. 2-204)\n");
    wr(0x0, 0x13); wr(0x0, 0x07);        // MR1A, MR2A
    wr(0x2, 0x10);                       // reset MR pointer
    ckv("WRN cycle wrote MR1A, RDN cycle reads it", rd(0x0), 0x13);
    ckv("the read moved the pointer: MR2A", rd(0x0), 0x07);

    // a read's side effect at the END of the cycle: hold RDN low, the
    // pointer must not move while it is low
    wr(0x2, 0x10);
    top->a = 0; top->cen_n = 0; clks(2);
    top->rdn = 0; clks(6);
    uint8_t first = top->d_out;
    ck("D7..D0 driven during the read (CEN and RDN low)", top->d_oe == 1);
    clks(20);
    ckv("RDN still low: still MR1A (no side effect yet)", top->d_out, first);
    top->rdn = 1; top->eval();
    ck("RDN high: D7..D0 released at once", top->d_oe == 0);
    clks(2); idle_bus(); clks(4);
    ckv("after the cycle: the pointer moved", rd(0x0), 0x07);

    // a write lands on the rising edge of WRN
    top->a = 0xe; top->d_in = 0x81; top->cen_n = 0; clks(2);
    top->wrn = 0; clks(10);
    ckv("WRN low: set-output-port not yet done", top->op, 0xff);
    ck("no D7..D0 drive on a write", top->d_oe == 0);
    top->wrn = 1; clks(4);
    ckv("WRN high: OP7 and OP0 low", top->op, 0x7e);
    idle_bus(); clks(4);

    // CEN as the strobe: RDN and WRN held, CEN pulsed (p. 2-203 note 8)
    top->a = 0xf; top->d_in = 0x01; top->wrn = 0; clks(4);
    ckv("WRN low without CEN: nothing", top->op, 0x7e);
    top->cen_n = 0; clks(6);
    top->cen_n = 1; clks(4);
    ckv("CEN pulse with WRN low: reset-output-port bit 0", top->op, 0x7f);
    top->wrn = 1; clks(4);
    wr(0x2, 0x10);
    top->a = 0; top->rdn = 0; clks(4);
    ck("RDN low without CEN: D7..D0 not driven", top->d_oe == 0);
    top->cen_n = 0; clks(6);
    ck("CEN low too: driven", top->d_oe == 1);
    ckv("... MR1A", top->d_out, 0x13);
    top->cen_n = 1; clks(4);
    top->rdn = 1; clks(4);
    ckv("the CEN-strobed read moved the pointer", rd(0x0), 0x07);

    printf("X1/CLK times the part (p. 2-193, Table 3 p. 2-201)\n");
    wr(0x2, 0x10);
    wr(0x0, 0x13); wr(0x0, 0x07);
    wr(0x1, 0xcc);                       // 38.4K: 16X = X1/6, a bit = 96 X1
    wr(0x2, 0x04);                       // enable Tx
    lg.clear();
    wr(0x3, 0xfe);                       // start, D0 = 0, then ones
    clks(96 * 10 * 4);
    long t0 = -1, t1 = -1;
    for (size_t i = 0; i < lg.size(); i++) if (!lg[i]) { t0 = (long)i; break; }
    for (size_t i = t0 < 0 ? lg.size() : t0; i < lg.size(); i++) if (lg[i]) { t1 = (long)i; break; }
    ckv("start + D0 = 2 bits = 192 X1 = 1920 clocks", (unsigned)(t1 - t0), 1920);

    printf("interrupt and input pins (p. 2-190, p. 2-193)\n");
    wr(0x5, 0x01);                       // IMR: TxRDYA
    ck("TxRDYA with IMR[0]: INTRN pulled", top->intr_pull == 1);
    wr(0x5, 0x00);
    ck("IMR cleared: released", top->intr_pull == 0);
    top->ip = 0x2a; clks(4);
    ckv("input port read through the pins", rd(0xd), 0xaa);
    top->ip = 0x7f; clks(4);

    printf("RESET pin (p. 2-190)\n");
    wr(0xe, 0xff);
    ckv("OPR set: OP pins low", top->op, 0x00);
    top->reset = 1; clks(10); top->reset = 0; clks(10);
    ckv("RESET: OP pins high", top->op, 0xff);
    ckv("RESET: SRA cleared (transmitter disabled)", rd(0x1), 0x00);

    printf("tb_scn2681_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
