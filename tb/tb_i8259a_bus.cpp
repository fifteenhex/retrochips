// tb_i8259a_bus.cpp - the 8259A behind its pins: /CS /RD /WR A0 D7..D0
// and /INTA asynchronous to the core clock, CAS2..0 and SP/EN.
//
//     make check-i8259a_bus
//
// Expectations from the data sheet (1983 Intel Microprocessors and
// Peripherals Handbook): Table 1 p. 2-121, the read/write and INTA
// descriptions pp. 2-123..2-126, buffered and cascade modes p. 2-133,
// the A.C. characteristics and waveforms pp. 2-134..2-137. The core's
// behaviour is tb_i8259a's business; this checks the strobes around it.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8259a_bus.h"
#include "verilated.h"
#include <cstdio>

static Vi8259a_bus *top;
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

// en_ok: during every clock so far, SP/EN (when an output) was low
// exactly when D7..D0 were driven
static bool en_ok = true;
static void clk1() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (top->sp_en_oe && top->sp_en_out == top->d_oe) en_ok = false;
}
static void clks(int n) { for (int i = 0; i < n; i++) clk1(); }

// A bus write: A0 and /CS first, /WR low for 6 clocks with junk on the
// bus as it falls and the byte only for the last four (data is set up to
// /WR RISING, TDVWH p. 2-134), then A0 and the data change with /WR
// rising (hold 0 ns, TWHAX and TWHDX for the 8259A).
static void bus_wr(int a0, unsigned v) {
    top->a0 = a0; top->cs_n = 0; top->d_in = v ^ 0x5a; clks(1);
    top->wr_n = 0; clks(2);
    top->d_in = v; clks(4);
    top->wr_n = 1; top->d_in = 0xee; top->a0 = !a0; clks(1);
    top->cs_n = 1; clks(3);
}
// A bus read: returns the byte if D7..D0 were driven with the same value
// on every clock from the fourth of /RD low to its end, 0x100 if not
// driven, 0x200 if the value moved.
static unsigned bus_rd(int a0) {
    top->a0 = a0; top->cs_n = 0; clks(1);
    top->rd_n = 0; clks(3);
    unsigned v = top->d_oe ? top->d_out : 0x100;
    for (int i = 0; i < 5; i++) {
        unsigned w = top->d_oe ? top->d_out : 0x100;
        if (w != v) v = 0x200;
        clk1();
    }
    top->rd_n = 1; clks(1);
    top->cs_n = 1; clks(3);
    return v;
}
// One /INTA pulse, /CS held HIGH (INTA is independent of /CS, p. 2-121).
// Returns the byte as for bus_rd; `early` reports whether D7..D0 were
// driven at any time before the pulse or after it.
static bool early;
static unsigned bus_inta() {
    early = early || top->d_oe;
    top->inta_n = 0; clks(3);
    unsigned v = top->d_oe ? top->d_out : 0x100;
    for (int i = 0; i < 5; i++) {
        unsigned w = top->d_oe ? top->d_out : 0x100;
        if (w != v) v = 0x200;
        clk1();
    }
    top->inta_n = 1; top->eval();
    early = early || top->d_oe;
    clks(4);
    early = early || top->d_oe;
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8259a_bus;
    top->cs_n = 1; top->rd_n = 1; top->wr_n = 1; top->inta_n = 1;
    top->sp_en_in = 1; top->ir = 0; top->cas_in = 0;
    top->rst = 1; clks(4); top->rst = 0; clks(4);

    printf("bus (p. 2-121, 2-123)\n");
    top->cs_n = 1; top->rd_n = 0; clks(4);
    ck("/RD with /CS high: D7..D0 not driven (p. 2-121)", !top->d_oe);
    top->rd_n = 1; clks(4);
    bus_wr(0, 0x13);            // ICW1: edge, single, IC4
    bus_wr(1, 0x08);            // ICW2
    bus_wr(1, 0x01);            // ICW4: 8086
    bus_wr(1, 0x5a);            // OCW1
    ckv("ICW1, ICW2, ICW4, OCW1 through the pins: IMR = 5a, latched while /WR was low",
        bus_rd(1), 0x5a);
    top->cs_n = 1; top->a0 = 1; top->d_in = 0xff;
    top->wr_n = 0; clks(6); top->wr_n = 1; clks(4);
    ckv("/WR with /CS high writes nothing (p. 2-121)", bus_rd(1), 0x5a);
    bus_wr(1, 0x00);
    ckv("A0 = 0 read after initialisation: the IRR (p. 2-132)", bus_rd(0), 0x00);

    printf("8086 INTA through the pins (p. 2-124, 2-125)\n");
    top->ir = 0x08; clks(6);
    ck("IR3: INT high (p. 2-121)", top->intr);
    ckv("the IRR shows it, driven steadily for the whole /RD", bus_rd(0), 0x08);
    early = false;
    ckv("first /INTA: D7..D0 not driven (p. 2-124)", bus_inta(), 0x100);
    ckv("second /INTA, /CS high: the vector 0x0b, held for the whole pulse", bus_inta(), 0x0b);
    ck("... and not driven before or after either pulse", !early);
    bus_wr(0, 0x0b);
    ckv("ISR: IR3", bus_rd(0), 0x08);
    bus_wr(0, 0x20);
    ckv("EOI through the pins", bus_rd(0), 0x00);
    top->ir = 0; clks(6);

    printf("poll through the pins (p. 2-131)\n");
    top->ir = 0x20; clks(6);
    bus_wr(0, 0x0c);
    ckv("poll word 0x85 held for the whole /RD although the IS bit lands at its start",
        bus_rd(0), 0x85);
    ckv("the poll set IR5 in service (RIS still selected)", bus_rd(0), 0x20);
    bus_wr(0, 0x20);
    top->ir = 0; clks(6);
    top->ir = 0x02; clks(6);
    bus_wr(0, 0x0c);
    top->cs_n = 1; top->rd_n = 0; clks(6); top->rd_n = 1; clks(4);
    ckv("/RD with /CS high does not take the poll", bus_rd(0), 0x81);
    bus_wr(0, 0x20);
    top->ir = 0; clks(6);

    printf("buffered mode: SP/EN as EN (p. 2-133)\n");
    top->sp_en_in = 0;          // what an output pin reads back: ignored
    bus_wr(0, 0x11);            // ICW1: edge, cascade, IC4
    bus_wr(1, 0x40);
    bus_wr(1, 0x08);            // ICW3: IR3 has a slave
    bus_wr(1, 0x0d);            // ICW4: BUF, M/S = master, 8086
    ck("BUF = 1: SP/EN is an output", top->sp_en_oe);
    ck("BUF = 1, M/S = 1: master, CAS outputs", top->cas_oe);
    en_ok = true;
    ckv("a read in buffered mode", bus_rd(1), 0x00);
    top->ir = 0x02; clks(6);
    early = false;
    bus_inta();
    ckv("master IR1, 8086: vector 0x41", bus_inta(), 0x41);
    ck("EN was low exactly while D7..D0 were driven (p. 2-133)", en_ok);
    bus_wr(0, 0x20);
    top->ir = 0; clks(6);

    printf("cascade pins (p. 2-133)\n");
    top->ir = 0x08; clks(6);
    bus_inta();
    ckv("first pulse on a slave input: CAS = 3", top->cas_out, 3);
    ckv("... the master leaves byte 2 to the slave", bus_inta(), 0x100);
    ckv("CAS low again after the second pulse", top->cas_out, 0);
    bus_wr(0, 0x20);
    top->ir = 0; clks(6);
    top->sp_en_in = 0;
    bus_wr(0, 0x11);
    bus_wr(1, 0x70);
    bus_wr(1, 0x03);            // ICW3: slave ID 3
    bus_wr(1, 0x01);            // not buffered: SP (0) makes a slave
    ck("SP = 0, not buffered: slave, CAS inputs, SP/EN an input", !top->cas_oe && !top->sp_en_oe);
    top->ir = 0x04; clks(6);
    top->cas_in = 0; bus_inta();
    top->cas_in = 3; clks(1);   // the master's CAS, set up before pulse 2 (TCVIAL)
    ckv("slave, CAS = 3 = its ID: the vector 0x72 (p. 2-126)", bus_inta(), 0x72);
    top->cas_in = 0;
    bus_wr(0, 0x20);
    top->ir = 0; clks(6);
    top->ir = 0x04; clks(6);
    bus_inta();
    top->cas_in = 2; clks(1);
    ckv("slave, CAS = 2: no byte", bus_inta(), 0x100);
    top->cas_in = 0;

    printf("tb_i8259a_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
