// tb_cd2401_bus.cpp - the CD2401 behind its slave bus cycle, through
// the pins: the rules of the data sheet's 5.1, 5.2.4, 5.2.5.1 and Table 1.
//
//     make check-cd2401_bus
//
// [DS] is Intel 227-04631-0 (2001). Expectations are written from its
// statements, never from a run. The core's own behaviour is
// tb_cd2401's business; here only the cycle.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vcd2401_bus.h"
#include "verilated.h"
#include <cstdio>

static Vcd2401_bus *top;
static int fails, checks;
static long clks, clk_periods;
static const int HALF = 3;          // clks per half CLK period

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

static int busclk_rises;
static void tick() {
    if (clks % HALF == 0) {
        top->clk_pin = !top->clk_pin;
        if (top->clk_pin) clk_periods++;
    }
    int bc = top->busclk;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (!bc && top->busclk) busclk_rises++;
    clks++;
}
static void ticks(int n) { for (int i = 0; i < n; i++) tick(); }

static void idle_bus() {
    top->cs_n = 1; top->ds_n = 1; top->rw = 1; top->iackin_n = 1;
    top->siz = 1; top->a = 0; top->ad_in = 0;
}

// a slave cycle: strobes low, wait for DTACK*, strobes high, wait for
// its release; returns what A/D carried while DTACK* was low
static int dtack_held;
static int dtack_seen, oe_seen, dt_after_ds, iackout_seen, datdir_seen, daten_seen;
static unsigned cycle(int rw, int siz, int a, unsigned ad, int iack = 0, int limit = 200) {
    top->rw = rw; top->siz = siz; top->a = a; top->ad_in = ad;
    if (iack) top->iackin_n = 0; else top->cs_n = 0;
    top->ds_n = 0;
    dtack_seen = 0; oe_seen = 0; iackout_seen = 0; datdir_seen = -1; daten_seen = 0;
    unsigned v = 0;
    int n = 0;
    while (n++ < limit) {
        tick();
        if (!top->iackout_n) iackout_seen = 1;
        if (top->datdir_oe) datdir_seen = top->datdir_n;
        if (top->daten_oe && !top->daten_n) daten_seen = 1;
        if (top->dtack_pull) {
            dtack_seen = 1;
            ticks(2);
            oe_seen = top->ad_oe;
            v = top->ad_out;
            dtack_held = 1;
            for (int i = 0; i < 12; i++) { tick(); if (!top->dtack_pull) dtack_held = 0; }
            break;
        }
    }
    top->ds_n = 1; top->cs_n = 1; top->iackin_n = 1;
    dt_after_ds = 0;
    for (int i = 0; i < 10; i++) { tick(); if (i > 4 && top->dtack_pull) dt_after_ds = 1; }
    oe_seen = oe_seen && !top->ad_oe;   // driven during, released after
    return v;
}
static unsigned rd8(int a) { return cycle(1, 1, a, 0); }
static void wr8(int a, unsigned v) { cycle(0, 1, a, (a & 1) ? (0xa500 | v) : (v << 8 | 0x5a)); }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vcd2401_bus;
    idle_bus();
    top->bgin_n = 1;
    top->rxd = 0xf; top->cts_n = 0xf; top->dcd_n = 0xf; top->dsr_n = 0xf;
    top->por = 1; top->reset_n = 0;
    ticks(20);
    top->por = 0;
    ticks(40);
    printf("RESET*, CLK, BUSCLK ([DS] figure 17, 5.1, 8.1.1)\n");
    ck("BUSCLK held low during RESET* (figure 17)", busclk_rises == 0 && !top->busclk);
    top->reset_n = 1;
    long p0 = clk_periods;
    busclk_rises = 0;
    ticks(6 * HALF * 2);
    long cp = clk_periods - p0;
    ck("BUSCLK runs at CLK / 2 after RESET* rises (table 1)", busclk_rises >= cp / 2 - 1 && busclk_rises <= cp / 2 + 1);
    ckv("GFRCR reads 0 while the firmware initialises (8.1.1)", rd8(0x81), 0x00);
    while (clk_periods - p0 < 1024 + 20) tick();
    ckv("then nonzero: the core is clocked by the CLK pin", rd8(0x81), 0x0d0d);

    printf("host cycles ([DS] 5.1.1, 5.1.2, table 1)\n");
    wr8(0xee, 0x02);                 // CAR, even: A/D[15:8]
    ck("a write cycle ends with DTACK* (5.1.1)", dtack_seen);
    ck("... held while DS* is low (5.1.1)", dtack_held);
    ck("... and released after DS* rises", !dt_after_ds);
    ckv("DATDIR* towards the chip during a write (high) (table 1)", datdir_seen, 1);
    ck("DATEN* low with CS* and DS* (table 1)", daten_seen);
    unsigned v = rd8(0xee);
    ckv("even address: the byte from A/D[15:8] (5.1.2, Motorola)", v >> 8, 0x02);
    ckv("... a read drives all sixteen bits: the byte on both halves (5.6.1)", v & 0xff, 0x02);
    ck("... the data driven during the cycle and released after", oe_seen);
    ckv("DATDIR* towards the system during a read (low)", datdir_seen, 0);
    wr8(0x09, 0x44);                 // LIVR of channel 2, odd: A/D[7:0]
    ckv("odd address: the byte from A/D[7:0]", rd8(0x09) & 0xff, 0x44);
    cycle(0, 2, 0x24, 0x1234);       // RTPR word, SIZ 10
    ckv("16-bit write: A/D[15:8] to the even byte (RTPRh)", rd8(0x24) >> 8, 0x12);
    ckv("... A/D[7:0] to the odd byte (RTPRl)", rd8(0x25) & 0xff, 0x34);
    ckv("16-bit read", cycle(1, 2, 0x24, 0), 0x1234);
    cycle(0, 0, 0xee, 0x0101);       // SIZ 00: 32 bits
    ck("SIZ 00 (32-bit): DTACK* all the same (table 1 note 1)", dtack_seen);
    ckv("... and no access: CAR still 2", rd8(0xee) >> 8, 0x02);
    cycle(0, 3, 0xee, 0x0101);       // SIZ 11: three bytes
    ck("SIZ 11: DTACK*", dtack_seen);
    ckv("... no access", rd8(0xee) >> 8, 0x02);
    // DS* without CS* is somebody else's cycle
    top->rw = 1; top->siz = 1; top->a = 0x81; top->ds_n = 0;
    ticks(40);
    ck("DS* with CS* high: no DTACK* (5.1.1)", !top->dtack_pull && !top->ad_oe);
    ck("... DATEN* and DATDIR* float (table 1)", !top->daten_oe && !top->datdir_oe);
    top->ds_n = 1;
    ticks(10);

    printf("acknowledge cycles ([DS] 5.2.4, 5.2.5.1)\n");
    cycle(1, 1, 0x02, 0, 1, 60);
    ck("nothing pending: the acknowledge goes out on IACKOUT* (5.2.5.1 rule 1)", iackout_seen);
    ck("... and DTACK* is not asserted", !dtack_seen);
    wr8(0xe0, 0x02);                 // TPILR
    wr8(0xe1, 0x03);                 // RPILR
    wr8(0xee, 0x01);                 // CAR 1
    wr8(0x09, 0x60);                 // LIVR
    wr8(0x11, 0x01);                 // IER TxD: the empty FIFO requests
    ticks(20);
    ck("IREQ2* pulled low (5.2.4: open drain)", top->ireq_pull == 0x2);
    cycle(1, 1, 0x03, 0, 1, 60);
    ck("pending transmit, acknowledge at the receive level: passed on (rule 2)", iackout_seen && !dtack_seen);
    v = cycle(1, 1, 0x02, 0, 1, 60);
    ck("at TPILR's level: DTACK* (rule 3)", dtack_seen);
    ck("... not passed on", !iackout_seen);
    ckv("... the vector on A/D[7:0] (figure 4): LIVR | 10", v & 0xff, 0x62);
    ck("... DATEN* low (t67)", daten_seen);
    ckv("... in the service: STK x80 (8.5.1.4)", rd8(0xe2) >> 8, 0x80);
    ck("IREQ2* released by the acknowledge", top->ireq_pull == 0);
    wr8(0x11, 0x00);
    wr8(0x85, 0x08);                 // TEOIR
    ckv("TEOIR ends it: STK 00", rd8(0xe2) >> 8, 0x00);
    top->bgin_n = 0; ticks(2);
    ck("BGOUT* follows BGIN*: no bus request (table 1)", !top->bgout_n);
    top->bgin_n = 1; ticks(2);
    ck("... high again", top->bgout_n);

    printf("tb_cd2401_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
