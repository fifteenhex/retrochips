// tb_mc146818_bus.cpp - the MC146818 behind its multiplexed AS/DS bus.
//
//     make check-mc146818_bus
//
// The cycles are the data sheet's (ADI-856-R1, pp. 3-706..3-708 and
// Figures 2-4, 9): the address on AD0..AD7 while AS is high, latched as
// AS falls; MOTEL picks the bus from the level of DS during AS (low:
// Motorola, DS and R/W; high: Intel, /RD and /WR); data driven by the
// chip during DS high (Motorola read) or /RD low (Intel), taken from the
// bus at the trailing edge of DS (Motorola write) or of /WR (Intel).
// Core clocks per phase: AS high 4, gap 2, strobe 6, idle 4. OSC1 runs
// throughout with a period of 16 core clocks.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc146818_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vmc146818_bus *top;
static int fails, checks;
static long nclk, osc_rises;
static bool drove_bad;     // drove AD outside a read's data phase
static bool in_read_phase;

static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        if (nclk % 8 == 0) {
            top->osc1 = !top->osc1;
            if (top->osc1) osc_rises++;
        }
        nclk++;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        if (top->ad_oe && !in_read_phase) drove_bad = true;
    }
}

// Motorola cycle: DS low while AS is high. Returns AD at the end of DS.
static uint8_t mot(bool read, uint8_t a, uint8_t d, bool ce = true,
                   uint8_t d_early = 0, bool change = false) {
    top->ce_n = !ce;
    top->ds = 0; top->rw = read; top->as = 1; top->ad_in = a;
    clk(4);
    top->as = 0;
    clk(2);
    if (!read) top->ad_in = change ? d_early : d;
    top->ds = 1;
    in_read_phase = read && ce;
    uint8_t v = 0xee;
    for (int i = 0; i < 6; i++) {
        if (change && i == 3) top->ad_in = d;
        clk();
        v = top->ad_oe ? top->ad_out : 0xee;
    }
    top->ds = 0;
    // the write data hold time is 0 ns (5 V column): the bus may change
    // on the very edge, so the chip must use what it saw before it
    if (!read) top->ad_in = (uint8_t)~d;
    top->eval();
    in_read_phase = false;
    if (top->ad_oe) drove_bad = true;     // must release as DS falls
    clk(4);
    top->rw = 1;
    return v;
}
// Motorola data phase only (address left latched from before).
static uint8_t mot_data(bool read, uint8_t d) {
    top->ce_n = 0; top->rw = read; top->ad_in = d;
    top->ds = 1;
    in_read_phase = read;
    uint8_t v = 0xee;
    for (int i = 0; i < 6; i++) { clk(); v = top->ad_oe ? top->ad_out : 0xee; }
    top->ds = 0; top->eval(); in_read_phase = false;
    clk(4);
    top->rw = 1;
    return v;
}
// Intel cycle: /RD (DS) and /WR (RW) high while ALE (AS) is high.
static uint8_t intel(bool read, uint8_t a, uint8_t d, bool ce = true,
                     uint8_t d_early = 0, bool change = false) {
    top->ce_n = !ce;
    top->ds = 1; top->rw = 1; top->as = 1; top->ad_in = a;
    clk(4);
    top->as = 0;
    clk(2);
    if (!read) top->ad_in = change ? d_early : d;
    if (read) top->ds = 0; else top->rw = 0;
    in_read_phase = read && ce;
    uint8_t v = 0xee;
    for (int i = 0; i < 6; i++) {
        if (change && i == 3) top->ad_in = d;
        clk();
        v = top->ad_oe ? top->ad_out : 0xee;
    }
    top->ds = 1; top->rw = 1;
    if (!read) top->ad_in = (uint8_t)~d;  // hold time 0 ns, as above
    top->eval();
    in_read_phase = false;
    if (top->ad_oe) drove_bad = true;     // must release as /RD rises
    clk(4);
    return v;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc146818_bus;
    top->reset_n = 1; top->ps = 1; top->ckfs = 0; top->ce_n = 1;
    top->por = 1;
    clk(8);
    top->por = 0;
    clk(8);
    drove_bad = false;

    printf("Motorola bus (DS low during AS)\n");
    mot(false, 0x0a, 0x60);                 // divider reset while we work
    mot(false, 0x20, 0x5a);
    ckv("write then read a RAM byte", mot(true, 0x20, 0), 0x5a);
    mot(false, 0x21, 0x11, false);
    ckv("/CE high: the write does nothing", mot(true, 0x21, 0), 0x00);
    ckv("/CE high: a read leaves AD undriven", mot(true, 0x20, 0, false), 0xee);
    mot(false, 0xe2, 0x77);                 // AD7, AD6 set: not address bits
    ckv("only AD0..AD5 are address: $E2 is byte $22", mot(true, 0x22, 0), 0x77);
    mot(false, 0x23, 0x33, true, 0x99, true);
    ckv("write data taken at the trailing edge of DS", mot(true, 0x23, 0), 0x33);
    ckv("a second DS without AS uses the latched address", mot_data(true, 0), 0x33);
    mot_data(false, 0x44);
    ckv("a write without AS goes to the latched address", mot(true, 0x23, 0), 0x44);

    printf("Intel bus (DS = /RD high during ALE)\n");
    intel(false, 0x24, 0xa5);
    ckv("write then read a RAM byte", intel(true, 0x24, 0), 0xa5);
    ckv("the byte written by a Motorola cycle", intel(true, 0x20, 0), 0x5a);
    ckv("and an Intel byte read by a Motorola cycle", mot(true, 0x24, 0), 0xa5);
    intel(false, 0x25, 0x5c, true, 0x99, true);
    ckv("write data taken at the trailing edge of /WR", intel(true, 0x25, 0), 0x5c);
    intel(false, 0x26, 0x12, false);
    ckv("/CE high: the write does nothing", intel(true, 0x26, 0), 0x00);
    ckv("/CE high: a read leaves AD undriven", intel(true, 0x24, 0, false), 0xee);

    ckv("AD never driven outside a selected read's strobe", drove_bad, 0);

    // "When CE is high, the multiplexed bus output is in a high-impedance
    // state": /CE rising in the middle of a read turns the drivers off at
    // once, not after the synchroniser.
    top->ce_n = 0; top->ds = 0; top->rw = 1; top->as = 1; top->ad_in = 0x20;
    clk(4);
    top->as = 0; clk(2);
    top->ds = 1; clk(4);
    int was = top->ad_oe;
    top->ce_n = 1; top->eval();
    ckv("driving during a selected read", was, 1);
    ckv("/CE high releases AD at once", top->ad_oe, 0);
    top->ds = 0; clk(4);

    printf("register side effects through the bus\n");
    // RS = 3: PF every 4 OSC periods; after a divider reset the first
    // comes 2 OSC periods later (tPI / 2, Table 5 / Figure 16).
    mot(false, 0x0b, 0x40);                 // PIE
    mot(true, 0x0c, 0);                     // clear C
    long r0 = osc_rises;
    mot(false, 0x0a, 0x23);                 // 32.768 kHz, RS = 3
    while (!top->irq_pull && osc_rises - r0 < 50) clk();
    ckv("/IRQ from PF about 2 OSC1 periods after the divider leaves reset",
        (osc_rises - r0) >= 2 && (osc_rises - r0) <= 4, 1);
    mot(false, 0x0a, 0x60);                 // stop it so C is stable
    ckv("register C read on the Motorola bus shows IRQF and PF",
        mot(true, 0x0c, 0), 0xc0);
    ckv("the read cleared it and released /IRQ", mot(true, 0x0c, 0) | top->irq_pull, 0x00);
    mot(false, 0x0a, 0x23);
    for (int i = 0; i < 2000 && !top->irq_pull; i++) clk();
    mot(false, 0x0a, 0x60);
    ckv("register C read on the Intel bus", intel(true, 0x0c, 0), 0xc0);
    ckv("cleared by that read", intel(true, 0x0c, 0), 0x00);
    mot(false, 0x0b, 0x00);

    printf("time base and CKOUT through the pins\n");
    // 32.768 kHz, RS = 15 (2 Hz): measure nothing that long; instead
    // RS = 6, 1.024 kHz: PF every 32 OSC1 periods.
    mot(false, 0x0a, 0x26);
    mot(true, 0x0c, 0);
    // bounded: a broken bus must fail here, not hang
    for (int i = 0; i < 200 && !(mot(true, 0x0c, 0) & 0x40); i++) {}
    long a0 = osc_rises;
    for (int i = 0; i < 200 && !(mot(true, 0x0c, 0) & 0x40); i++) {}
    ckv("PF every 32 OSC1 rising edges at RS = 6", osc_rises - a0, 32);
    long c = 0;
    int last = top->ckout;
    long o0 = osc_rises;
    while (osc_rises - o0 < 64) {
        clk();
        c += (!last && top->ckout);
        last = top->ckout;
    }
    ckv("CKFS low: CKOUT is OSC1 / 4 (16 edges in 64 periods)", c, 16);

    printf("RESET pin\n");
    mot(false, 0x0b, 0x48);                 // PIE, SQWE
    top->reset_n = 0;
    clk(6);
    top->reset_n = 1;
    clk(6);
    ckv("RESET cleared PIE and SQWE", mot(true, 0x0b, 0), 0x00);

    printf("\ntb_mc146818_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
