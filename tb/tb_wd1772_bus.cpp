// tb_wd1772_bus.cpp - the WD1772 behind its /CS, R/W, A1-A0, DAL, CLK and
// /MR pins.
//
//     make check-wd1772_bus
//
// Expectations from the WD1770/1772 data sheet (1984 Storage Management
// Products handbook): the register decode (pp. 44, 47), the bus timing
// and the note on which edge resets DRQ and INTRQ (p. 61, Fig. p. 62; the
// same note in the WD177X-00 sheet, p. 1-20), /MR (p. 44) and CLK
// (p. 44); the stepping rate from the WD177X-00 sheet (p. 1-6). Written out where used, none copied from a
// run.
//
// Time: the core clock. CLK is driven as a square wave of CK core clocks;
// the drive (wd1772_drive.h) moves one tick per CLK period. Bus phases
// last PH core clocks, longer than the two-flop synchroniser.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd1772_bus.h"
#include "verilated.h"
#include "wd1772_drive.h"
#include <cstdio>

static Vwd1772_bus *top;
static Drive drv;
static int fails, checks;
static long now;
static const int CK = 6;    // CLK period in core clocks (8 MHz -> 48 MHz core)
static const int PH = 8;    // bus phase

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

static void clk(int n = 1) {
    for (int i = 0; i < n; i++) {
        int ph = now % CK;
        int pin = ph < CK / 2;
        if (ph == 0) {          // a rising CLK edge: the drive moves a tick
            drv.observe(top->mo, top->step, top->dirc, top->wg, top->wd);
            drv.drive_pins(top->mo);
            top->rd_n = drv.rd_n; top->ip_n = drv.ip_n;
            top->tr00_n = drv.tr00_n; top->wprt_n = drv.wprt_n;
        }
        top->clk_pin = pin;
        top->dden_n = drv.mfm ? 0 : 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        now++;
    }
}
static void idle() { top->cs_n = 1; top->eval(); clk(PH); }
static void wreg(int a, int v) {
    top->a = a; top->rw = 0; top->dal_in = v; top->eval(); clk(2);
    top->cs_n = 0; top->eval(); clk(PH);
    top->cs_n = 1; top->eval(); clk(2);
    top->rw = 1; idle();
}
static int rreg(int a, bool *oe = nullptr) {
    top->a = a; top->rw = 1; top->eval(); clk(2);
    top->cs_n = 0; top->eval(); clk(PH);
    int v = top->dal_out;
    if (oe) *oe = top->dal_oe;
    top->cs_n = 1; top->eval(); clk(2);
    idle();
    return v;
}
static bool wait_intrq(long limit) {
    long t0 = now;
    while (!top->intrq && now - t0 < limit) {
        if (top->drq) rreg(3);
        else clk();
    }
    return top->intrq;
}
static const long MS = 8000L * CK;     // core clocks per millisecond

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vwd1772_bus;
    top->cs_n = 1; top->rw = 1;
    drv.mfm = true; drv.hc = 16; drv.track_bytes = 1200; drv.cyl = 2;
    top->mr_n = 0; clk(40); top->mr_n = 1; clk(40);

    printf("register decode (pp. 44, 47)\n");
    {
        wreg(1, 0x12); wreg(2, 0x34); wreg(3, 0x56);
        ckv("A = 1: track register", rreg(1), 0x12);
        ckv("A = 2: sector register", rreg(2), 0x34);
        ckv("A = 3: data register", rreg(3), 0x56);
        ckv("A = 0: status, not busy", rreg(0) & 1, 0);
        bool oe;
        rreg(1, &oe);
        ckv("DAL driven in a read cycle (p. 46)", oe, 1);
        top->a = 1; top->rw = 0; top->cs_n = 0; top->eval(); clk(PH);
        ckv("DAL not driven in a write cycle", top->dal_oe, 0);
        top->cs_n = 1; top->eval(); clk(2); top->rw = 1; idle();
        top->a = 1; top->rw = 1; top->cs_n = 1; top->eval(); clk(PH);
        ckv("DAL not driven without /CS", top->dal_oe, 0);
        top->cs_n = 0; top->eval(); clk(PH);
        top->cs_n = 1; top->eval();
        ckv("DAL released as /CS rises, not later", top->dal_oe, 0);
        idle();
    }

    printf("write data taken at the end of the cycle (p. 61: TDS 150, TDH 0)\n");
    {
        top->a = 1; top->rw = 0; top->dal_in = 0x11; top->eval(); clk(2);
        top->cs_n = 0; top->eval(); clk(PH);
        top->dal_in = 0x22; top->eval(); clk(PH);
        top->cs_n = 1; top->dal_in = 0x33; top->a = 2; top->eval();   // TDH = 0, TAH: both move with /CS
        clk(4); top->rw = 1; idle();
        ckv("the data before /CS rose, not at the start or after", rreg(1), 0x22);
        ckv("the address before /CS rose (sector register untouched)", rreg(2), 0x34);
    }

    printf("CLK: one tick per rising edge (p. 44)\n");
    {
        drv.cyl = 2; wreg(1, 2);
        drv.step_times.clear(); drv.step_widths.clear();
        wreg(3, 4);
        wreg(0, 0x1a);                  // seek to 4, h = 1, r = 10: 2 ms
        wait_intrq(100 * MS);
        ckv("two steps", (long)drv.step_times.size(), 2);
        // drive time is in CLK periods: 2 ms = 16000, 4 us = 32
        long d = drv.step_times.size() == 2 ? drv.step_times[1] - drv.step_times[0] : 0;
        ck("2 ms between pulses at 8 MHz CLK (WD177X-00 p. 1-6)", d >= 16000 && d <= 16003);
        ck("STEP 4 us = 32 CLK periods (p. 64)", drv.step_widths.size() && drv.step_widths[0] >= 31 && drv.step_widths[0] <= 33);
        rreg(0);
    }

    printf("INTRQ and DRQ resets (p. 61 note)\n");
    {
        wreg(3, 4);
        wreg(0, 0x18);
        wait_intrq(100 * MS);
        ckv("INTRQ at the end of the command", top->intrq, 1);
        top->a = 0; top->rw = 0; top->dal_in = 0x18; top->eval(); clk(2);
        top->cs_n = 0; top->eval(); clk(PH);
        ckv("command write: INTRQ reset from the leading edge", top->intrq, 0);
        top->cs_n = 1; top->eval(); clk(2); top->rw = 1; idle();
        wait_intrq(100 * MS);
        top->a = 0; top->rw = 1; top->eval(); clk(2);
        top->cs_n = 0; top->eval(); clk(PH);
        ckv("status read: INTRQ still up during the cycle", top->intrq, 1);
        top->cs_n = 1; top->eval(); clk(PH);
        ckv("... reset from the trailing edge", top->intrq, 0);
        idle();
        // DRQ: read sector, then watch a data register read
        std::vector<SecSpec> v(1);
        v[0].track = 4; v[0].side = 0; v[0].sector = 1; v[0].len = 0; v[0].data = pattern(128, 1);
        drv.trk[4] = format_track(true, v, 1200);
        wreg(2, 1);
        wreg(0, 0x88);
        long lim = now + 200 * MS;
        while (!top->drq && now < lim) clk();
        ckv("read sector: DRQ", top->drq, 1);
        top->a = 3; top->rw = 1; top->eval(); clk(2);
        top->cs_n = 0; top->eval(); clk(PH);
        int b0 = top->dal_out;
        ckv("DR read: DRQ still up during the cycle", top->drq, 1);
        top->cs_n = 1; top->eval(); clk(PH);
        ckv("... reset from the trailing edge", top->drq, 0);
        idle();
        std::vector<uint8_t> got{(uint8_t)b0};
        while (!top->intrq && now < lim) { if (top->drq) got.push_back(rreg(3)); else clk(); }
        ck("the whole sector through the pins", got == v[0].data);
        ckv("status clean", rreg(0) & 0x1c, 0);
    }

    printf("/MR (p. 44)\n");
    {
        wreg(3, 40);
        wreg(0, 0x18);                  // a long seek
        clk(20 * CK * 8000);
        ckv("busy before /MR", rreg(0) & 1, 1);
        top->mr_n = 0; clk(50 * 8 * CK);        // TMR 50 us (p. 64)
        top->mr_n = 1; clk(40);
        ckv("/MR: not busy", rreg(0) & 1, 0);
        ckv("/MR: motor off", top->mo, 0);
        int c = drv.cyl;
        clk(10 * MS);
        ckv("/MR: no more steps", drv.cyl, c);
    }

    printf("tb_wd1772_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
