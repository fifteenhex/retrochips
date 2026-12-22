// tb_i82072_bus.cpp - testbench for the 82072 behind its pins
// (rtl/i82072/i82072_bus.sv): /CS /RD /WR A0, /DACK, TC, RESET, X1.
//
// The core clock runs at four times X1 (24 MHz on X1, 96 MHz here); a drive
// (rtlbridge/i82072_drive.h) turns on X1's edges. Strobes are timed from the
// A.C. specifications (data sheet 290122-002 pp. 3-68..3-70): /RD and /WR
// 125 ns wide (t8, t16 >= 100 ns), address and /CS 20 ns before (t7, t15),
// 70 ns of data before /WR rises (t19), 60 ns between strobes (t11, t18).
//
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Vi82072_bus.h"
#include "verilated.h"
#include "../rtlbridge/i82072_drive.h"

#include <cstdio>
#include <string>
#include <vector>

using namespace i82072drv;

static Vi82072_bus *m;
static int checks, fails;
static Drive drv;
static int phase;                       // X1 is high for two clocks, low for two
static uint8_t bus_d = 0xff;            // what the host drives when it drives

static void check(bool ok, const std::string &what) {
    checks++;
    if (!ok) fails++;
    printf("%s %s\n", ok ? "  ok  " : "  FAIL", what.c_str());
}
static std::string hx(unsigned v) {
    char b[8];
    snprintf(b, sizeof b, "%02x", v);
    return b;
}

static void clk() {
    bool rise = phase == 0;
    m->x1 = phase < 2;
    if (rise) {
        drv.tick(m->ds == 0, m->hdsel, m->stp, m->dir, m->we, m->wrdata);
        m->idx = m->ds == 0 && drv.idx;
        m->trk0 = m->ds == 0 && drv.trk0;
        m->wp = 0;
        m->rdy = m->ds == 0;
        m->rddata = m->ds == 0 && drv.rddata;
    }
    phase = (phase + 1) & 3;
    m->d_in = bus_d;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
}
static void clks(long n) { for (long i = 0; i < n; i++) clk(); }

// a register read: /CS and A0, then /RD for 12 clocks (125 ns)
static bool oe_outside;
static uint8_t bus_rd(int a0) {
    m->a0 = a0; m->cs_n = 0;
    clks(2);
    if (m->d_oe) oe_outside = true;
    m->rd_n = 0;
    clks(12);
    uint8_t v = m->d_out;
    bool oe = m->d_oe;
    m->rd_n = 1;
    m->eval();
    if (m->d_oe) oe_outside = true;
    clks(2);
    m->cs_n = 1;
    clks(6);
    return oe ? v : 0x100 & 0xff;
}
static void bus_wr(int a0, uint8_t v) {
    m->a0 = a0; m->cs_n = 0;
    clks(2);
    m->wr_n = 0;
    bus_d = (uint8_t)~v;                // the bus settles late in the strobe
    clks(4);
    bus_d = v;
    clks(8);
    if (m->d_oe) oe_outside = true;
    m->wr_n = 1;
    clks(2);
    m->cs_n = 1;
    bus_d = 0xff;
    clks(6);
}
static bool wait_msr(uint8_t mask, uint8_t val, long max = 400000) {
    for (long i = 0; i < max; i++)
        if ((bus_rd(0) & mask) == val) return true;
    return false;
}
static void cmd(const std::vector<uint8_t> &b) {
    for (uint8_t v : b) {
        wait_msr(0xc0, 0x80);
        bus_wr(1, v);
    }
}
static std::vector<uint8_t> result(int n) {
    std::vector<uint8_t> r;
    for (int i = 0; i < n; i++) {
        if (!wait_msr(0xc0, 0xc0)) break;
        r.push_back(bus_rd(1));
    }
    return r;
}
static std::string rs(const std::vector<uint8_t> &r) {
    std::string o;
    for (uint8_t v : r) o += hx(v) + " ";
    return o;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    m = new Vi82072_bus;
    m->cs_n = 1; m->rd_n = 1; m->wr_n = 1; m->dack_n = 1; m->a0 = 0; m->tc = 0; m->dw = 0;
    m->reset = 1;
    clks(64);
    m->reset = 0;
    clks(64);

    printf("register access through the strobes (pp. 3-33, 3-68)\n");
    oe_outside = false;
    uint8_t s = bus_rd(0);
    check(s == 0x80, "/CS /RD with A0 = 0 reads the MSR: 80h after RESET (p. 3-39): " + hx(s));
    check(!oe_outside, "D7..D0 are driven only while /RD is low");
    m->cs_n = 0; m->a0 = 0; m->rd_n = 0;
    clks(10);
    bool mid = m->d_oe;
    m->rd_n = 1; m->eval();
    check(mid && !m->d_oe, "and released as /RD rises, before the next clock (t12)");
    m->cs_n = 1; clks(8);
    m->rd_n = 0; m->a0 = 0;
    clks(10);
    check(!m->d_oe, "/RD without /CS or /DACK drives nothing");
    m->rd_n = 1; clks(8);

    bus_wr(0, 0x01);
    clks(20);
    check(m->vco_ld, "/CS /WR with A0 = 0 writes the DSR: 300 kbit/s raises LD (pp. 3-34, 3-41)");
    bus_wr(0, 0x03);
    clks(20);
    check(!m->vco_ld, "the value taken is the one on the bus as /WR rises (t19, t20)");

    // SPECIFY and DUMPREG through the bus
    cmd({0x03, 0xf1, 0x02});
    cmd({0x0e});
    std::vector<uint8_t> r = result(10);
    check(r.size() == 10 && r[4] == 0xf1 && r[5] == 0x02, "SPECIFY then DUMPREG: F1h 02h read back: " + rs(r));
    check(wait_msr(0xff, 0x80, 10), "one /RD is one result byte, however long it lasts: the command phase after ten");

    // a /RD with neither /CS nor /DACK takes nothing from the chip
    cmd({0x0e});
    std::vector<uint8_t> r2;
    r2.push_back(result(1).at(0));
    wait_msr(0xc0, 0xc0);               // the chip is offering the next byte
    m->a0 = 1; m->cs_n = 1; m->dack_n = 1;
    clks(4);
    m->rd_n = 0; clks(12); m->rd_n = 1; clks(8);
    std::vector<uint8_t> rest = result(9);
    r2.insert(r2.end(), rest.begin(), rest.end());
    check(r2 == r, "a /RD without /CS or /DACK in the middle of a result: no byte lost (p. 3-33)");

    printf("a DMA read through /DACK, with TC (pp. 3-40, 3-43, 3-69)\n");
    drv.half = 12; drv.rev = 300000; drv.cyl = 0;
    Layout L; L.gap4a = 16; L.gap1 = 16; L.gap3 = 20;
    std::vector<Sector> secs;
    for (int i = 1; i <= 3; i++) {
        Sector x; x.c = 0; x.h = 0; x.r = (uint8_t)i; x.n = 1;
        for (int k = 0; k < 256; k++) x.data.push_back((uint8_t)(i * 31 + k * 7));
        secs.push_back(x);
    }
    drv.build(0, 0, secs, L);
    cmd({0x13, 0x00, 0x10, 0x00});      // MON 0, threshold 1
    cmd({0x07, 0x00});
    for (long i = 0; i < 4000000 && !m->intr; i++) clk();
    cmd({0x08});
    result(2);
    cmd({0x46, 0x00, 0, 0, 2, 1, 3, 0x0e, 0xff});
    std::vector<uint8_t> got;
    int drop_ok = 0, drop_late = 0;
    long guard = 0;
    m->cs_n = 1; m->a0 = 0;             // DMA cycles ignore /CS and A0
    while (got.size() < 256 && guard++ < 6000000) {
        if (!m->drq) { clk(); continue; }
        bool last = false;
        while (m->drq && got.size() < 256) {
            m->dack_n = 0;
            if (got.size() == 255) m->tc = 1;
            clks(2);
            m->rd_n = 0;
            clks(12);
            got.push_back(m->d_out);
            bool drq_at_end = m->drq;
            m->rd_n = 1;
            clks(2);
            m->dack_n = 1;
            m->tc = 0;
            clks(6);
            last = !m->drq;
            if (last) { if (!drq_at_end) drop_ok++; else drop_late++; }
        }
    }
    std::vector<uint8_t> want(secs[1].data);
    check(got == want, "256 bytes of sector 2 through /DACK /RD, with /CS high and A0 0: " +
                           std::to_string(got.size()));
    check(drop_ok > 5 && drop_late == 0,
          "DRQ is down before /RD rises on each burst's last byte (p. 3-40): " + std::to_string(drop_ok) +
              " right, " + std::to_string(drop_late) + " late");
    for (long i = 0; i < 2000000 && !m->intr; i++) clk();
    check(m->intr, "INT rises for the result phase (p. 3-40)");
    r = result(7);
    check(r.size() == 7 && r[0] == 0x00 && r[1] == 0x00 && r[5] == 3,
          "TC on the last byte: ST0 00h, R + 1 = 3 (pp. 3-43, 3-55): " + rs(r));
    check(!m->intr, "INT falls with the first result byte");

    printf("a DMA write through /DACK /WR\n");
    cmd({0x45, 0x00, 0, 0, 1, 1, 3, 0x0e, 0xff});
    std::vector<uint8_t> wdata(256);
    for (int k = 0; k < 256; k++) wdata[k] = (uint8_t)(k ^ 0x5a);
    size_t i = 0;
    guard = 0;
    while (i < 256 && guard++ < 6000000) {
        if (!m->drq) { clk(); continue; }
        m->dack_n = 0;
        if (i == 255) m->tc = 1;
        clks(2);
        m->wr_n = 0;
        bus_d = wdata[i];
        clks(12);
        m->wr_n = 1;
        clks(2);
        m->dack_n = 1;
        m->tc = 0;
        bus_d = 0xff;
        clks(6);
        i++;
    }
    for (long k = 0; k < 2000000 && !m->intr; k++) clk();
    r = result(7);
    std::vector<Found> f = decode(drv.tracks[0], 12, drv.rev);
    check(r.size() == 7 && r[0] == 0x00 && r[5] == 2, "WRITE DATA ends at TC: " + rs(r));
    check(f.size() == 3 && f[0].data_ok && f[0].data == wdata, "the drive holds what crossed /DACK /WR");

    bus_wr(0, 0x01);
    clks(20);
    bool ld = m->vco_ld;
    m->reset = 1; clks(16); m->reset = 0; clks(64);
    check(ld && bus_rd(0) == 0x80 && !m->vco_ld && !m->intr,
          "RESET: MSR 80h, the DSR back from 300 kbit/s to 02h (pp. 3-34, 3-41)");

    printf("tb_i82072_bus: %d checks, %d failed\n", checks, fails);
    m->final();
    delete m;
    return fails ? 1 : 0;
}
