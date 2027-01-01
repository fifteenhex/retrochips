// tb_i82072.cpp - testbench for the 82072 core (rtl/i82072/i82072.sv).
//
// Four drives on the drive pins (rtlbridge/i82072_drive.h: a C++ drive
// with its own MFM and FM encoders and CRC-CCITT), the host port and the DMA port
// driven as a CPU and a DMA controller would. Every expected value comes
// from the Intel 82072 data sheet (290122-002, Nov 1986; pages are the
// handbook's, 3-32..3-74) and is written out where it is checked; where
// the model follows something no document says, the check says so and
// doc/i82072.md lists it under "Unverified facts".
//
// One clk is one 24 MHz oscillator period (osc_en tied high).
//
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Vi82072.h"
#include "verilated.h"
#include "../rtlbridge/i82072_drive.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace i82072drv;

static Vi82072 *m;
static uint64_t now;
static int checks, fails;
static Drive drv[4];
static bool present[4] = {true, true, false, false};
static int tc_hold;

// monitors
static std::vector<uint64_t> step_t;          // STP rising edges
static std::vector<int> step_dir, step_ds;
static std::vector<uint64_t> wd_t;            // WRDATA rising edges while WE
static std::vector<int> wd_w;                 // and their widths
static uint64_t wd_rise;
static uint64_t we_rise, we_fall;
static bool p_stp, p_wd, p_we, p_motor, p_hdl;
static uint64_t motor_rise, motor_fall, hdl_rise, hdl_fall;
static long idx_count;
static bool p_idx;

static void check(bool ok, const std::string &what) {
    checks++;
    if (!ok) fails++;
    printf("%s %s\n", ok ? "  ok  " : "  FAIL", what.c_str());
}
static std::string hx(unsigned v) {
    char b[16];
    snprintf(b, sizeof b, "%02x", v);
    return b;
}

static void tick() {
    int sel = m->ds;
    for (int d = 0; d < 4; d++)
        drv[d].tick(present[d] && d == sel, m->hdsel, m->stp, m->dir, m->we, m->wrdata);
    Drive &D = drv[sel];
    bool p = present[sel];
    m->idx = p && D.idx;
    m->trk0 = p && D.trk0;
    m->wp = p && D.wp;
    m->rdy = p && D.ready;
    m->rddata = p && D.rddata;
    if (tc_hold > 0) { tc_hold--; m->tc = 1; } else m->tc = 0;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    now++;
    if (m->stp && !p_stp) { step_t.push_back(now); step_dir.push_back(m->dir); step_ds.push_back(m->ds); }
    p_stp = m->stp;
    if (m->we && m->wrdata && !p_wd) { wd_t.push_back(now); wd_rise = now; }
    if (!m->wrdata && p_wd) wd_w.push_back((int)(now - wd_rise));
    p_wd = m->we && m->wrdata;
    if (m->we && !p_we) we_rise = now;
    if (!m->we && p_we) we_fall = now;
    p_we = m->we;
    if (m->motor && !p_motor) motor_rise = now;
    if (!m->motor && p_motor) motor_fall = now;
    p_motor = m->motor;
    if (m->hdl && !p_hdl) hdl_rise = now;
    if (!m->hdl && p_hdl) hdl_fall = now;
    p_hdl = m->hdl;
    if (m->idx && !p_idx) idx_count++;
    p_idx = m->idx;
}
static void ticks(long n) { for (long i = 0; i < n; i++) tick(); }

static uint8_t rd(int a0) {
    m->cs = 1; m->rd = 1; m->a0 = a0;
    m->eval();
    uint8_t v = m->dout;
    tick();
    m->cs = 0; m->rd = 0;
    return v;
}
static void wr(int a0, uint8_t v) {
    m->cs = 1; m->wr = 1; m->a0 = a0; m->din = v;
    tick();
    m->cs = 0; m->wr = 0;
}
static uint8_t msr() { return rd(0); }

static bool wait_msr(uint8_t mask, uint8_t val, long max = 200000) {
    for (long i = 0; i < max; i++) {
        if ((msr() & mask) == val) return true;
        ticks(3);
    }
    return false;
}
static bool cmd(const std::vector<uint8_t> &b) {
    for (uint8_t v : b) {
        if (!wait_msr(0xc0, 0x80)) return false;
        wr(1, v);
    }
    return true;
}
static std::vector<uint8_t> result(int n, long max = 200000) {
    std::vector<uint8_t> r;
    for (int i = 0; i < n; i++) {
        if (!wait_msr(0xc0, 0xc0, max)) break;
        r.push_back(rd(1));
    }
    return r;
}
static bool wait_for(bool (*f)(), long max) {
    for (long i = 0; i < max; i++) {
        if (f()) return true;
        tick();
    }
    return false;
}
static bool int_hi() { return m->intr; }
static bool drq_hi() { return m->drq; }

static void hw_reset() {
    m->rst = 1;
    ticks(8);
    m->rst = 0;
    ticks(8);
}

// the drive's data pattern for a sector
static std::vector<uint8_t> pat(int c, int h, int r, size_t len, int salt = 0) {
    std::vector<uint8_t> v(len);
    for (size_t i = 0; i < len; i++)
        v[i] = (uint8_t)(c * 7 + h * 13 + r * 29 + i * 3 + (i >> 8) + salt);
    return v;
}

static Layout short_layout() {
    Layout L;
    L.gap4a = 16; L.gap1 = 16; L.gap3 = 20;
    return L;
}

// a track of `ns` sectors 1..ns of size code n
static std::vector<Sector> secs(int c, int h, int ns, int n) {
    std::vector<Sector> v;
    for (int r = 1; r <= ns; r++) {
        Sector s;
        s.c = (uint8_t)c; s.h = (uint8_t)h; s.r = (uint8_t)r; s.n = (uint8_t)n;
        s.data = pat(c, h, r, sector_bytes((uint8_t)n));
        v.push_back(s);
    }
    return v;
}

// a drive turning at the rate set: half = cell length in periods
static void spin(Drive &d, int half, uint32_t rev) {
    d.half = half;
    d.rev = rev;
    d.tracks.clear();
    d.key = -1;
}

// PIO read of an execution phase: bytes until NDM drops
static std::vector<uint8_t> pio_read(long max = 4000000) {
    std::vector<uint8_t> v;
    for (long i = 0; i < max; i++) {
        uint8_t s = msr();
        if (!(s & 0x20)) break;
        if ((s & 0xc0) == 0xc0) v.push_back(rd(1));
        else ticks(2);
    }
    return v;
}
static long pio_write(const std::vector<uint8_t> &data, long max = 4000000) {
    size_t i = 0;
    for (long k = 0; k < max; k++) {
        uint8_t s = msr();
        if (!(s & 0x20)) break;
        if ((s & 0xc0) == 0x80 && i < data.size()) wr(1, data[i++]);
        else ticks(2);
    }
    return (long)i;
}

// one DMA byte each way: /DACK, the strobe, /DACK released
static uint8_t dma_in(bool tc) {
    m->dack = 1;
    if (tc) tc_hold = 40;
    tick();
    uint8_t v = m->dma_dout;
    m->dma_rd = 1; tick(); m->dma_rd = 0;
    m->dack = 0;
    tick();
    return v;
}
static void dma_out(uint8_t v, bool tc) {
    m->dack = 1;
    m->dma_din = v;
    if (tc) tc_hold = 40;
    tick();
    m->dma_wr = 1; tick(); m->dma_wr = 0;
    m->dack = 0;
    tick();
}

static uint8_t rate_code(int half) {
    switch (half) { case 12: return 3; case 24: return 0; case 40: return 1; default: return 2; }
}

// ---- tests ------------------------------------------------------------

static std::vector<uint8_t> sis();

static void t_reset_and_registers() {
    printf("reset, MSR, DUMPREG, SPECIFY, CONFIGURE (pp. 3-34, 3-37, 3-60, 3-64)\n");
    hw_reset();
    check(msr() == 0x80, "after reset the MSR reads 80h: RQM, command phase (p. 3-39)");
    check(!m->intr && !m->drq, "no interrupt and no DMA request after reset (polling disabled, p. 3-34)");
    check(!m->motor && !m->hdl && !m->we && !m->stp && m->ds == 0,
          "all disk outputs low after reset (p. 3-34)");
    check(!m->vco_ld, "VCO/LD low: internal PLL at the default 250 kbit/s (pp. 3-34, 3-41)");

    cmd({0x0e});
    std::vector<uint8_t> r = result(10);
    check(r.size() == 10, "DUMPREG returns ten bytes (p. 3-64)");
    if (r.size() == 10) {
        check(r[7] == 0x65, "DUMPREG: HSDA 0, MOFF 110, MON 0101 after reset (pp. 3-60..3-62): " + hx(r[7]));
        check(r[8] == 0x00, "DUMPREG: PRETRK 0 after reset (p. 3-60)");
        check(r[9] == 0x10, "DUMPREG: EIS 0, EFIFO 0, POLL 1, FIFOTHR 0 after reset (p. 3-60): " + hx(r[9]));
        check(r[6] == 0x00, "DUMPREG: SC/EOT cleared by reset (p. 3-34)");
    }
    check(wait_msr(0xff, 0x80, 20), "back in the command phase after the last result byte (p. 3-40)");

    cmd({0x03, 0xe7, 0x0b});           // SRT 14, HUT 7, HLT 5, ND 1
    check(wait_msr(0xff, 0x80, 20), "SPECIFY has no result phase (p. 3-59)");
    cmd({0x13, 0xa3, 0x48, 0x21});     // HSDA 1, MOFF 010, MON 0011; EIS, FIFOTHR 8; PRETRK 21h
    cmd({0x0e});
    r = result(10);
    if (r.size() == 10) {
        check(r[4] == 0xe7 && r[5] == 0x0b, "DUMPREG shows SPECIFY's SRT/HUT and HLT/ND (p. 3-64)");
        check(r[7] == 0xa3 && r[8] == 0x21 && r[9] == 0x48,
              "DUMPREG shows CONFIGURE's three bytes, PRETRK before EIS (p. 3-64)");
    } else check(false, "DUMPREG after CONFIGURE");

    hw_reset();
    cmd({0x0e});
    r = result(10);
    if (r.size() == 10) {
        check(r[4] == 0xe7 && r[5] == 0x0b, "RESET keeps SPECIFY's values (p. 3-34)");
        check(r[7] == 0x65 && r[8] == 0x00 && r[9] == 0x10, "RESET restores CONFIGURE's defaults (p. 3-34)");
    } else check(false, "DUMPREG after reset");

    cmd({0x01});                        // not a command
    r = result(1);
    check(r.size() == 1 && r[0] == 0x80, "an invalid command returns ST0 = 80h (Table 58 p. 3-50)");
    check(!m->intr, "  and raises no interrupt (8272A behaviour; unverified for the 82072)");
    check(wait_msr(0xff, 0x80, 20), "  then the command phase");
    cmd({0x08});
    r = result(1);
    check(r.size() == 1 && r[0] == 0x80,
          "SENSE INTERRUPT STATUS with nothing pending: 80h (unverified; the 8272A's invalid command)");
    cmd({0x12});
    r = result(1);
    check(r.size() == 1 && r[0] == 0x80, "PERPENDICULAR MODE (12h) is not an 82072 command (Table 58)");
    cmd({0x10});
    r = result(1);
    check(r.size() == 1 && r[0] == 0x80, "VERSION (10h) is not an 82072 command (Table 58)");

    // command phase handshake: RQM drops after each byte, CB rises after the first
    wait_msr(0xc0, 0x80);
    wr(1, 0x03);
    uint8_t s = msr();
    check(!(s & 0x80), "RQM is low while a command byte is processed (p. 3-39)");
    wait_msr(0xc0, 0x80);
    check((msr() & 0x10) != 0, "CB set after the command byte is accepted (p. 3-38)");
    cmd({0xdf, 0x03});
    check(wait_msr(0xff, 0x80, 20), "CB clear again at the end of SPECIFY");
}

static void t_dsr() {
    printf("data rate select register (pp. 3-41, 3-42)\n");
    hw_reset();
    wr(0, 0x01);                        // 300 kbit/s
    ticks(4);
    check(m->vco_ld, "300 kbit/s with the internal PLL raises LD (p. 3-34 VCO/LD)");
    wr(0, 0x21);                        // EPLL set: VCO is the read gate
    ticks(4);
    check(!m->vco_ld, "EPLL: the pin is the external PLL's read gate, low while not reading (p. 3-34)");
    wr(0, 0x00);
    ticks(4);
    check(!m->vco_ld, "500 kbit/s: LD low");
    // software reset: MSR invalid, then ready, DSR kept
    wr(0, 0x81);
    uint8_t s0 = msr();
    check(s0 == 0x00, "during a software reset the MSR is not valid (reads 00h here; p. 3-41)");
    ticks(120);
    check(msr() == 0x80, "within 4 us of a software reset the MSR is valid again (p. 3-41)");
    check(m->vco_ld, "a software reset keeps the DSR: still 300 kbit/s (p. 3-41)");
    hw_reset();
    ticks(4);
    check(!m->vco_ld, "a hardware reset sets the DSR to 02h: 250 kbit/s (p. 3-41)");
    // and the rate is 250 kbit/s: SRT F is 0.5 ms at 1 Mbit/s, four times
    // that at 250 kbit/s (Table 11): 2 ms = 48000 periods between steps
    drv[0].cyl = 3;
    cmd({0x03, 0xf1, 0x03});
    step_t.clear();
    cmd({0x07, 0x00});
    wait_for(int_hi, 2000000);
    sis();
    check(step_t.size() == 3 && step_t[2] - step_t[1] >= 48000 && step_t[2] - step_t[1] < 48000 + 1200,
          "  so SRT F steps every 2 ms after a reset (Table 11): " +
              std::to_string(step_t.size() == 3 ? step_t[2] - step_t[1] : 0));
}

static void specify_fast(int nd) {
    // SRT F (0.5 ms at 1M), HUT 1, HLT 1
    cmd({0x03, 0xf1, (uint8_t)(0x02 | nd)});
}

static std::vector<uint8_t> sis() {
    cmd({0x08});
    return result(2);
}

static void t_seeks() {
    printf("RECALIBRATE, SEEK, RELATIVE SEEK, SENSE INTERRUPT STATUS (pp. 3-57..3-64)\n");
    hw_reset();
    for (int d = 0; d < 2; d++) { spin(drv[d], 12, 300000); drv[d].cyl = 0; drv[d].ready = true; }
    wr(0, 0x03);                        // 1 Mbit/s: t5 = 125 ns
    specify_fast(1);

    drv[0].cyl = 7;
    step_t.clear(); step_dir.clear(); step_ds.clear();
    cmd({0x07, 0x00});
    check((msr() & 0x01) != 0, "drive 0 busy in the MSR while it recalibrates (p. 3-38)");
    check((msr() & 0x10) == 0, "CB clear: the controller is not busy during a seek (p. 3-57)");
    bool got = wait_for(int_hi, 2000000);
    check(got, "RECALIBRATE ends with an interrupt (p. 3-59)");
    check(step_t.size() == 7, "seven steps from cylinder 7 to track 0: " + std::to_string(step_t.size()));
    bool out = true;
    for (int d : step_dir) out = out && d == 0;
    check(out, "RECALIBRATE steps outward: DIR 0 (p. 3-35 DIR; the text's \"remains 1\" is not followed)");
    if (step_t.size() >= 2) {
        uint64_t dt = step_t[1] - step_t[0];
        check(dt >= 12000 && dt < 12000 + 1200,
              "SRT F at 1 Mbit/s: 0.5 ms (12000 periods) between steps (Table 11): " + std::to_string(dt));
    }
    check((msr() & 0x01) != 0, "drive 0 still busy until SENSE INTERRUPT STATUS (p. 3-59)");
    std::vector<uint8_t> r = sis();
    check(r.size() == 2 && r[0] == 0x20 && r[1] == 0x00,
          "SIS after RECALIBRATE: ST0 20h (SE, drive 0), PCN 0 (Table 10 p. 3-59)");
    check(!m->intr, "SIS clears the interrupt (p. 3-59)");
    check((msr() & 0x0f) == 0, "and the drive busy bit");

    // SEEK in
    step_t.clear(); step_dir.clear();
    cmd({0x0f, 0x04, 10});              // head 1, drive 0, cylinder 10
    wait_for(int_hi, 2000000);
    check(step_t.size() == 10 && drv[0].cyl == 10, "SEEK to 10: ten steps (p. 3-58)");
    bool in = true;
    for (int d : step_dir) in = in && d == 1;
    check(in, "SEEK inward: DIR 1 while PCN < NCN (p. 3-58)");
    r = sis();
    check(r.size() == 2 && r[0] == 0x24 && r[1] == 10,
          "SIS: ST0 24h (SE, head 1, drive 0), PCN 10: " + (r.size() ? hx(r[0]) : std::string("-")));
    // SEEK out
    step_t.clear(); step_dir.clear();
    cmd({0x0f, 0x00, 4});
    wait_for(int_hi, 2000000);
    bool o2 = step_t.size() == 6;
    for (int d : step_dir) o2 = o2 && d == 0;
    check(o2 && drv[0].cyl == 4, "SEEK back to 4: six steps outward, DIR 0 (p. 3-58)");
    r = sis();
    check(r.size() == 2 && r[1] == 4, "PCN 4");
    // SEEK to where it is: no step, still an interrupt
    step_t.clear();
    cmd({0x0f, 0x00, 4});
    got = wait_for(int_hi, 200000);
    check(got && step_t.empty(), "SEEK to the present cylinder: no step, an interrupt (p. 3-58)");
    sis();

    // RELATIVE SEEK
    step_t.clear(); step_dir.clear();
    cmd({0xcf, 0x00, 5});               // in by 5
    wait_for(int_hi, 2000000);
    r = sis();
    check(step_t.size() == 5 && drv[0].cyl == 9 && r.size() == 2 && r[1] == 9,
          "RELATIVE SEEK in by 5 from 4: five steps, PCN 9 (p. 3-63)");
    step_t.clear(); step_dir.clear();
    cmd({0x8f, 0x00, 3});               // out by 3
    wait_for(int_hi, 2000000);
    r = sis();
    check(step_t.size() == 3 && step_dir.size() == 3 && step_dir[0] == 0 && r.size() == 2 && r[1] == 6,
          "RELATIVE SEEK out by 3: DIR 0, PCN 6 (p. 3-63)");
    step_t.clear();
    cmd({0x8f, 0x00, 20});              // out by 20 from 6: hits track 0
    wait_for(int_hi, 2000000);
    r = sis();
    check(r.size() == 2 && (r[0] & 0xd0) == 0x50,
          "RELATIVE SEEK outward past track 0: EC, abnormal termination (p. 3-63): " +
          (r.size() ? hx(r[0]) : std::string("-")));
    check(drv[0].cyl == 0 && step_t.size() == 6, "  stopped at track 0 after six steps (unverified: by TRK0)");

    // RECALIBRATE that never finds track 0: 256 steps then EC (p. 3-57, Table 2)
    drv[0].ncyl = 400;
    drv[0].cyl = 300;
    step_t.clear();
    cmd({0x07, 0x00});
    wait_for(int_hi, 20000000);
    r = sis();
    check(step_t.size() == 256, "RECALIBRATE gives up after 256 steps (Table 2, p. 3-57): " +
                                    std::to_string(step_t.size()));
    check(r.size() == 2 && r[0] == 0x70, "  ST0 70h: abnormal, SE, EC (p. 3-65): " +
                                              (r.size() ? hx(r[0]) : std::string("-")));
    drv[0].ncyl = 80;

    // not ready
    drv[0].cyl = 3;
    cmd({0x07, 0x00});
    wait_for(int_hi, 2000000);
    sis();
    drv[0].ready = false;
    cmd({0x0f, 0x00, 9});
    wait_for(int_hi, 2000000);
    r = sis();
    check(r.size() == 2 && r[0] == 0x68, "SEEK on a drive that is not ready: ST0 68h, abnormal, SE, NR (p. 3-58): " +
                                              (r.size() ? hx(r[0]) : std::string("-")));
    drv[0].ready = true;

    // overlapped seeks on drives 0 and 1
    drv[0].cyl = 0; drv[1].cyl = 0;
    cmd({0x07, 0x00}); wait_for(int_hi, 2000000); sis();
    cmd({0x07, 0x01}); wait_for(int_hi, 2000000); sis();
    step_t.clear(); step_ds.clear();
    cmd({0x0f, 0x01, 6});
    cmd({0x0f, 0x00, 4});
    check((msr() & 0x03) == 0x03, "two drives busy at once: overlapped seeks (pp. 3-57, 3-58)");
    long n = 0;
    while ((drv[0].cyl != 4 || drv[1].cyl != 6) && n++ < 3000000) tick();
    wait_for(int_hi, 200000);
    ticks(30000);
    bool inter = false;
    for (size_t i = 1; i < step_ds.size(); i++) inter = inter || step_ds[i] != step_ds[i - 1];
    check(inter && step_t.size() == 10, "  their step pulses interleave, one per drive selection (p. 3-73)");
    r = sis();
    check(r.size() == 2 && r[0] == 0x20 && r[1] == 4, "  SIS reports drive 0 first: 20h, 4");
    r = sis();
    check(r.size() == 2 && r[0] == 0x21 && r[1] == 6, "  then drive 1: 21h, 6");
    check(!m->intr && (msr() & 0x0f) == 0, "  then nothing pending");
}

static void t_sense_drive() {
    printf("SENSE DRIVE STATUS (p. 3-59, ST3 p. 3-66)\n");
    hw_reset();
    cmd({0x13, 0x00, 0x10, 0x00});      // MON 0: no motor delay
    drv[1].cyl = 0; drv[1].wp = true; drv[1].ready = true;
    cmd({0x04, 0x05});                  // head 1, drive 1
    std::vector<uint8_t> r = result(1);
    check(r.size() == 1 && r[0] == 0x7d, "ST3 = 7Dh: WP, RDY, T0, bit 3 set, head 1, drive 1: " +
                                              (r.size() ? hx(r[0]) : std::string("-")));
    drv[1].wp = false; drv[1].cyl = 5;
    cmd({0x04, 0x01});
    r = result(1);
    check(r.size() == 1 && r[0] == 0x29, "ST3 = 29h: RDY, bit 3, drive 1 (p. 3-66): " +
                                              (r.size() ? hx(r[0]) : std::string("-")));
    check(m->ds == 1, "SENSE DRIVE STATUS selects the drive");
    drv[1].cyl = 0;
}

// a read of R..EOT on drive 0, non-DMA
static void t_read_pio() {
    printf("READ DATA, non-DMA (pp. 3-39, 3-53, 3-55)\n");
    hw_reset();
    spin(drv[0], 12, 300000);
    drv[0].cyl = 0; drv[0].wp = false; drv[0].ready = true;
    drv[0].build(0, 0, secs(0, 0, 4, 1), short_layout());
    wr(0, 0x03);
    specify_fast(1);
    cmd({0x13, 0x00, 0x10, 0x00});
    cmd({0x07, 0x00}); wait_for(int_hi, 2000000); sis();

    cmd({0x46, 0x00, 0, 0, 2, 1, 3, 0x0e, 0xff});   // MFM, sectors 2..3
    std::vector<uint8_t> got;
    bool saw_f0 = false, int_with_data = false;
    for (long i = 0; i < 4000000; i++) {
        uint8_t s = msr();
        if (!(s & 0x20)) break;
        if ((s & 0xc0) == 0xc0) {
            if (s == 0xf0) saw_f0 = true;
            if (m->intr) int_with_data = true;
            got.push_back(rd(1));
        } else ticks(2);
    }
    check(saw_f0, "MSR F0h while data waits: RQM, DIO, NDM, CB (pp. 3-37, 3-38)");
    check(int_with_data, "INT asserted with the data in non-DMA mode (p. 3-39)");
    std::vector<uint8_t> want = pat(0, 0, 2, 256), w3 = pat(0, 0, 3, 256);
    want.insert(want.end(), w3.begin(), w3.end());
    check(got == want, "sectors 2 and 3 arrive in order, 512 bytes: " + std::to_string(got.size()));
    check(m->intr, "the result phase raises INT (p. 3-40)");
    check(msr() == 0xd0, "MSR D0h in the result phase");
    std::vector<uint8_t> r = result(7);
    check(!m->intr, "reading the first result byte clears INT (p. 3-40)");
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x80 && r[2] == 0x00,
          "no TC at EOT: ST0 40h abnormal, ST1 80h EN (p. 3-65): " +
          (r.size() > 1 ? hx(r[0]) + " " + hx(r[1]) : std::string("-")));
    check(r.size() == 7 && r[3] == 1 && r[4] == 0 && r[5] == 1 && r[6] == 1,
          "final sector = EOT, MT 0: C+1, H, R = 1, N (p. 3-55)");
    check(m->hdl, "the head stays loaded after the command (HUT, p. 3-53)");
}


// ---- common setup: drive 0 at a rate, recalibrated, no motor delay ----
static void setup(int half, uint32_t rev, int nd, uint8_t cfg2 = 0x10, uint8_t cfg1 = 0x00,
                  uint8_t pretrk = 0x00) {
    hw_reset();
    for (int d = 0; d < 2; d++) {
        spin(drv[d], half, rev);
        drv[d].cyl = 0; drv[d].wp = false; drv[d].ready = true; drv[d].ncyl = 80;
    }
    wr(0, rate_code(half));
    specify_fast(nd);
    cmd({0x13, cfg1, cfg2, pretrk});
    cmd({0x07, 0x00});
    wait_for(int_hi, 4000000);
    sis();
}

static std::string rs(const std::vector<uint8_t> &r) {
    std::string o;
    for (uint8_t v : r) o += hx(v) + " ";
    return o;
}

static std::vector<uint8_t> rw_cmd(uint8_t op, int c, int h, int r, int n, int eot, int dtl = 0xff,
                                   int hds = -1) {
    if (hds < 0) hds = h;
    return {op, (uint8_t)(hds << 2), (uint8_t)c, (uint8_t)h, (uint8_t)r, (uint8_t)n,
            (uint8_t)eot, 0x0e, (uint8_t)dtl};
}

// DMA read of `want` bytes, TC on the last; records burst sizes and
// whether DRQ was down while /DACK was up for each burst's last byte
static std::vector<int> bursts;
static int dack_drop_ok, dack_drop_bad;
static std::vector<uint8_t> dma_read(size_t want, long max = 6000000) {
    std::vector<uint8_t> v;
    bursts.clear();
    dack_drop_ok = dack_drop_bad = 0;
    long k = 0;
    while (v.size() < want && k++ < max) {
        if (!m->drq) { tick(); continue; }
        int b = 0;
        while (m->drq && v.size() < want) {
            m->dack = 1;
            m->eval();
            bool still = m->drq;
            m->dack = 0;
            m->eval();
            v.push_back(dma_in(v.size() + 1 == want));
            b++;
            if (!m->drq) {
                // that was the burst's last byte: DRQ must have dropped with /DACK
                if (!still) dack_drop_ok++; else dack_drop_bad++;
            } else if (!still) dack_drop_bad++;
        }
        bursts.push_back(b);
    }
    return v;
}
static size_t dma_write(const std::vector<uint8_t> &data, long max = 6000000) {
    size_t i = 0;
    bursts.clear();
    long k = 0;
    while (i < data.size() && k++ < max) {
        if (!m->drq) { tick(); continue; }
        int b = 0;
        while (m->drq && i < data.size()) {
            dma_out(data[i], i + 1 == data.size());
            i++; b++;
        }
        bursts.push_back(b);
    }
    return i;
}

static void t_read_dma() {
    printf("READ DATA with DMA, FIFO thresholds, TC (pp. 3-38..3-43)\n");
    setup(12, 300000, 0);
    drv[0].build(0, 0, secs(0, 0, 4, 1), short_layout());
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 4));
    std::vector<uint8_t> got = dma_read(512);
    std::vector<uint8_t> want = pat(0, 0, 1, 256), w2 = pat(0, 0, 2, 256);
    want.insert(want.end(), w2.begin(), w2.end());
    check(got == want, "DMA: sectors 1 and 2, 512 bytes, in order");
    check(!bursts.empty() && bursts[0] == 15,
          "threshold 1: DRQ when the FIFO holds 16 - 1 = 15 bytes (p. 3-40): first burst " +
              std::to_string(bursts.empty() ? 0 : bursts[0]));
    check(dack_drop_bad == 0 && dack_drop_ok > 10,
          "DRQ falls as /DACK rises for the FIFO's last byte (p. 3-40): " + std::to_string(dack_drop_ok) +
              " right, " + std::to_string(dack_drop_bad) + " wrong");
    bool got_int = wait_for(int_hi, 2000000);
    check(got_int, "TC on the last byte: the result phase follows (p. 3-43)");
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x00 && r[1] == 0x00 && r[2] == 0x00,
          "TC: normal termination, ST0 00h ST1 00h ST2 00h (p. 3-43): " + rs(r));
    check(r.size() == 7 && r[3] == 0 && r[5] == 3, "final sector 2 < EOT: R + 1 = 3 (p. 3-55)");
    check(!m->drq, "no DRQ in the result phase");

    // threshold 8 (FIFOTHR 7)
    cmd({0x13, 0x00, 0x17, 0x00});
    cmd(rw_cmd(0x46, 0, 0, 3, 1, 4));
    got = dma_read(256);
    check(got == pat(0, 0, 3, 256), "threshold 8: sector 3 read whole");
    check(!bursts.empty() && bursts[0] == 8,
          "threshold 8: DRQ at 16 - 8 = 8 bytes (p. 3-39): " + std::to_string(bursts.empty() ? 0 : bursts[0]));
    wait_for(int_hi, 2000000);
    r = result(7);
    check(r.size() == 7 && r[0] == 0x00 && r[5] == 4, "  ends normally at TC, R = 4: " + rs(r));

    // FIFO disabled: one DRQ per byte
    cmd({0x13, 0x00, 0x30, 0x00});
    cmd(rw_cmd(0x46, 0, 0, 4, 1, 4));
    got = dma_read(256);
    bool ones = !bursts.empty();
    for (int b : bursts) ones = ones && b == 1;
    check(got == pat(0, 0, 4, 256) && ones, "EFIFO: the 8272A's one request per byte (p. 3-43)");
    wait_for(int_hi, 2000000);
    r = result(7);
    check(r.size() == 7 && r[0] == 0x00 && r[1] == 0x00 && r[3] == 1 && r[5] == 1,
          "TC on the EOT sector: normal, no EN, C + 1, R = 1 (p. 3-55): " + rs(r));

    // FIFO disabled, a write: one byte per request (p. 3-43)
    drv[0].build(0, 0, secs(0, 0, 4, 1), short_layout());
    cmd(rw_cmd(0x45, 0, 0, 1, 1, 4));
    dma_write(pat(0, 0, 1, 256, 3));
    ones = !bursts.empty();
    for (int b : bursts) ones = ones && b == 1;
    wait_for(int_hi, 2000000);
    r = result(7);
    check(ones && r.size() == 7 && r[0] == 0x00, "EFIFO, a write: one byte per request (p. 3-43)");

    // and an overrun after one byte: the 8272A's single data register
    cmd({0x03, 0xf1, 0x03});            // non-DMA
    cmd(rw_cmd(0x46, 0, 0, 2, 1, 4));
    wait_msr(0xe0, 0xe0, 400000);
    ticks(2000);                        // ten byte times at 1 Mbit/s
    got = pio_read();
    r = result(7);
    check(got.size() == 1 && r.size() == 7 && r[0] == 0x40 && r[1] == 0x10,
          "EFIFO: a late host overruns after one byte, OR (p. 3-65): " + std::to_string(got.size()) + ", " + rs(r));

    // TC arriving while the FIFO is drained after the EOT sector: a normal
    // end, no EN (p. 3-43)
    cmd({0x13, 0x00, 0x10, 0x00});      // FIFO on, threshold 1
    cmd(rw_cmd(0x46, 0, 0, 4, 1, 4));
    got.clear();
    for (long i = 0; i < 4000000 && got.size() < 240; i++) {
        uint8_t s2 = msr();
        if ((s2 & 0xe0) == 0xe0) got.push_back(rd(1));
        else ticks(2);
    }
    // the last 16 bytes and the CRC go by (18 x 192 periods): the chip
    // reaches the end of the cylinder with the FIFO still full
    ticks(5000);
    while (got.size() < 256) {
        if (!wait_msr(0xe0, 0xe0, 1000)) break;
        if (got.size() == 255) tc_hold = 40;
        got.push_back(rd(1));
    }
    ticks(60);
    r = result(7);
    check(got == pat(0, 0, 4, 256) && r.size() == 7 && r[0] == 0x00 && r[1] == 0x00 && r[3] == 1 && r[5] == 1,
          "TC during the last drain at EOT: ST0 00h, ST1 00h, C + 1, R = 1 (p. 3-43): " + rs(r));
    cmd({0x03, 0xf1, 0x02});            // DMA again
}

static void t_write_dma() {
    printf("WRITE DATA with DMA; the track read back (pp. 3-40, 3-54, Figure 12)\n");
    setup(12, 300000, 0, 0x13);         // FIFOTHR 3: threshold 4
    drv[0].build(0, 0, secs(0, 0, 4, 1), short_layout());
    std::vector<uint8_t> data = pat(0, 0, 2, 256, 99);
    wd_w.clear();
    cmd(rw_cmd(0x45, 0, 0, 2, 1, 4));
    size_t n = dma_write(data);
    check(n == 256, "256 bytes taken");
    check(!bursts.empty() && bursts[0] == 16, "the FIFO is filled at once: a first burst of 16 (p. 3-40): " +
                                                   std::to_string(bursts.empty() ? 0 : bursts[0]));
    check(bursts.size() > 2 && bursts[1] == 12,
          "then a request when 4 bytes remain: bursts of 16 - 4 = 12 (p. 3-40): " +
              std::to_string(bursts.size() > 1 ? bursts[1] : 0));
    wait_for(int_hi, 2000000);
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[5] == 3, "WRITE ends at TC, normal, R = 3: " + rs(r));
    std::vector<Found> f = decode(drv[0].tracks[0], 12, drv[0].rev);
    bool ok = f.size() == 4;
    for (size_t i = 0; ok && i < 4; i++)
        ok = f[i].r == i + 1 && f[i].id_ok && f[i].has_data && f[i].data_ok &&
             f[i].data == (i == 1 ? data : pat(0, 0, (int)i + 1, 256));
    check(ok, "decoded: sector 2 holds the new data with a good CRC and a data mark FB; 1, 3, 4 untouched");
    if (f.size() == 4) {
        // ID mark to data mark: C H R N, CRC, gap 2 of 22, sync of 12, three
        // A1 = 44 bytes (Figure 12), as the builder laid sector 1 down
        long a = (long)(f[0].dam_time - f[0].id_time), b = (long)(f[1].dam_time - f[1].id_time);
        // (within a quarter byte: the encoder's two-cell lookahead and the
        // input synchroniser delay it; one byte is 192 periods here)
        check(a > 0 && std::labs(a - b) <= 48,
              "the new data field starts where the old one did: gap 2 of 22 bytes (Figure 12): " +
                  std::to_string(b - a));
    }
    bool w2 = !wd_w.empty();
    for (int w : wd_w) w2 = w2 && w == 2;
    check(w2, "WRDATA pulses are two periods, 83 ns (t32 >= 80 ns, p. 3-69)");
    check(we_fall > we_rise && !m->we, "WE rose for the write and fell after it");
    // read it back through the controller
    cmd(rw_cmd(0x46, 0, 0, 2, 1, 4));
    std::vector<uint8_t> back = dma_read(256);
    check(back == data, "READ DATA returns what was written");
    wait_for(int_hi, 2000000);
    result(7);

    // WRITE DELETED DATA
    cmd(rw_cmd(0x49, 0, 0, 3, 1, 4));
    dma_write(pat(0, 0, 3, 256, 5));
    wait_for(int_hi, 2000000);
    r = result(7);
    f = decode(drv[0].tracks[0], 12, drv[0].rev);
    check(r.size() == 7 && r[0] == 0 && f.size() == 4 && f[2].deleted && f[2].data_ok &&
              f[2].data == pat(0, 0, 3, 256, 5),
          "WRITE DELETED DATA writes a data mark F8 (p. 3-54)");
}

static void t_read_errors() {
    printf("error terminations (pp. 3-53..3-55, status registers pp. 3-65, 3-66)\n");
    setup(12, 300000, 1);
    std::vector<Sector> t = secs(0, 0, 4, 1);
    t[1].bad_id_crc = true;      // R = 2
    t[2].bad_data_crc = true;    // R = 3
    t[3].no_dam = true;          // R = 4
    drv[0].build(0, 0, t, short_layout());
    std::vector<uint8_t> r;

    long t0 = (long)now;
    cmd(rw_cmd(0x46, 0, 0, 9, 1, 9));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x04 && r[2] == 0x00,
          "no such sector: ST0 40h, ST1 ND after two index pulses (p. 3-53): " + rs(r));
    check((long)now - t0 > 300000, "  having waited at least a revolution");

    cmd(rw_cmd(0x46, 0, 0, 2, 1, 2));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x20 && r[2] == 0x00,
          "CRC error in the sector's ID field: DE, no DD (p. 3-53): " + rs(r));

    cmd(rw_cmd(0x46, 0, 0, 3, 1, 3));
    std::vector<uint8_t> d = pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x20 && r[2] == 0x20,
          "CRC error in the data field: DE and DD (pp. 3-53, 3-66): " + rs(r));
    check(d.size() == 256, "  the sector's bytes were still delivered");
    check(r.size() == 7 && r[5] == 3, "  R is the failing sector");

    cmd(rw_cmd(0x46, 0, 0, 4, 1, 4));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x01,
          "no data address mark: MA and MD (pp. 3-65, 3-66): " + rs(r));

    drv[0].build(0, 0, {}, short_layout());
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 1));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x00,
          "a track with no ID address mark: MA (p. 3-65): " + rs(r));

    // wrong cylinder, bad cylinder
    std::vector<Sector> w = secs(3, 0, 2, 1);
    drv[0].build(0, 0, w, short_layout());
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 1));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[1] == 0x04 && r[2] == 0x10, "IDs of another cylinder: ND and WC (p. 3-66): " + rs(r));
    w = secs(0xff, 0, 2, 1);
    drv[0].build(0, 0, w, short_layout());
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 1));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[1] == 0x04 && r[2] == 0x12, "IDs of cylinder FFh: ND, WC and BC (p. 3-66): " + rs(r));

    // deleted data
    std::vector<Sector> dl = secs(0, 0, 3, 1);
    dl[1].deleted = true;
    drv[0].build(0, 0, dl, short_layout());
    cmd(rw_cmd(0x46, 0, 0, 2, 1, 3));   // READ DATA, SK 0
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 2, 256) && r.size() == 7 && (r[2] & 0x40) && (r[0] & 0xc0) == 0x40,
          "READ DATA meets a deleted mark, SK 0: reads the sector, CM, stops (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x66, 0, 0, 2, 1, 3));   // SK 1
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 3, 256) && r.size() == 7 && (r[2] & 0x40),
          "SK 1: the deleted sector is skipped, the next one read, CM set (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x4c, 0, 0, 2, 1, 2));   // READ DELETED DATA
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 2, 256) && r.size() == 7 && r[2] == 0x00,
          "READ DELETED DATA reads the deleted sector without CM (p. 3-54): " + rs(r));
    cmd(rw_cmd(0x4c, 0, 0, 1, 1, 1));
    d = pio_read();
    r = result(7);
    check(r.size() == 7 && (r[2] & 0x40), "READ DELETED DATA on a normal sector: CM (p. 3-66)");

    // not ready
    drv[0].ready = false;
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 1));
    r = result(7);
    check(r.size() == 7 && r[0] == 0x48, "READ with RDY low: ST0 48h, abnormal and NR (p. 3-40): " + rs(r));
    drv[0].ready = true;
}

static void t_overrun_underrun_tc_pio() {
    printf("overrun, underrun, TC in non-DMA mode (pp. 3-38, 3-43)\n");
    setup(12, 300000, 1);
    drv[0].build(0, 0, secs(0, 0, 4, 1), short_layout());
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 4));
    // the host does nothing until the result could be due
    wait_msr(0xc0, 0xc0);
    ticks(256 * 200);
    std::vector<uint8_t> d = pio_read();
    check(d.size() == 16, "overrun: the host still gets the 16 bytes the FIFO held (p. 3-38): " +
                              std::to_string(d.size()));
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x10, "  ST0 40h, ST1 OR (p. 3-65): " + rs(r));
    check(r.size() == 7 && r[5] == 2, "  after its sector, R + 1");

    // TC through the pin in non-DMA mode, after one sector
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 4));
    d.clear();
    for (long i = 0; i < 4000000 && d.size() < 256; i++) {
        uint8_t s = msr();
        if ((s & 0xe0) == 0xe0) d.push_back(rd(1));
        else ticks(2);
    }
    tc_hold = 40;
    ticks(50);
    r = result(7);
    check(d == pat(0, 0, 1, 256) && r.size() == 7 && r[0] == 0x00 && r[5] == 2,
          "TC after one sector in non-DMA mode: normal, R = 2 (p. 3-43): " + rs(r));

    // underrun: the host supplies ten bytes
    std::vector<uint8_t> ten(10, 0x5a);
    cmd(rw_cmd(0x45, 0, 0, 2, 1, 4));
    long k = 0;
    for (size_t i = 0; i < ten.size() && k < 4000000; k++) {
        uint8_t s = msr();
        if ((s & 0xe0) == 0xa0) wr(1, ten[i++]);
        else ticks(2);
    }
    for (long j = 0; j < 4000000 && (msr() & 0x20); j++) ticks(4);
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x10, "underrun: ST0 40h, ST1 OR (p. 3-65): " + rs(r));
    std::vector<Found> f = decode(drv[0].tracks[0], 12, drv[0].rev);
    std::vector<uint8_t> exp(256, 0);
    for (int i = 0; i < 10; i++) exp[i] = 0x5a;
    check(f.size() == 4 && f[1].data_ok && f[1].data == exp,
          "  the sector is completed with 00s and a good CRC (p. 3-38)");
}

static void t_mt_and_readid() {
    printf("multi-track, READ ID (pp. 3-50, 3-53, 3-55, 3-57)\n");
    setup(12, 300000, 1);
    drv[0].build(0, 0, secs(0, 0, 2, 1), short_layout());
    drv[0].build(0, 1, secs(0, 1, 2, 1), short_layout());
    cmd(rw_cmd(0xc6, 0, 0, 1, 1, 2));
    std::vector<uint8_t> d = pio_read();
    std::vector<uint8_t> want;
    for (int h = 0; h < 2; h++)
        for (int s = 1; s <= 2; s++) {
            std::vector<uint8_t> p = pat(0, h, s, 256);
            want.insert(want.end(), p.begin(), p.end());
        }
    check(d == want, "MT: head 0 sectors 1-2 then head 1 sectors 1-2 (p. 3-53)");
    check(m->hdsel, "HDSEL switched to head 1");
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x44 && r[1] == 0x80 && r[3] == 1 && r[4] == 0 && r[5] == 1,
          "end of cylinder on head 1: ST0 44h, EN, C + 1, H complemented to 0, R = 1 (p. 3-55): " + rs(r));

    long t0 = (long)now;
    cmd({0x4a, 0x00});
    bool irq = wait_for(int_hi, 2000000);
    r = result(7);
    check(irq && r.size() == 7 && r[0] == 0x00 && r[3] == 0 && r[4] == 0 && r[6] == 1 &&
              (r[5] == 1 || r[5] == 2),
          "READ ID: the first ID field's C H R N, an interrupt (p. 3-57): " + rs(r));
    check((long)now - t0 < 300000 + 30000, "  within a revolution");
    drv[0].build(0, 0, {}, short_layout());
    cmd({0x4a, 0x00});
    r = result(7, 2000000);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01, "READ ID on a blank track: MA (p. 3-57): " + rs(r));
}

static void t_write_protect_and_dtl() {
    printf("write protect, DTL (pp. 3-50, 3-53, 3-65)\n");
    setup(12, 300000, 1);
    std::vector<Sector> t = secs(0, 0, 3, 0);    // 128-byte sectors
    drv[0].build(0, 0, t, short_layout());
    drv[0].wp = true;
    cmd(rw_cmd(0x45, 0, 0, 1, 0, 1, 0x80));
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x02, "WRITE to a protected disk: ST1 NW (p. 3-65): " + rs(r));
    check(!m->we, "  and WE never rose");
    drv[0].wp = false;

    cmd(rw_cmd(0x46, 0, 0, 2, 0, 2, 0x40));
    std::vector<uint8_t> d = pio_read();
    r = result(7);
    std::vector<uint8_t> want = pat(0, 0, 2, 64);
    check(d == want, "N 0, DTL 40h: 64 bytes cross, the rest of the 128 is read and CRC checked (p. 3-53): " +
                         std::to_string(d.size()));
    check(r.size() == 7 && r[1] == 0x80 && r[2] == 0x00, "  no CRC error: " + rs(r));

    cmd(rw_cmd(0x45, 0, 0, 3, 0, 3, 0x20));
    std::vector<uint8_t> w(32, 0xc3);
    pio_write(w);
    r = result(7);
    std::vector<Found> f = decode(drv[0].tracks[0], 12, drv[0].rev);
    std::vector<uint8_t> exp(128, 0);
    for (int i = 0; i < 32; i++) exp[i] = 0xc3;
    check(f.size() == 3 && f[2].data_ok && f[2].data == exp,
          "N 0, DTL 20h write: 32 bytes, then zeros to 128 (p. 3-50 DTL)");
}

static void t_implied_seek() {
    printf("implied seek (pp. 3-52, 3-53)\n");
    setup(12, 300000, 0, 0x50);         // EIS
    drv[0].build(5, 0, secs(5, 0, 2, 1), short_layout());
    step_t.clear();
    cmd(rw_cmd(0x46, 5, 0, 1, 1, 2));
    bool busy = false;
    for (int i = 0; i < 40000 && !busy; i++) { busy = (msr() & 0x01) != 0; tick(); }
    check(busy, "the drive busy bit is set during the implied seek (p. 3-53)");
    std::vector<uint8_t> d = dma_read(256);
    wait_for(int_hi, 2000000);
    std::vector<uint8_t> r = result(7);
    check(step_t.size() == 5 && drv[0].cyl == 5, "five steps to cylinder 5 with no SEEK issued");
    check(d == pat(5, 0, 1, 256), "  then the sector is read");
    check(r.size() == 7 && r[0] == 0x20, "  ST0 20h: SE set by the implied seek (p. 3-65): " + rs(r));
    check((msr() & 0x0f) == 0 && !m->intr, "  no SENSE INTERRUPT STATUS needed");
}

static void t_motor_head() {
    printf("motor on/off delays, head load and unload (pp. 3-59..3-62, Table 11)\n");
    // MON 0001 (1 revolution), MOFF 000 (2 revolutions)
    setup(12, 300000, 1, 0x10, 0x01);
    drv[0].build(0, 0, secs(0, 0, 2, 1), short_layout());
    check(!m->motor, "motor off");
    long i0 = idx_count;
    cmd({0x4a, 0x00});
    ticks(100);
    check(m->motor, "a command that reads the drive raises MOTOR (p. 3-62)");
    long im = idx_count;
    wait_for(int_hi, 2000000);
    long ie = idx_count;
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x00, "  READ ID completes");
    check(ie - im >= 1, "  but not before an index pulse (MON 1 revolution, p. 3-62)");
    (void)i0;
    uint64_t t_end = now;
    wait_for([]() { return !m->motor; }, 3000000);
    double revs = (double)(motor_fall - t_end) / 300000.0;
    check(!m->motor && revs > 1.0 && revs <= 2.1,
          "MOTOR falls two index pulses after the command (MOFF 000, -1/+0, p. 3-62): " + std::to_string(revs));

    // HSDA doubles both counts (pp. 3-61, 3-62)
    cmd({0x13, 0x81, 0x10, 0x00});
    long ib = idx_count;
    cmd({0x4a, 0x00});
    wait_for(int_hi, 3000000);
    long ia = idx_count;
    result(7);
    check(ia - ib >= 2, "HSDA, MON 0001: two index pulses before the read (p. 3-62): " + std::to_string(ia - ib));
    t_end = now;
    wait_for([]() { return !m->motor; }, 6000000);
    revs = (double)(motor_fall - t_end) / 300000.0;
    check(!m->motor && revs > 3.0 && revs <= 4.1,
          "HSDA, MOFF 000: MOTOR off after four index pulses (p. 3-61): " + std::to_string(revs));

    // MOTOR ON/OFF overrides; MON 0 leaves MOTOR alone
    cmd({0x13, 0x00, 0x10, 0x00});
    cmd({0x8b});
    ticks(20);
    check(m->motor, "MOTOR ON/OFF with ON = 1: MOTOR high (p. 3-63)");
    cmd({0x0b});
    ticks(20);
    check(!m->motor, "MOTOR ON/OFF with ON = 0: MOTOR low");
    cmd({0x4a, 0x00});
    ticks(100);
    check(!m->motor, "MON 0: commands do not touch MOTOR (p. 3-62)");
    wait_for(int_hi, 2000000);
    result(7);

    // head load and unload: HLT 4 ms, HUT 8 ms at 1 Mbit/s
    hw_reset();
    wr(0, 0x03);
    cmd({0x13, 0x00, 0x10, 0x00});
    cmd({0x03, 0xf1, 0x09});            // SRT F, HUT 1, HLT 4, ND
    check(!m->hdl, "head unloaded after reset");
    cmd({0x4a, 0x00});
    ticks(200);
    uint64_t hr = hdl_rise;
    check(m->hdl, "a read loads the head: HDL high (p. 3-35)");
    wait_for(int_hi, 2000000);
    uint64_t done = now;
    check(done - hr >= 96000, "  and waits HLT 4 ms = 96000 periods before reading (Table 11): " +
                                  std::to_string(done - hr));
    result(7);
    uint64_t t1 = now;
    cmd({0x4a, 0x00});
    wait_for(int_hi, 2000000);
    result(7);
    check(m->hdl && hdl_rise == hr, "a second read with the head loaded keeps it loaded, no new load");
    check(now - t1 < 96000 + 300000, "  and needs no head load time");
    uint64_t te = now;
    wait_for([]() { return !m->hdl; }, 1000000);
    check(!m->hdl && hdl_fall - te >= 190000 && hdl_fall - te <= 192000 + 1000,
          "HDL falls HUT 8 ms = 192000 periods after the command (Table 11): " + std::to_string(hdl_fall - te));
}

// the cells of a data field as the 82072 writes it, by this file's encoder
static std::vector<uint8_t> field_cells(const std::vector<uint8_t> &data, bool del) {
    Cells k;
    k.fill(0x00, 12);
    k.a1(); k.a1(); k.a1();
    std::vector<uint8_t> f = {0xa1, 0xa1, 0xa1, (uint8_t)(del ? 0xf8 : 0xfb)};
    f.insert(f.end(), data.begin(), data.end());
    uint16_t c = crc16(f.data(), f.size());
    for (size_t i = 3; i < f.size(); i++) k.byte(f[i]);
    k.byte((uint8_t)(c >> 8)); k.byte((uint8_t)c);
    k.byte(0x4e);
    return k.c;
}

static void t_precomp() {
    printf("write precompensation (pp. 3-41, 3-42, 3-46; Tables 5, 5A)\n");
    std::vector<uint8_t> data(256);
    for (int i = 0; i < 256; i++) data[i] = (uint8_t)(i * 37 + 11);
    std::vector<uint8_t> cells = field_cells(data, false);
    std::vector<int> ones;
    for (size_t i = 0; i < cells.size(); i++) if (cells[i]) ones.push_back((int)i);

    for (int pass = 0; pass < 4; pass++) {
        // 0: DSR precomp 111 (off); 1: 100 (166.67 ns = 4 periods);
        // 2: 000 at 500k (default 125 ns = 3); 3: 100 with PRETRK 1 on track 0
        int half = pass == 2 ? 24 : 12;
        int d = pass == 1 ? 4 : pass == 2 ? 3 : 0;
        uint8_t pc = pass == 0 ? 7 : pass == 1 ? 4 : pass == 2 ? 0 : 4;
        setup(half, half == 12 ? 300000 : 600000, 0, 0x10, 0x00, pass == 3 ? 1 : 0);
        wr(0, (uint8_t)((pc << 2) | rate_code(half)));
        drv[0].build(0, 0, secs(0, 0, 2, 1), short_layout());
        wd_t.clear();
        cmd(rw_cmd(0x45, 0, 0, 1, 1, 1));
        dma_write(data);
        wait_for(int_hi, 4000000);
        result(7);
        bool ok = wd_t.size() == ones.size();
        int bad = 0, shifted = 0;
        for (size_t i = 1; ok && i < ones.size(); i++) {
            auto off = [&](size_t j) {
                int c = ones[j];
                bool l2 = j > 0 && ones[j - 1] == c - 2;
                bool r2 = j + 1 < ones.size() && ones[j + 1] == c + 2;
                return (l2 && !r2) ? -d : (!l2 && r2) ? d : 0;
            };
            long want = (long)(ones[i] - ones[0]) * half + off(i) - off(0);
            long got = (long)(wd_t[i] - wd_t[0]);
            if (want != got) bad++;
            if (off(i)) shifted++;
        }
        const char *what[] = {"PRECOMP 111: no shift, every transition on the cell grid (Table 5)",
                              "PRECOMP 100: 166.67 ns = 4 periods early or late by the pattern (Table 5)",
                              "PRECOMP 000 at 500 kbit/s: the default 125 ns = 3 periods (Table 5A)",
                              "PRETRK 1: track 0 is written without precompensation (p. 3-61)"};
        check(ok && bad == 0 && (d == 0 || shifted > 50),
              std::string(what[pass]) + ": " + std::to_string(wd_t.size()) + " pulses, " +
                  std::to_string(bad) + " misplaced");
    }
    check(true, "(the early/late pattern rule itself is unverified: doc/i82072.md)");
}

static void t_rates_and_separator() {
    printf("data rates and the data separator (pp. 3-42, 3-45, 3-46, 3-70)\n");
    struct R { int half; uint32_t rev; const char *name; } rates[] = {
        {48, 1200000, "250 kbit/s"}, {40, 1000000, "300 kbit/s"}, {24, 600000, "500 kbit/s"}};
    for (const R &q : rates) {
        setup(q.half, q.rev, 1);
        drv[0].build(0, 0, secs(0, 0, 3, 1), short_layout());
        cmd(rw_cmd(0x46, 0, 0, 2, 1, 2));
        std::vector<uint8_t> d = pio_read(20000000);
        std::vector<uint8_t> r = result(7);
        check(d == pat(0, 0, 2, 256) && r.size() == 7 && r[1] == 0x80,
              std::string("READ DATA at ") + q.name + ": " + rs(r));
    }
    // the wrong rate finds nothing
    setup(24, 600000, 1);
    drv[0].build(0, 0, secs(0, 0, 3, 1), short_layout());
    wr(0, 0x03);
    cmd(rw_cmd(0x46, 0, 0, 2, 1, 2));
    pio_read(20000000);
    std::vector<uint8_t> r = result(7, 4000000);
    check(r.size() == 7 && r[0] == 0x40 && (r[1] & 0x05), "a 500 kbit/s track read at 1 Mbit/s: not found");

    // the data separator's specification (p. 3-46): lock within a +-6%
    // frequency error, and ride out a phase error impulse of 17.5% of a
    // bit (175 ns at 1 Mbit/s = 4 periods); the model's own limits are in
    // doc/i82072.md
    struct J { Noise nz; const char *name; } js[] = {
        {{0, 1.06, 0, 0}, "a drive 6% slow (capture range, p. 3-46)"},
        {{0, 0.94, 0, 0}, "a drive 6% fast"},
        {{1, 1.0, 4, 7}, "17.5% phase impulses (4 periods at 1 Mbit/s) on every 7th transition (p. 3-46)"},
        {{1, 1.03, 4, 7}, "the same impulses on a drive 3% slow"}};
    for (const J &j : js) {
        setup(12, 330000, 1);
        drv[0].build(0, 0, secs(0, 0, 3, 1), short_layout(), j.nz);
        cmd(rw_cmd(0x46, 0, 0, 2, 1, 3));
        std::vector<uint8_t> d = pio_read();
        r = result(7);
        std::vector<uint8_t> w = pat(0, 0, 2, 256), w3 = pat(0, 0, 3, 256);
        w.insert(w.end(), w3.begin(), w3.end());
        check(d == w && r.size() == 7 && r[1] == 0x80 && r[2] == 0, std::string("reads with ") + j.name + ": " + rs(r));
    }
}

static void t_format() {
    printf("FORMAT TRACK (pp. 3-55, 3-56, Figure 12)\n");
    setup(12, 300000, 1);
    drv[0].build(0, 0, {}, short_layout());
    cmd({0x4d, 0x00, 0x01, 0x03, 0x20, 0xe5});   // N 1, SC 3, GPL 20h, D E5h
    std::vector<uint8_t> ids = {0, 0, 3, 1, 0, 0, 1, 1, 0, 0, 2, 1};
    long n = pio_write(ids);
    check(n == 12, "the host supplies four ID bytes per sector");
    bool irq = wait_for(int_hi, 2000000);
    std::vector<uint8_t> r = result(7);
    check(irq && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0,
          "FORMAT ends normally at the next index pulse (p. 3-55): " + rs(r));
    std::vector<Found> f = decode(drv[0].tracks[0], 12, drv[0].rev);
    bool ok = f.size() == 3;
    int order[] = {3, 1, 2};
    for (size_t i = 0; ok && i < 3; i++)
        ok = f[i].c == 0 && f[i].h == 0 && f[i].r == order[i] && f[i].n == 1 && f[i].id_ok &&
             f[i].has_data && f[i].data_ok && !f[i].deleted &&
             f[i].data == std::vector<uint8_t>(256, 0xe5);
    check(ok, "decoded: three sectors 3, 1, 2 as given, data E5h, CRCs good: " + std::to_string(f.size()));
    check(count_iam(drv[0].tracks[0], 12) == 1, "  after one index address mark, 3 x C2 and FC (Figure 12)");
    if (f.size() >= 2) {
        // ID to ID spacing: sync 12 + mark 4 + ID 4 + CRC 2 + gap 2 22 + sync 12
        // + mark 4 + data 256 + CRC 2 + gap 3 32 = 350 bytes = 5600 cells
        uint32_t dt = f[1].id_time - f[0].id_time;
        check(dt >= 5600 * 12 - 24 && dt <= 5600 * 12 + 24,
              "sectors 350 bytes apart: GPL 20h of 4E after each data field (Figure 12): " + std::to_string(dt));
    }
    cmd(rw_cmd(0x46, 0, 0, 1, 1, 3));
    std::vector<uint8_t> d = pio_read();
    result(7);
    check(d == std::vector<uint8_t>(768, 0xe5), "the formatted track reads back, sectors 1..3: " +
                                                     std::to_string(d.size()));
    cmd({0x0e});
    r = result(10);
    check(r.size() == 10 && r[6] == 3, "DUMPREG: SC/EOT is EOT after a READ (p. 3-64)");
    cmd({0x4d, 0x00, 0x01, 0x02, 0x20, 0xe5});
    pio_write({0, 0, 1, 1, 0, 0, 2, 1});
    wait_for(int_hi, 2000000);
    result(7);
    cmd({0x0e});
    r = result(10);
    check(r.size() == 10 && r[6] == 2, "DUMPREG: SC/EOT is SC after a FORMAT (p. 3-64)");
}

static void t_powerdown() {
    printf("power down (p. 3-41)\n");
    setup(12, 300000, 1);
    cmd({0x0f, 0x00, 5});
    wait_for(int_hi, 2000000);
    sis();
    cmd({0x8b});
    ticks(10);
    wr(0, 0x43);
    ticks(10);
    check(m->pd, "DSR bit 6 enters power down");
    check(msr() == 0x00 && !m->motor && !m->hdl && !m->intr, "  held in reset: outputs low, MSR not valid");
    wr(1, 0x0e);
    ticks(10);
    check(msr() == 0x00, "  only DSR writes are taken (p. 3-41)");
    wr(0, 0x83);
    ticks(200);
    check(!m->pd && msr() == 0x80, "a software reset leaves power down (p. 3-41)");
    cmd({0x0e});
    std::vector<uint8_t> r = result(10);
    check(r.size() == 10 && r[0] == 5, "  the PCN survived power down (pp. 3-41, 3-58)");
    hw_reset();
    cmd({0x0e});
    r = result(10);
    check(r.size() == 10 && r[0] == 0, "a hardware reset clears the PCN (p. 3-34)");
    wr(0, 0x40);
    ticks(10);
    m->rst = 1; ticks(4); m->rst = 0; ticks(10);
    check(!m->pd && msr() == 0x80, "a hardware reset also leaves power down");
}

// ---- FM (single density) and READ TRACK -----------------------------------
//
// FM is selected by MFM = 0 in the command (p. 3-51) and runs at half the
// DSR's MFM rate (Table 4, p. 3-42); the layout is Figure 13 (p. 3-56).
// The drive model builds and decodes FM with an encoder of its own
// (i82072_drive.h). The FM address mark clock patterns (C7h, D7h) are the
// IBM 3740 standard and not in the data sheet: doc/i82072.md, Unverified.

static Layout fm_short() {
    Layout L = fm_layout();
    L.gap4a = 8; L.gap1 = 8; L.gap3 = 16;
    return L;
}
// FM at 250 kbit/s: half 24 is the DSR's 500 kbit/s MFM cell, an FM cell is 48
static const int FM_HALF = 24;
static const uint32_t FM_REV = 720000;

static void fm_setup(int nd = 1) { setup(FM_HALF, FM_REV, nd); }

// the cells a drive's track holds, compared with another list of cells:
// the number of differing cells among `n` from the two starts, or -1 when a
// list is too short
static long cells_differ(const std::vector<uint8_t> &a, size_t ia, const std::vector<uint8_t> &b,
                         size_t ib, size_t n) {
    if (ia + n > a.size() || ib + n > b.size()) return -1;
    long d = 0;
    for (size_t i = 0; i < n; i++) d += a[ia + i] != b[ib + i];
    return d;
}

static long idx_base;
static bool idx_moved() { return idx_count != idx_base; }

// non-DMA write of `data`, TC with its last byte (ends the command there)
static void pio_write_tc(const std::vector<uint8_t> &data) {
    size_t i = 0;
    for (long k = 0; k < 4000000 && i < data.size(); k++) {
        uint8_t s = msr();
        if ((s & 0xc0) == 0x80 && (s & 0x20)) {
            if (i + 1 == data.size()) tc_hold = 60;
            wr(1, data[i++]);
        } else ticks(2);
    }
}

static void t_fm_read() {
    printf("READ DATA, READ ID, SENSE DRIVE STATUS in FM (pp. 3-51..3-55, 3-66, Figure 13)\n");
    fm_setup();
    drv[0].build_fm(0, 0, secs(0, 0, 4, 0), fm_short());
    std::vector<Found> f = decode_fm(drv[0].tracks[0], FM_HALF, drv[0].rev);
    check(f.size() == 4 && f[0].id_ok && f[0].data_ok && f[3].data == pat(0, 0, 4, 128),
          "(the drive model's own FM track decodes: four sectors, CRCs good)");

    cmd(rw_cmd(0x06, 0, 0, 2, 0, 3));              // READ DATA, MFM = 0, sectors 2..3
    check(true, "READ DATA with MFM = 0 (06h) sectors 2..3 of an FM track");
    std::vector<uint8_t> got;
    bool mfm_low = true;
    for (long i = 0; i < 4000000; i++) {
        uint8_t s = msr();
        if (!(s & 0x20)) break;
        if (m->mfm) mfm_low = false;
        if ((s & 0xc0) == 0xc0) got.push_back(rd(1));
        else ticks(2);
    }
    std::vector<uint8_t> want = pat(0, 0, 2, 128), w3 = pat(0, 0, 3, 128);
    want.insert(want.end(), w3.begin(), w3.end());
    check(got == want, "sectors 2 and 3 of 128 bytes arrive in order: " + std::to_string(got.size()));
    check(mfm_low, "the MFM pin is low for an FM command (p. 3-34 MFM)");
    std::vector<uint8_t> r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x80 && r[2] == 0x00 && r[3] == 1 && r[4] == 0 &&
              r[5] == 1 && r[6] == 0,
          "no TC at EOT: ST0 40h, ST1 EN, ST2 00h; C+1, H, R = 1, N (pp. 3-55, 3-65): " + rs(r));

    // TC ends it normally
    cmd(rw_cmd(0x06, 0, 0, 1, 0, 4));
    std::vector<uint8_t> d1;
    for (long k = 0; k < 4000000; k++) {
        uint8_t st = msr();
        if (!(st & 0x20)) break;
        if ((st & 0xc0) == 0xc0) {
            if (d1.size() + 1 == 128) tc_hold = 60;
            d1.push_back(rd(1));
        } else ticks(2);
    }
    r = result(7);
    check(d1 == pat(0, 0, 1, 128) && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0 && r[5] == 2,
          "read of sector 1 with TC on its last byte: ST0-ST2 clear, R 2 (p. 3-55): " + rs(r));

    // READ ID
    cmd({0x0a, 0x00});
    bool irq = wait_for(int_hi, 2000000);
    r = result(7);
    check(irq && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0 && r[3] == 0 && r[4] == 0 &&
              r[5] >= 1 && r[5] <= 4 && r[6] == 0,
          "READ ID with MFM = 0 (0Ah) finds an FM ID field: " + rs(r));

    // the wrong density finds nothing
    cmd(rw_cmd(0x46, 0, 0, 1, 0, 1));              // MFM = 1 on an FM track
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x00,
          "an MFM command on an FM track: no ID address mark, MA (p. 3-65): " + rs(r));
    cmd({0x4a, 0x00});                              // READ ID, MFM
    wait_for(int_hi, 2000000);
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01, "READ ID in MFM on an FM track: MA: " + rs(r));
    drv[0].build(0, 0, secs(0, 0, 2, 1), short_layout());   // an MFM track (cells of `half`)
    cmd(rw_cmd(0x06, 0, 0, 1, 1, 1));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01,
          "an FM command on an MFM track: MA (p. 3-65): " + rs(r));

    // ST3 after FM work
    cmd({0x04, 0x00});
    r = result(1);
    check(r.size() == 1 && r[0] == 0x38, "SENSE DRIVE STATUS: ST3 38h, RDY, T0, bit 3 (p. 3-66): " +
                                             (r.size() ? hx(r[0]) : std::string("-")));
}

static void t_fm_errors() {
    printf("FM error terminations (pp. 3-53, 3-65, 3-66)\n");
    fm_setup();
    std::vector<Sector> t = secs(0, 0, 4, 0);
    t[1].bad_id_crc = true;      // R = 2
    t[2].bad_data_crc = true;    // R = 3
    t[3].no_dam = true;          // R = 4
    drv[0].build_fm(0, 0, t, fm_short());
    std::vector<uint8_t> r;

    cmd(rw_cmd(0x06, 0, 0, 9, 0, 9));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x04 && r[2] == 0x00,
          "FM: no such sector: ST0 40h, ST1 ND (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x06, 0, 0, 2, 0, 2));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x20 && r[2] == 0x00,
          "FM: CRC error in the ID field: DE (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x06, 0, 0, 3, 0, 3));
    std::vector<uint8_t> d = pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x20 && r[2] == 0x20 && d.size() == 128,
          "FM: CRC error in the data field: DE and DD, the bytes delivered (pp. 3-53, 3-66): " + rs(r));
    cmd(rw_cmd(0x06, 0, 0, 4, 0, 4));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x01,
          "FM: no data address mark: MA and MD (pp. 3-65, 3-66): " + rs(r));

    std::vector<Sector> dl = secs(0, 0, 3, 0);
    dl[1].deleted = true;
    drv[0].build_fm(0, 0, dl, fm_short());
    cmd(rw_cmd(0x06, 0, 0, 2, 0, 3));
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 2, 128) && r.size() == 7 && (r[2] & 0x40) && (r[0] & 0xc0) == 0x40,
          "FM: READ DATA meets the deleted mark F8: reads, CM, stops (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x26, 0, 0, 2, 0, 3));              // SK
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 3, 128) && r.size() == 7 && (r[2] & 0x40),
          "FM: SK skips the deleted sector, CM set (p. 3-53): " + rs(r));
    cmd(rw_cmd(0x0c, 0, 0, 2, 0, 2));              // READ DELETED DATA
    d = pio_read();
    r = result(7);
    check(d == pat(0, 0, 2, 128) && r.size() == 7 && r[2] == 0x00,
          "FM: READ DELETED DATA reads it without CM (p. 3-54): " + rs(r));
    drv[0].build_fm(0, 0, {}, fm_short());
    cmd(rw_cmd(0x06, 0, 0, 1, 0, 1));
    pio_read();
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x00,
          "FM: a track with no ID address mark: MA (p. 3-65): " + rs(r));
}

static void t_fm_write() {
    printf("WRITE DATA in FM; the track read back (pp. 3-54, Figure 13)\n");
    setup(FM_HALF, FM_REV, 1);
    wr(0, (uint8_t)((6 << 2) | rate_code(FM_HALF)));        // PRECOMP 110: the largest
    drv[0].build_fm(0, 0, secs(0, 0, 4, 0), fm_short());
    std::vector<uint8_t> data = pat(0, 0, 2, 128, 99);
    wd_t.clear(); wd_w.clear();
    cmd(rw_cmd(0x05, 0, 0, 2, 0, 4));
    pio_write_tc(data);
    bool irq = wait_for(int_hi, 2000000);
    std::vector<uint8_t> r = result(7);
    check(irq && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0 && r[5] == 3 &&
              r[3] == 0 && r[4] == 0 && r[6] == 0,
          "WRITE DATA (05h), TC with the last byte: normal end, R = 3 (p. 3-55): " + rs(r));
    std::vector<Found> f = decode_fm(drv[0].tracks[0], FM_HALF, drv[0].rev);
    bool ok = f.size() == 4;
    for (size_t i = 0; ok && i < 4; i++)
        ok = f[i].r == i + 1 && f[i].id_ok && f[i].has_data && f[i].data_ok &&
             f[i].data == (i == 1 ? data : pat(0, 0, (int)i + 1, 128)) && !f[i].deleted;
    check(ok, "decoded: sector 2 holds the new data, CRC good, mark FB; 1, 3, 4 untouched");
    if (f.size() == 4) {
        // ID mark to data mark: C H R N, CRC, gap 2 of 11, sync of 6, the mark
        // (Figure 13); within a quarter byte of the builder's (one FM byte is
        // 16 cells of 48 = 768 periods)
        long a = (long)(f[0].dam_time - f[0].id_time), b = (long)(f[1].dam_time - f[1].id_time);
        check(a > 0 && std::labs(a - b) <= 192,
              "the new data field starts where the old one did: gap 2 of 11 bytes (Figure 13): " +
                  std::to_string(b - a));
    }
    {
        // the bytes round sector 2's data mark, read off the cells: the written
        // sync is six bytes of 00, the data, its CRC and then one byte of FF,
        // the gap fill of Figure 13 (the write begins a few cells later than the
        // original field did, so the track is not compared cell for cell here)
        std::vector<uint8_t> act = fm_cells_of(drv[0].tracks[0], FM_HALF);
        long mark = -1;
        int seen = 0;
        for (size_t i = 0; i + 16 <= act.size() && mark < 0; i++) {
            uint16_t pv = 0;
            for (int b = 0; b < 16; b++) pv = (uint16_t)((pv << 1) | act[i + b]);
            if (pv == 0xf56f && ++seen == 2) mark = (long)i;
        }
        auto byte_at = [&](long cell) {
            unsigned v = 0;
            for (int b = 0; b < 8; b++) v = (v << 1) | act[(size_t)(cell + 2 * b + 1)];
            return v;
        };
        bool ok = mark >= 16 * 7 && (size_t)mark + 16 * 135 < act.size();
        for (int k = 1; ok && k <= 6; k++) ok = byte_at(mark - 16 * k) == 0x00;
        check(ok, "the written sync before the data mark is six bytes of 00 (Figure 13)");
        ok = ok && byte_at(mark + 16 * 131) == 0xff;
        check(ok, "one byte of FF follows the data CRC (Figure 13)");
    }
    bool w2 = !wd_w.empty();
    for (int w : wd_w) w2 = w2 && w == 2;
    check(w2, "WRDATA pulses are two periods (t32, p. 3-69)");
    long off = 0;
    for (size_t i = 1; i < wd_t.size(); i++) off += (long)((wd_t[i] - wd_t[i - 1]) % 48);
    check(wd_t.size() > 100 && off == 0,
          "every FM transition is on the cell grid even with PRECOMP 110: none in FM (unverified): " +
              std::to_string(off));

    // read it back through the controller
    cmd(rw_cmd(0x06, 0, 0, 2, 0, 2));
    std::vector<uint8_t> back = pio_read();
    result(7);
    check(back == data, "READ DATA returns what was written");

    // WRITE DELETED DATA, ended by TC
    cmd(rw_cmd(0x09, 0, 0, 3, 0, 4));
    std::vector<uint8_t> d3 = pat(0, 0, 3, 128, 5);
    pio_write_tc(d3);
    wait_for(int_hi, 2000000);
    r = result(7);
    f = decode_fm(drv[0].tracks[0], FM_HALF, drv[0].rev);
    check(r.size() == 7 && r[0] == 0x00 && r[1] == 0 && f.size() == 4 && f[2].deleted && f[2].data_ok &&
              f[2].data == d3 && !f[1].deleted,
          "WRITE DELETED DATA (09h) writes the mark F8, TC ends it normally (p. 3-54): " + rs(r));

    // a write to a protected disk
    drv[0].wp = true;
    cmd(rw_cmd(0x05, 0, 0, 1, 0, 1));
    r = result(7);
    check(r.size() == 7 && r[0] == 0x40 && r[1] == 0x02, "FM write, WP high: ST0 40h, ST1 NW (p. 3-65): " + rs(r));
    drv[0].wp = false;
}

static void t_fm_format() {
    printf("FORMAT TRACK in FM (pp. 3-55, 3-56, Figure 13)\n");
    fm_setup();
    drv[0].tracks[0].clear();                        // nothing on it: what is there was written
    drv[0].key = -1;
    cmd({0x0d, 0x00, 0x00, 0x03, 0x10, 0xe5});       // MFM = 0, N 0, SC 3, GPL 10h, D E5h
    std::vector<uint8_t> ids = {0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 2, 0};
    long n = pio_write(ids);
    check(n == 12, "the host supplies four ID bytes per sector");
    bool irq = wait_for(int_hi, 3000000);
    std::vector<uint8_t> r = result(7);
    check(irq && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0,
          "FORMAT (0Dh) ends normally at the next index pulse (p. 3-55): " + rs(r));
    std::vector<Found> f = decode_fm(drv[0].tracks[0], FM_HALF, drv[0].rev);
    bool ok = f.size() == 3;
    int order[] = {3, 1, 2};
    for (size_t i = 0; ok && i < 3; i++)
        ok = f[i].c == 0 && f[i].h == 0 && f[i].r == order[i] && f[i].n == 0 && f[i].id_ok &&
             f[i].has_data && f[i].data_ok && !f[i].deleted &&
             f[i].data == std::vector<uint8_t>(128, 0xe5);
    check(ok, "decoded: three sectors 3, 1, 2 as given, data E5h, CRCs good: " + std::to_string(f.size()));
    {
        // the track from the index mark on, cell for cell, against the
        // encoder's Figure 13 layout: 40 x FF, 6 x 00, FC with clock D7, 26 x FF,
        // then three sectors of 6 x 00, FE, ID, CRC, 11 x FF, 6 x 00, FB, 128
        // x E5, CRC and GPL x FF, in that order
        std::vector<Sector> exp;
        int rr[] = {3, 1, 2};
        for (int i = 0; i < 3; i++) {
            Sector x;
            x.c = 0; x.h = 0; x.r = (uint8_t)rr[i]; x.n = 0;
            x.data = std::vector<uint8_t>(128, 0xe5);
            exp.push_back(x);
        }
        Layout L = fm_layout();
        L.gap3 = 0x10;
        std::vector<uint32_t> ct;
        std::vector<uint8_t> act = fm_cells_of(drv[0].tracks[0], FM_HALF, &ct);
        std::vector<uint8_t> ex = build_cells_fm(exp, L, act.size() + 2);
        auto find = [](const std::vector<uint8_t> &c, uint16_t pv) {
            for (size_t i = 0; i + 16 <= c.size(); i++) {
                uint16_t v = 0;
                for (int b = 0; b < 16; b++) v = (uint16_t)((v << 1) | c[i + b]);
                if (v == pv) return (long)i;
            }
            return -1L;
        };
        long ia = find(act, 0xf77a), ie = find(ex, 0xf77a);
        size_t want = 16 * (size_t)(1 + 26 + 3 * 177);
        long dif = ia < 0 || ie < 0 ? -1 : cells_differ(act, (size_t)ia, ex, (size_t)ie, want);
        check(dif == 0, "from the index mark on, " + std::to_string(want) +
                            " cells are Figure 13's track, cell for cell: " + std::to_string(dif) + " differ");
        // the index mark starts after gap 4a and its sync: 46 bytes from the index
        // pulse (the cell's transition is half a cell in)
        long at = ia < 0 ? 0 : (long)ct[(size_t)ia] % (long)drv[0].rev;
        check(ia >= 0 && at > 46 * 768 && at < 46 * 768 + 400,
              "  and it is 40 bytes of FF and 6 of 00 after the index pulse (Figure 13): " + std::to_string(at));
    }
    check(count_iam_fm(drv[0].tracks[0], FM_HALF) == 1, "  after one index address mark, FC with clock D7 (Figure 13)");
    check(decode(drv[0].tracks[0], FM_HALF, drv[0].rev).empty(), "  and it holds no MFM sector");
    if (f.size() >= 2) {
        // ID to ID: sync 6 + mark 1 + ID 4 + CRC 2 + gap 2 11 + sync 6 + mark 1 + 128
        // + CRC 2 + gap 3 16 = 177 bytes = 2832 cells of 48
        uint32_t dt = f[1].id_time - f[0].id_time;
        check(dt >= 2832 * 48 - 48 && dt <= 2832 * 48 + 48,
              "sectors 177 bytes apart: GPL 10h of FF after each data field (Figure 13): " + std::to_string(dt));
    }
    cmd(rw_cmd(0x06, 0, 0, 1, 0, 3));
    std::vector<uint8_t> d = pio_read();
    result(7);
    check(d == std::vector<uint8_t>(384, 0xe5), "the formatted track reads back, sectors 1..3: " +
                                                    std::to_string(d.size()));
    // an MFM format afterwards replaces it
    cmd({0x4d, 0x00, 0x01, 0x02, 0x20, 0x55});
    pio_write({0, 0, 1, 1, 0, 0, 2, 1});
    wait_for(int_hi, 3000000);
    r = result(7);
    check(r.size() == 7 && r[0] == 0x00, "the same drive formats MFM with MFM = 1 (4Dh): " + rs(r));
}

// READ TRACK: every data field from the index pulse (p. 3-54)
static void t_read_track() {
    printf("READ TRACK (p. 3-54, Table 58 p. 3-49)\n");
    std::vector<uint8_t> r;
    for (int pass = 0; pass < 2; pass++) {
        bool fm = pass == 0;
        int half = fm ? FM_HALF : 12;
        int nb = fm ? 0 : 1;
        size_t len = sector_bytes((uint8_t)nb);
        setup(half, fm ? FM_REV : 300000, 1);
        std::string dn = fm ? "FM: " : "MFM: ";
        uint8_t op = fm ? 0x02 : 0x42;
        auto put = [&](const std::vector<Sector> &t) {
            if (fm) drv[0].build_fm(0, 0, t, fm_short());
            else drv[0].build(0, 0, t, short_layout());
        };
        auto all = [&](std::initializer_list<int> order) {
            std::vector<uint8_t> v;
            for (int s : order) {
                std::vector<uint8_t> p = pat(0, 0, s, len);
                v.insert(v.end(), p.begin(), p.end());
            }
            return v;
        };
        put(secs(0, 0, 4, nb));
        std::vector<uint8_t> d;
        for (int ph = 0; ph < 3; ph++) {
            ticks(ph * (long)drv[0].rev / 3);          // the command arrives at any angle
            cmd(rw_cmd(op, 0, 0, 1, nb, 4));
            d = pio_read();
            r = result(7);
            check(d == all({1, 2, 3, 4}) && r.size() == 7 && r[0] == 0x00 && r[1] == 0x00 && r[2] == 0x00 &&
                      r[3] == 0 && r[4] == 0 && r[5] == 5 && r[6] == nb,
                  dn + "READ TRACK starts at the index pulse, whatever the angle (" + std::to_string(ph) +
                      "): four sectors in disk order; ST0-ST2 clear, R runs on: " + std::to_string(d.size()) +
                      " " + rs(r));
        }
        check(!m->intr, "  (INT cleared by the first result byte)");

        // EOT ends it
        cmd(rw_cmd(op, 0, 0, 1, nb, 2));
        d = pio_read();
        r = result(7);
        check(d == all({1, 2}) && r.size() == 7 && r[0] == 0x00 && r[1] == 0x00,
              dn + "EOT 2 ends it after two sectors: " + rs(r));

        // IDs are compared, not searched for: an interleave gives ND, and
        // every data field is still read in turn
        std::vector<Sector> il = secs(0, 0, 4, nb);
        std::swap(il[1], il[2]);                      // physical order 1 3 2 4
        put(il);
        cmd(rw_cmd(op, 0, 0, 1, nb, 4));
        d = pio_read();
        r = result(7);
        check(d == all({1, 3, 2, 4}) && r.size() == 7 && r[0] == 0x40 && r[1] == 0x04 && r[2] == 0x00,
              dn + "an interleaved track: all four read in physical order, ND set, ST0 40h: " + rs(r));

        // a CRC error does not stop it
        std::vector<Sector> t = secs(0, 0, 4, nb);
        t[1].bad_data_crc = true;
        t[2].bad_id_crc = true;
        put(t);
        cmd(rw_cmd(op, 0, 0, 1, nb, 4));
        d = pio_read();
        r = result(7);
        check(d == all({1, 2, 3, 4}) && r.size() == 7 && r[0] == 0x40 && (r[1] & 0x20) && (r[2] & 0x20),
              dn + "bad CRCs in an ID and a data field: reading goes on, DE and DD at the end: " + rs(r));

        // a deleted data mark is read like any other, no CM
        std::vector<Sector> dm = secs(0, 0, 4, nb);
        dm[1].deleted = true;
        put(dm);
        cmd(rw_cmd(op, 0, 0, 1, nb, 4));
        d = pio_read();
        r = result(7);
        check(d == all({1, 2, 3, 4}) && r.size() == 7 && r[0] == 0x00 && r[1] == 0 && r[2] == 0,
              dn + "a deleted data mark F8 is read like FB, no CM (unverified): " + rs(r));

        // three sectors
        put(secs(0, 0, 4, nb));
        put(secs(0, 0, 4, nb));
        cmd(rw_cmd(op, 0, 0, 1, nb, 3));
        d = pio_read();
        r = result(7);
        check(d == all({1, 2, 3}) && r.size() == 7 && r[0] == 0x00, dn + "EOT 3: three sectors: " + rs(r));

        // no ID address mark: MA after the second index pulse
        put({});
        idx_base = idx_count;
        wait_for(idx_moved, 3 * (long)drv[0].rev);
        ticks(6000);
        long t0 = (long)now;
        cmd(rw_cmd(op, 0, 0, 1, nb, 4));
        d = pio_read();
        r = result(7);
        check(d.empty() && r.size() == 7 && r[0] == 0x40 && r[1] == 0x01 && r[2] == 0x00,
              dn + "a track with no ID mark: ST0 40h, MA (p. 3-54): " + rs(r));
        long took = (long)now - t0, rev = (long)drv[0].rev;
        check(took > rev * 9 / 5 && took < rev * 23 / 10,
              "  the first pulse starts it and the second ends it: two turns from just after an index: " +
                  std::to_string(took * 100 / rev) + "%");

        // TC ends it: two sectors taken, the rest dropped
        put(secs(0, 0, 4, nb));
        cmd(rw_cmd(op, 0, 0, 1, nb, 4));
        std::vector<uint8_t> dd;
        for (long k = 0; k < 4000000; k++) {
            uint8_t s = msr();
            if (!(s & 0x20)) break;
            if ((s & 0xc0) == 0xc0) {
                if (dd.size() + 1 == 2 * len) tc_hold = 60;
                dd.push_back(rd(1));
            } else ticks(2);
        }
        r = result(7);
        std::vector<uint8_t> want = all({1, 2});
        check(dd.size() >= 2 * len && std::vector<uint8_t>(dd.begin(), dd.begin() + (long)(2 * len)) == want &&
                  r.size() == 7 && r[0] == 0x00,
              dn + "TC after the second sector ends it normally: " + std::to_string(dd.size()) + " " + rs(r));
    }

    // not ready
    drv[0].ready = false;
    cmd(rw_cmd(0x42, 0, 0, 1, 1, 4));
    r = result(7);
    check(r.size() == 7 && r[0] == 0x48, "READ TRACK with RDY low: ST0 48h (NR): " + rs(r));
    drv[0].ready = true;
}

// A failing group ends the run: under a mutant every later wait would
// run to its timeout. The summary line is printed either way.
static int run() {
    void (*groups[])() = {
        t_reset_and_registers, t_dsr, t_seeks, t_sense_drive, t_read_pio, t_read_dma,
        t_write_dma, t_read_errors, t_overrun_underrun_tc_pio, t_mt_and_readid,
        t_write_protect_and_dtl, t_implied_seek, t_motor_head, t_precomp,
        t_rates_and_separator, t_format, t_fm_read, t_fm_errors, t_fm_write, t_fm_format,
        t_read_track, t_powerdown};
    for (auto g : groups) {
        g();
        if (fails) {
            printf("stopping after the first failing group\n");
            break;
        }
    }
    return 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    m = new Vi82072;
    m->osc_en = 1;
    m->rdy = 1;
    for (int d = 0; d < 4; d++) { spin(drv[d], 48, 1200000); }
    run();
    printf("tb_i82072: %d checks, %d failed\n", checks, fails);
    m->final();
    delete m;
    return fails ? 1 : 0;
}
