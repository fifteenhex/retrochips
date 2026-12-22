// tb_am7990_bus.cpp - the Am7990 behind its pins: slave register cycles,
// bus master cycles with HOLD/HLDA, ALE or /AS, /DAS, /READY, the byte
// pins, wait states and the 25.6 us time-out, and TX/RX through TCLK
// and RCLK.
//
//     make check-am7990_bus
//
// The board here is C++: a CPU doing slave cycles, an arbiter answering
// /HOLD with /HLDA, and a memory that latches the address on ALE's
// falling edge (or /AS's rising edge), answers /DAS with /READY after a
// settable number of TCLK periods, and takes write data as /DAS rises
// (manual 1.8.5). Expectations are from the Am7990 Technical Manual's
// sections 1.3, 1.5, 1.7, 1.8.5 and 1.8.6, cited where used.
//
// TCLK is six core clocks (3 high, 3 low); RCLK the same, out of phase.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vam7990_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

static Vam7990_bus *top;
static int fails, checks;
static uint64_t clocks;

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

// ---- the board ----
static std::vector<uint16_t> mem(1 << 16);      // 128 KB of DAL words
static int wait_tclk = 0;                       // TCLK periods before /READY
static bool never_ready = false;
static int hlda_lat = 4;                        // clocks from /HOLD to /HLDA
static bool hlda_tied = false;                  // /HLDA wired to /HOLD
static bool other_busrq = false;                // another chip holds /BUSRQ low
static bool force_hlda = false;                 // /HLDA low without our request
static bool cpu_busy = false;
static int hold_cnt;

struct Cycle {
    uint32_t addr; bool rd; uint16_t data; int pin15, pin16; uint64_t t1, das_lo, das_hi;
    int tenure;
    int dalo_addr, dali_addr, dalo_data, dali_data, wait_ready;
};
static std::vector<Cycle> cyc;
static bool in_cyc;
static Cycle cc;
static int ale_prev = 0, das_prev = 1;
static bool acon_mode;                          // the board's latch is on /AS
static bool bcon_mode;                          // the board decodes BYTE and DAL00
static int tenure;                              // /HOLD periods so far
static int tclk_cnt;                            // TCLK periods since DAS fell
static bool mem_drive;
static uint16_t mem_val;
static int ready_n = 1;
static std::vector<int> burst_len;              // transfers per HOLD
static int cur_burst;
static bool hold_prev;
static bool cpu_drive;
static uint16_t cpu_val;
static bool contention;                         // DAL driven by two at once

// wire
static std::deque<uint8_t> rxq;
static bool rx_active;
static int rx_tail;
static std::vector<std::vector<uint8_t>> txbits;
static std::vector<uint8_t> curbits;
static bool tena_prev;
static int hb_left = -1, hb_on;

static void board_inputs() {
    bool hold = top->hold_pull || other_busrq;
    top->hold_n_in = hold ? 0 : 1;
    // DAL
    int drivers = (top->dal_oe ? 1 : 0) + (mem_drive ? 1 : 0) + (cpu_drive ? 1 : 0);
    if (drivers > 1) contention = true;
    top->dal_in = top->dal_oe ? top->dal_out : mem_drive ? mem_val : cpu_drive ? cpu_val : 0xffff;
    top->ready_n_in = ready_n && !top->ready_pull;
    top->clsn = hb_on > 0;
    top->rena = rx_active || tena_prev;
}

// The arbiter, once a clock: /HLDA after `hlda_lat` clocks of /HOLD
// unless the CPU has the bus; kept until /HOLD is let go.
static void arbiter() {
    bool hold = top->hold_pull;
    bool granted = top->hlda_n == 0;
    if (force_hlda) top->hlda_n = 0;
    else if (granted) { if (!hold) top->hlda_n = 1; hold_cnt = 0; }
    else if (hold && !cpu_busy) {
        if (hlda_tied || hold_cnt >= hlda_lat) { top->hlda_n = 0; hold_cnt = 0; }
        else hold_cnt++;
    } else { top->hlda_n = 1; hold_cnt = 0; }
}

static void board_after() {
    arbiter();
    // address latch: ALE falling (ACON=0) or /AS rising (ACON=1)
    int ale = top->ale_oe ? top->ale_out : -1;
    bool latch = acon_mode ? (ale_prev == 0 && ale == 1) : (ale_prev == 1 && ale == 0);
    latch = latch && top->dal_oe;
    ale_prev = ale;
    if (latch) {
        in_cyc = true;
        cc = Cycle{};
        cc.addr = (uint32_t)top->a_out << 16 | top->dal_out;
        cc.rd = top->read_out;
        cc.pin15 = top->pin15_out; cc.pin16 = top->pin16_out;
        cc.t1 = clocks; cc.tenure = tenure; cc.dalo_addr = !top->dalo_n_out; cc.dali_addr = !top->dali_n_out;
        cur_burst++;
    }
    int das = top->das_n_oe ? top->das_n_out : 1;
    if (in_cyc && das_prev == 1 && das == 0) { cc.das_lo = clocks; tclk_cnt = 0; }
    if (in_cyc && das == 0) {
        cc.dali_data |= !top->dali_n_out;
        cc.dalo_data |= !top->dalo_n_out;
        if (!never_ready && tclk_cnt >= wait_tclk) {
            if (ready_n) cc.wait_ready = tclk_cnt;
            ready_n = 0;
            if (cc.rd) { mem_drive = true; mem_val = mem[(cc.addr >> 1) & 0xffff]; }
        }
    }
    if (in_cyc && das_prev == 0 && das == 1) {
        cc.das_hi = clocks;
        if (!cc.rd) {
            uint16_t &w = mem[(cc.addr >> 1) & 0xffff];
            uint16_t d = top->dal_out;
            // the lanes the pins select (1.7 byte mask / BYTE + DAL00)
            bool lo, hi;
            if (bcon_mode) {            // BYTE low: word; high: DAL00 picks (BSWP=0)
                lo = !cc.pin15 || !(cc.addr & 1);
                hi = !cc.pin15 || (cc.addr & 1);
            } else { lo = cc.pin15 == 0; hi = cc.pin16 == 0; }
            if (lo) w = (w & 0xff00) | (d & 0x00ff);
            if (hi) w = (w & 0x00ff) | (d & 0xff00);
            cc.data = d;
        } else cc.data = mem_val;
        cyc.push_back(cc);
        in_cyc = false;
        ready_n = 1; mem_drive = false;
    }
    das_prev = das;
    bool hold = top->hold_pull;
    if (hold_prev && !hold) { burst_len.push_back(cur_burst); cur_burst = 0; tenure++; }
    hold_prev = hold;
}

static void wire_tclk_rise() {
    if (top->tena) curbits.push_back(top->tx);
    else if (tena_prev) { txbits.push_back(curbits); curbits.clear(); hb_left = 6; }
    tena_prev = top->tena;
    if (hb_left > 0) hb_left--;
    else if (hb_left == 0) { hb_on = 10; hb_left = -1; }
    else if (hb_on > 0) hb_on--;
    if (rx_active && rxq.empty()) { if (rx_tail > 0) rx_tail--; else rx_active = false; }
}

static void clk1() {
    int ph = clocks % 6;
    top->tclk = ph < 3;
    int rph = (clocks + 2) % 6;
    bool rrise = rph == 0;
    if (rrise && rx_active && !rxq.empty()) { top->rx = rxq.front(); rxq.pop_front(); }
    top->rclk = rph < 3;
    board_inputs();
    top->clk = 0; top->eval();
    board_inputs();
    top->eval();
    top->clk = 1; top->eval();
    board_inputs();
    top->eval();
    board_after();
    if (ph == 0) {
        wire_tclk_rise();
        if (in_cyc && top->das_n_oe && !top->das_n_out) tclk_cnt++;
    }
    clocks++;
}
static void run_tclk(int n) { for (int i = 0; i < 6 * n; i++) clk1(); }

// ---- the CPU's slave cycle (manual 1.3, Am79C90 figures 3 and 4) ----
static bool rd_drove_early, wr_drove, rd_drove_late;
static int ready_wait;
static uint16_t slave(int adr, bool read, uint16_t v) {
    // the bus must be free of the LANCE: hold the arbiter, wait for /HLDA high
    cpu_busy = true;
    for (int i = 0; i < 20000 && top->hlda_n == 0; i++) clk1();
    top->cs_n = 0; top->adr = adr; top->read_in = read;
    cpu_drive = !read; cpu_val = v;
    clk1(); clk1();
    if (read && top->dal_oe) rd_drove_early = true;
    top->das_n_in = 0;
    uint16_t r = 0;
    int n = 0;
    while (!top->ready_pull && n < 200) { clk1(); n++; }
    ready_wait = n;
    for (int i = 0; i < 3; i++) clk1();
    if (read) r = top->dal_oe ? top->dal_out : 0xdead;
    else if (top->dal_oe) wr_drove = true;
    top->das_n_in = 1;
    clk1();
    if (read && top->dal_oe) rd_drove_late = true;
    n = 0;
    while (top->ready_pull && n < 200) { clk1(); n++; }
    top->cs_n = 1; cpu_drive = false;
    clk1(); clk1();
    cpu_busy = false;
    return r;
}
static void wcsr(int n, uint16_t v) { slave(1, false, n); slave(0, false, v); }
static uint16_t rcsr(int n) { slave(1, false, n); return slave(0, true, 0); }

enum { INIT = 1, STRT = 2, STOP = 4, TDMD = 8, TXON = 0x10, RXON = 0x20, INEA = 0x40,
       INTR = 0x80, IDON = 0x100, TINT = 0x200, RINT = 0x400, MERR = 0x800 };
enum { OWN = 0x8000, STP = 0x200, ENP = 0x100 };

static const uint32_t IB = 0x100, TRING = 0x200, RRING = 0x300, TBUF = 0x1000, RBUF = 0x4000;
static const uint8_t MYADDR[6] = {0x08, 0x00, 0x2b, 0x12, 0x34, 0x56};
static uint16_t &w16(uint32_t a) { return mem[(a >> 1) & 0xffff]; }
static void putb(uint32_t a, uint8_t v) {       // BSWP=0 layout: even byte on DAL7..0
    uint16_t &w = w16(a);
    w = (a & 1) ? (uint16_t)((w & 0x00ff) | v << 8) : (uint16_t)((w & 0xff00) | v);
}
static uint8_t getb(uint32_t a) { return (a & 1) ? w16(a) >> 8 : w16(a) & 0xff; }

static void build_ib(uint16_t mode) {
    std::fill(mem.begin(), mem.end(), 0);
    w16(IB) = mode;
    for (int i = 0; i < 3; i++) w16(IB + 2 + 2 * i) = MYADDR[2 * i] | MYADDR[2 * i + 1] << 8;
    w16(IB + 16) = RRING; w16(IB + 18) = (1 << 13);
    w16(IB + 20) = TRING; w16(IB + 22) = (1 << 13);
    for (int i = 0; i < 2; i++) {
        w16(RRING + 8 * i) = RBUF + 0x400 * i; w16(RRING + 8 * i + 2) = OWN;
        w16(RRING + 8 * i + 4) = 0xf000 | ((-256) & 0xfff);
    }
}
static void hw_reset() {
    top->reset_n = 0;
    run_tclk(4);
    top->reset_n = 1;
    run_tclk(2);
}
static bool start(uint16_t mode, uint16_t csr3 = 0) {
    build_ib(mode);
    wcsr(0, STOP);
    wcsr(1, IB); wcsr(2, 0); wcsr(3, csr3);
    cyc.clear();
    wcsr(0, INIT);
    bool idon = false;
    for (int i = 0; i < 400 && !idon; i++) { run_tclk(5); idon = rcsr(0) & IDON; }
    slave(0, false, IDON | INEA | STRT);
    return idon;
}
static void reset_board() {
    cyc.clear(); burst_len.clear(); cur_burst = 0; txbits.clear(); curbits.clear();
    rxq.clear(); rx_active = false; wait_tclk = 0; never_ready = false; hlda_tied = false;
    other_busrq = false; force_hlda = false; contention = false; in_cyc = false;
    ready_n = 1; mem_drive = false;
}

static uint32_t crc32_raw(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++)
            c = ((c ^ (p[i] >> b)) & 1) ? (c >> 1) ^ 0xedb88320u : c >> 1;
    return c;
}

// ---------------------------------------------------------------------

static void test_slave() {
    printf("slave cycles (manual 1.3, 1.7)\n");
    reset_board();
    top->cs_n = 1; top->das_n_in = 1; top->adr = 0; top->read_in = 1;
    top->reset_n = 0;
    run_tclk(3);
    ck("during /RESET no three-state output is driven (Am79C90 RESET)",
       !top->dal_oe && !top->a_oe && !top->read_oe && !top->das_n_oe && !top->ale_oe &&
       !top->dalx_oe && !top->pin15_oe && !top->pin16_oe && !top->hold_pull);
    top->reset_n = 1;
    run_tclk(2);
    rd_drove_early = wr_drove = rd_drove_late = false;
    ckv("CSR0 reads 0004 after /RESET", rcsr(0), 0x0004);
    ck("/READY answered /DAS", ready_wait < 200);
    ck("/READY let go after /DAS rose", !top->ready_pull);
    slave(1, false, 3);
    ckv("RAP reads back through ADR=1", slave(1, true, 0), 3);
    slave(0, false, 0x0005);
    ckv("CSR3 through RDP", slave(0, true, 0), 0x0005);
    ck("DAL not driven before /DAS on a read", !rd_drove_early);
    ck("DAL never driven on a slave write", !wr_drove);
    ck("DAL let go as /DAS rises (the end of the data portion)", !rd_drove_late);
    // not selected: no /READY, no DAL
    top->cs_n = 1; top->read_in = 1; top->das_n_in = 0;
    run_tclk(4);
    ck("without /CS: no /READY and no DAL", !top->ready_pull && !top->dal_oe);
    top->das_n_in = 1;
    run_tclk(2);
    ck("no contention on DAL", !contention);
}

static void test_master_read() {
    printf("master read cycles: initialization (manual 1.5, 1.8.5)\n");
    reset_board();
    hw_reset();
    build_ib(0);
    // the block in the second 64 KB, so A16 is used: IADR = 0x010100
    for (int i = 0; i < 12; i++) w16(0x10000 + IB + 2 * i) = w16(IB + 2 * i);
    for (int i = 0; i < 12; i++) w16(IB + 2 * i) = 0x5555;
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 1);
    cyc.clear();
    hlda_lat = 30;
    // count clocks with /HOLD pulled but no /HLDA, and check nothing is driven
    slave(1, false, 0);
    slave(0, false, INIT);
    bool drove = false, held = false;
    for (int i = 0; i < 30; i++) {
        clk1();
        if (top->hold_pull) held = true;
        if (top->hold_pull && top->hlda_n && (top->dal_oe || top->a_oe || top->das_n_oe)) drove = true;
    }
    ck("/HOLD pulled to read the initialization block", held);
    ck("nothing driven before /HLDA", !drove);
    run_tclk(400);
    hlda_lat = 4;
    ckv("12 word reads", cyc.size(), 12);
    bool addr = true, rd = true, bm = true, dalo = true, dali = true;
    for (size_t i = 0; i < cyc.size(); i++) {
        if (cyc[i].addr != 0x10000 + IB + 2 * i) addr = false;
        if (!cyc[i].rd) rd = false;
        if (cyc[i].pin15 != 0 || cyc[i].pin16 != 0) bm = false;
        if (!cyc[i].dalo_addr || cyc[i].dali_addr) dalo = false;
        if (!cyc[i].dali_data || cyc[i].dalo_data) dali = false;
    }
    ck("addresses IADR, IADR+2, ... (A23..16 and DAL) latched on ALE's fall", addr);
    ck("READ high (data into the chip)", rd);
    ck("/BM0 /BM1 both low: whole word (1.7)", bm);
    ck("/DALO low with the address, /DALI high then", dalo);
    ck("/DALI low in the data portion, /DALO high", dali);
    ckv("IDON", rcsr(0) & IDON, IDON);
    bool single = burst_len.size() >= 12;
    for (size_t i = 0; single && i < 12; i++) if (burst_len[i] != 1) single = false;
    ck("the initialization block is read in single-word transfers, one per /HOLD (1.8.6)",
       single);
    ck("no contention on DAL", !contention);
}

static void test_waits_timeout() {
    printf("wait states and the 25.6 us time-out (manual 1.5, 1.9.2 MERR)\n");
    reset_board();
    hw_reset();
    build_ib(0);
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 0);
    wait_tclk = 5;
    cyc.clear();
    wcsr(0, INIT);
    run_tclk(600);
    ckv("IDON with slow memory", rcsr(0) & IDON, IDON);
    wait_tclk = 0;
    // never ready: MERR after 25.6 us = 256 TCLK from the address
    reset_board();
    hw_reset();
    build_ib(0);
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 0);
    never_ready = true;
    wcsr(0, INIT);
    uint64_t t0 = clocks;
    while (!top->hold_pull && clocks - t0 < 600) clk1();
    while (!top->a_oe && clocks - t0 < 600) clk1();
    t0 = clocks;
    bool merr = false;
    uint64_t t1 = 0;
    for (int i = 0; i < 400 * 6 && !merr; i++) {
        clk1();
        if (!top->a_oe && !t1) t1 = clocks;
        if (top->intr_pull) merr = true;
    }
    long tc = (long)(t1 - t0) / 6;
    ck("the bus is let go 25.6 us (256 TCLK) after the address", tc >= 255 && tc <= 259);
    never_ready = false;
    run_tclk(20);
    uint16_t c0 = rcsr(0);
    ckv("MERR set, no IDON", c0 & (MERR | IDON), MERR);
}

static void test_acon_bcon() {
    printf("ACON, BCON: /AS, BYTE, /BUSAKO, /BUSRQ (manual 1.7, 1.9.2 CSR3)\n");
    reset_board();
    hw_reset();
    build_ib(0);
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 0); wcsr(3, 2);       // ACON
    acon_mode = true;
    // with ACON=1 the address strobe is /AS: low in T1 only
    int as_low = 0, as_high = 0;
    wcsr(0, INIT);
    bool seen_t1 = false;
    uint32_t a_at_rise = 0xffffffff;
    int prev = 1;
    for (int i = 0; i < 6 * 200; i++) {
        clk1();
        if (top->ale_oe) {
            if (top->ale_out == 0) { as_low++; seen_t1 = true; }
            else as_high++;
            if (prev == 0 && top->ale_out == 1 && a_at_rise == 0xffffffff)
                a_at_rise = top->a_out << 16 | (top->dal_oe ? top->dal_out : 0xffff);
            prev = top->ale_out;
        }
    }
    ck("ACON=1: /AS pulses low", seen_t1 && as_high > as_low);
    ckv("ACON=1: the address is on DAL as /AS rises", a_at_rise, IB);
    ckv("ACON=1: the initialization completes", rcsr(0) & IDON, IDON);
    acon_mode = false;
    // BCON=1, a byte read at an odd address: BYTE high, DAL00 = 1 (1.7)
    reset_board();
    hw_reset();
    build_ib(0);
    w16(TRING) = TBUF + 1; w16(TRING + 2) = OWN | STP | ENP;
    w16(TRING + 4) = 0xf000 | ((-64) & 0xfff);
    for (int i = 0; i < 64; i++) putb(TBUF + 1 + i, i == 0 ? 0x02 : i);
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 0); wcsr(3, 1);       // BCON
    bcon_mode = true;
    cyc.clear();
    wcsr(0, INIT);
    for (int i = 0; i < 200; i++) run_tclk(5);
    slave(0, false, IDON | INEA | STRT | TDMD);
    run_tclk(1500);
    const Cycle *odd = nullptr, *word = nullptr;
    for (auto &c : cyc) {
        if (c.addr == TBUF + 1 && !odd) odd = &c;
        if (c.addr == TBUF + 2 && !word) word = &c;
    }
    ck("BCON=1: the odd byte is read with BYTE high and DAL00 = 1",
       odd && odd->pin15 == 1 && (odd->addr & 1));
    ck("BCON=1: a word with BYTE low", word && word->pin15 == 0);
    ckv("the frame went out", txbits.size(), 1);
    // /BUSAKO: /HLDA arriving while the chip does not want the bus
    run_tclk(50);
    force_hlda = true;
    run_tclk(3);
    ck("BCON=1: /BUSAKO low for a grant it did not ask for", top->pin16_oe && !top->pin16_out);
    force_hlda = false;
    run_tclk(3);
    ck("... and high again after", top->pin16_out);
    // /BUSRQ only from a high pin: another chip holding it low keeps us off
    other_busrq = true;
    w16(TRING + 8) = TBUF; w16(TRING + 10) = OWN | STP | ENP;
    w16(TRING + 12) = 0xf000 | ((-64) & 0xfff);
    cyc.clear();
    slave(0, false, INEA | TDMD);
    run_tclk(100);
    ck("BCON=1: no /BUSRQ while another chip holds it", !top->hold_pull);
    ckv("... and no cycles", cyc.size(), 0);
    other_busrq = false;
    run_tclk(1500);
    ck("after it lets go, the chip asks and transmits", txbits.size() == 2);
    ckv("BCON=1 status writes: TMD1 returned", w16(TRING + 10), STP | ENP);
    bcon_mode = false;
}

static void test_write_burst() {
    printf("master write cycles, bursts, BCON=0 byte mask (1.7, 1.8.6)\n");
    reset_board();
    hw_reset();
    start(0);
    // a frame on RX through RCLK
    std::vector<uint8_t> f(96);
    for (int i = 0; i < 96; i++) f[i] = (uint8_t)(i * 13 + 1);
    memcpy(f.data(), MYADDR, 6);
    uint32_t c = ~crc32_raw(f.data(), f.size());
    for (int i = 0; i < 4; i++) f.push_back((c >> (8 * i)) & 0xff);
    for (int i = 0; i < 62; i++) rxq.push_back((i & 1) ? 0 : 1);
    rxq.push_back(1); rxq.push_back(1);
    for (uint8_t b : f) for (int k = 0; k < 8; k++) rxq.push_back((b >> k) & 1);
    rx_active = true; rx_tail = 1;
    cyc.clear(); burst_len.clear(); cur_burst = 0;
    run_tclk(64 + 800 + 600);
    bool same = true;
    for (int i = 0; i < 100; i++) if (getb(RBUF + i) != f[i]) same = false;
    ck("a frame received through RX/RCLK is written to the buffer", same);
    ckv("RMD1: OWN clear, STP ENP", w16(RRING + 2), STP | ENP);
    ckv("RMD3: MCNT 100", w16(RRING + 6), 100);
    int writes = 0, dalo_all = 1, dali_none = 1;
    for (auto &cy : cyc) if (!cy.rd && cy.addr >= RBUF && cy.addr < RBUF + 100) {
        writes++;
        if (!cy.dalo_addr || !cy.dalo_data) dalo_all = 0;
        if (cy.dali_data) dali_none = 0;
    }
    ckv("50 word writes", writes, 50);
    ck("writes: /DALO low for address and data (1.7 DALO)", dalo_all);
    ck("writes: /DALI stays high (1.7 DALI)", dali_none);
    int maxb = 0, big = 0;
    for (int b : burst_len) { if (b > maxb) maxb = b; if (b == 8) big++; }
    ckv("no more than eight transfers per /HOLD (1.8.6)", maxb, 8);
    ck("data moves in bursts of eight", big >= 3);
    // a transfer is 600 ns (6 TCLK) with no wait states (1.5): inside a
    // burst one address strobe every 36 core clocks
    bool six = true;
    int pairs = 0;
    for (size_t i = 1; i < cyc.size(); i++)
        if (!cyc[i].rd && !cyc[i - 1].rd && cyc[i].tenure == cyc[i - 1].tenure &&
            cyc[i].addr > RBUF && cyc[i].addr < RBUF + 100) {
            pairs++;
            if (cyc[i].t1 - cyc[i - 1].t1 != 36) six = false;
        }
    ck("burst transfers are 600 ns apart", six && pairs > 20);
    ck("no contention on DAL", !contention);
    // an odd receive buffer: the first byte written with /BM1 low only
    // (upper byte, DAL15..8: an odd address with BSWP=0, table 1-2)
    reset_board();
    hw_reset();
    build_ib(0);
    w16(RRING) = RBUF + 1;
    wcsr(0, STOP); wcsr(1, IB); wcsr(2, 0);
    wcsr(0, INIT);
    for (int i = 0; i < 100; i++) run_tclk(5);
    slave(0, false, IDON | INEA | STRT);
    run_tclk(50);
    for (int i = 0; i < 62; i++) rxq.push_back((i & 1) ? 0 : 1);
    rxq.push_back(1); rxq.push_back(1);
    for (uint8_t b : f) for (int k = 0; k < 8; k++) rxq.push_back((b >> k) & 1);
    rx_active = true; rx_tail = 1;
    cyc.clear();
    run_tclk(64 + 800 + 600);
    const Cycle *first = nullptr;
    for (auto &cy : cyc) if (!cy.rd && cy.addr == RBUF + 1) { first = &cy; break; }
    ck("odd buffer: a byte write at the odd address", first != nullptr);
    if (first) {
        ckv("... /BM0 high (lower byte not selected)", first->pin15, 1);
        ckv("... /BM1 low (upper byte)", first->pin16, 0);
    }
    same = true;
    for (int i = 0; i < 100; i++) if (getb(RBUF + 1 + i) != f[i]) same = false;
    ck("... and the frame lands at the odd address", same && getb(RBUF) == 0);
    // five wait states: each transfer 100 ns longer per wait (1.5)
    reset_board();
    hw_reset();
    start(0);
    run_tclk(20);
    wait_tclk = 5;
    for (int i = 0; i < 62; i++) rxq.push_back((i & 1) ? 0 : 1);
    rxq.push_back(1); rxq.push_back(1);
    for (uint8_t b : f) for (int k = 0; k < 8; k++) rxq.push_back((b >> k) & 1);
    rx_active = true; rx_tail = 1;
    cyc.clear();
    run_tclk(64 + 800 + 1500);
    wait_tclk = 0;
    bool eleven = true;
    pairs = 0;
    for (size_t i = 1; i < cyc.size(); i++)
        if (!cyc[i].rd && !cyc[i - 1].rd && cyc[i].tenure == cyc[i - 1].tenure &&
            cyc[i].addr > RBUF && cyc[i].addr < RBUF + 100) {
            pairs++;
            long d = (long)(cyc[i].t1 - cyc[i - 1].t1);
            if (d < 11 * 6 - 3 || d > 11 * 6 + 3) eleven = false;
        }
    ck("with /READY 5 TCLK after /DAS, transfers are 1.1 us apart", eleven && pairs > 20);
    ckv("... and the frame still arrives", w16(RRING + 2), STP | ENP);
}

static void test_tx_pins() {
    printf("transmit through TCLK, with /HLDA tied to /HOLD (manual 1.5)\n");
    reset_board();
    hw_reset();
    hlda_tied = true;
    start(0);
    std::vector<uint8_t> f(64);
    for (int i = 0; i < 64; i++) f[i] = (uint8_t)(i * 5 + 3);
    f[0] = 0x02;
    for (int i = 0; i < 64; i++) putb(TBUF + i, f[i]);
    w16(TRING) = TBUF; w16(TRING + 4) = 0xf000 | ((-64) & 0xfff); w16(TRING + 2) = OWN | STP | ENP;
    slave(0, false, INEA | TDMD);
    run_tclk(1500);
    ckv("one frame on TX", txbits.size(), 1);
    if (!txbits.empty()) {
        auto &b = txbits[0];
        bool pre = b.size() >= 64;
        for (int i = 0; pre && i < 62; i++) if (b[i] != ((i & 1) ? 0 : 1)) pre = false;
        ck("preamble and sync on TX at TCLK", pre && b[62] && b[63]);
        std::vector<uint8_t> by;
        for (size_t i = 64; i + 8 <= b.size(); i += 8) {
            uint8_t v = 0;
            for (int k = 0; k < 8; k++) v |= b[i + k] << k;
            by.push_back(v);
        }
        ck("the 64 bytes and a good FCS",
           by.size() == 68 && !memcmp(by.data(), f.data(), 64) &&
           crc32_raw(by.data(), by.size()) == 0xdebb20e3u);
    }
    ckv("TMD1 returned", w16(TRING + 2), STP | ENP);
    ck("/INTR pulled for TINT", top->intr_pull);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vam7990_bus;
    top->seed = 0xace1;
    top->cs_n = 1; top->das_n_in = 1; top->hlda_n = 1; top->ready_n_in = 1;
    test_slave();
    test_master_read();
    test_waits_timeout();
    test_acon_bcon();
    test_write_burst();
    test_tx_pins();
    printf("tb_am7990_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails != 0;
}
