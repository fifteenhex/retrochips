// tb_ncr53c710_bus.cpp - the 53C710 behind its Bus Mode 1 host bus:
// slave cycles driven on the pins the way a 68030 does, and the chip's own
// master cycles answered by a C++ arbiter and memory.
//
//     make check-ncr53c710_bus
//
// Expectations from the NCR 53C710/53C710-1 Electrical Specifications
// Manual (June 1992): the slave read and write sequences (pp. 7, 10:
// CS/ validated on a rising BCLK, three wait states, SLACK/, released
// with AS/), host bus arbitration (p. 13: BR/, then BG/ with BGACK/ high,
// then BGACK/ and MASTER/ and BR/ released), the master read and write
// sequences (pp. 18, 24); and from the data manual: register lanes
// (p. 2-6), bus retry (p. 2-9), EA (p. 2-10), the fairness delay (p. 4-32),
// SCRIPTS encodings (chapter 5).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vncr53c710_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vncr53c710_bus *top;
static int fails, checks;
static uint64_t ncyc, nbclk;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, uint64_t got, uint64_t want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %llx want %llx\n", w, (unsigned long long)got,
                  (unsigned long long)want); fails++; }
}

// ---- the board: arbiter and memory on the chip's master cycles -----------

static std::vector<uint8_t> mem(1 << 16);
static bool grant_ok = true;          // the arbiter grants the bus
static int berr_mode = 0;             // 0 none, 1 BERR/ alone, 2 BERR/+HALT/ once
static int retries;
struct Cyc { uint32_t a; int siz; bool rd; bool fetch; uint64_t bclk; bool ds; };
static std::vector<Cyc> cycles;
static uint64_t last_release_bclk, first_br_after, min_gap = ~0ull;
static bool was_master;

static uint32_t peek32(uint32_t a) {                     // big-endian memory
    return (mem[a] << 24) | (mem[a + 1] << 16) | (mem[a + 2] << 8) | mem[a + 3];
}
static void poke32(uint32_t a, uint32_t v) {
    mem[a] = v >> 24; mem[a + 1] = v >> 16; mem[a + 2] = v >> 8; mem[a + 3] = v;
}

// CPU side of a slave cycle in progress (0 = none)
static int cpu_phase;
static bool cpu_sterm;

// bus pin state the board drives (the chip's own drive is merged in)
static int m_wait;                    // BCLKs into the chip's cycle
static void board_bclk_edge() {
    // arbiter: BG/ while BR/ is asserted, until the chip takes BGACK/
    if (!top->br_n && grant_ok && !top->bgack_oe) top->bg_n = 0;
    if (top->bgack_oe) top->bg_n = 1;
    if (!top->master_n) was_master = true;
    if (was_master && top->master_n) { was_master = false; last_release_bclk = nbclk; first_br_after = 0; }
    if (!first_br_after && !top->br_n && last_release_bclk) {
        first_br_after = nbclk;
        if (nbclk - last_release_bclk < min_gap) min_gap = nbclk - last_release_bclk;
    }
    // memory: answer the chip's AS/ after two BCLK
    if (top->ctl_oe && !top->as_n_out) {
        if (m_wait == 0) {
            cycles.push_back({uint32_t(top->a_out), top->siz_out, bool(top->rw_out),
                              !top->fetch_n, nbclk, false});
        }
        m_wait++;
        if (!top->ds_n_out) cycles.back().ds = true;
        if (m_wait == 2) {
            if (berr_mode == 1) { top->berr_n_in = 0; }
            else if (berr_mode == 2 && retries == 0) { top->berr_n_in = 0; top->halt_n_in = 0; retries++; }
            else {
                uint32_t a = top->a_out & 0xfffc;
                if (top->rw_out) top->d_in = peek32(a);
                else poke32(a, top->d_oe ? uint32_t(top->d_out) : 0xFFFFFFFFu);  // undriven: pulled up
                top->sterm_n_in = 0;
            }
        }
    } else {
        m_wait = 0;
        if (!cpu_sterm) top->sterm_n_in = 1;
        top->berr_n_in = 1; top->halt_n_in = 1;
    }
}

static int BCLK_HALF = 4;
static void clk1() {
    // BCLK and SCLK: a square wave, BCLK_HALF core clocks per half
    bool b = (ncyc / BCLK_HALF) & 1;
    bool rising = b && !top->bclk;
    top->bclk = b;
    top->sclk = b;
    if (rising) { nbclk++; board_bclk_edge(); }
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    ncyc++;
}
static void run_bclk(int n) { uint64_t t = nbclk + n; while (nbclk < t) clk1(); }
template <typename F> static bool run_until(F f, int max) {
    for (int i = 0; i < max; i++) { if (f()) return true; clk1(); }
    return f();
}

// a 68030-style slave cycle: address, size, R/W, AS/ and CS/; the chip's
// SLACK/; STERM/ from the board for one BCLK; AS/ released
static int slack_wait;               // BCLK edges from AS/ to SLACK/
static uint32_t slave(bool rd, uint32_t a, int siz, uint32_t d = 0) {
    top->a_in = a; top->siz_in = siz; top->rw_in = rd; top->d_in = d;
    run_bclk(1);
    top->as_n_in = 0; top->cs_n = 0;
    uint64_t t0 = nbclk;
    run_until([] { return !top->slack_n; }, 400);
    slack_wait = int(nbclk - t0);
    uint32_t v = top->d_out;
    bool oe = top->d_oe;
    cpu_sterm = true; top->sterm_n_in = 0;
    run_bclk(1);
    cpu_sterm = false; top->sterm_n_in = 1;
    top->as_n_in = 1; top->cs_n = 1;
    run_bclk(1);
    if (rd && !oe) return 0xDEAD0000;
    return v;
}
static uint32_t rd32(int le) { return slave(true, le, 0); }
static void wr32(int le, uint32_t v) { slave(false, le, 0, v); }
// big endian: a byte register is at its little-endian address XOR 3
// (p. 2-6), on the lane of that address: A1..A0 = 00 is D31..24
static uint8_t rd8(int le) {
    int be = le ^ 3;
    uint32_t v = slave(true, be, 1);
    return (v >> (8 * (3 - (be & 3)))) & 0xff;
}
static void wr8(int le, uint8_t v) {
    int be = le ^ 3;
    slave(false, be, 1, uint32_t(v) << (8 * (3 - (be & 3))));
}

enum { SCNTL0 = 0x00, DSTAT = 0x0C, ISTAT = 0x21, DSP = 0x2C, DSPS = 0x30,
       SCRATCH = 0x34, DCNTL = 0x3B, DIEN = 0x39 };

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vncr53c710_bus;
    top->big_lit = 1; top->bs = 1;
    top->as_n_in = 1; top->cs_n = 1; top->rw_in = 1; top->sterm_n_in = 1;
    top->berr_n_in = 1; top->halt_n_in = 1; top->bg_n = 1; top->bgack_n_in = 1;
    top->boff_n = 1; top->dp_in = 0xf;
    top->db_n = 0xff; top->dbp_n = 1; top->bsy_n = 1; top->sel_n = 1; top->atn_n = 1;
    top->req_n = 1; top->ack_n = 1; top->cd_n = 1; top->io_n = 1; top->msg_n = 1; top->rst_n = 1;
    top->reset_n = 0; run_bclk(4); top->reset_n = 1; run_bclk(2);

    printf("slave cycles (electrical manual pp. 7, 10)\n");
    ckv("SCNTL0 read as a longword: reset value C0 on lane 0 (p. 4-4)", rd32(SCNTL0) & 0xff, 0xC0);
    ckv("three wait states: SLACK/ on the fourth BCLK edge after AS/", slack_wait, 4);
    wr32(SCRATCH, 0x11223344);
    ckv("longword write and read back", rd32(SCRATCH), 0x11223344);
    ckv("big endian byte read: SCRATCH0 at BE 37h", rd8(SCRATCH), 0x44);
    wr8(SCRATCH + 3, 0xAB);
    ckv("big endian byte write: SCRATCH3 at BE 34h, lane D31-24", rd32(SCRATCH), 0xAB223344);
    ck("data released after the cycle", !top->d_oe);
    ck("SLACK/ released after the cycle", top->slack_n);
    // EA: STERM/ driven with SLACK/ (data manual p. 2-10)
    wr8(DCNTL, 0x20);
    top->a_in = SCRATCH; top->siz_in = 0; top->rw_in = 1;
    run_bclk(1); top->as_n_in = 0; top->cs_n = 0;
    run_until([] { return !top->slack_n; }, 400);
    ck("EA: the chip drives STERM/ low with SLACK/", top->sterm_oe && !top->sterm_n_out);
    top->as_n_in = 1; top->cs_n = 1; run_bclk(2);
    ck("EA: STERM/ released with AS/", !top->sterm_oe);
    wr8(DCNTL, 0x00);
    ck("CBACK/ not driven when idle", !top->cback_oe);

    printf("master cycles: no bus without BG/ (p. 13)\n");
    poke32(0x1000, 0x98080000); poke32(0x1004, 0x00005AA5);
    grant_ok = false;
    cycles.clear();
    wr32(DSP, 0x1000);
    bool took = false;
    for (int i = 0; i < 400; i++) { clk1(); if (!top->master_n || top->ctl_oe) took = true; }
    ck("BR/ asserted and held", !top->br_n);
    ck("no MASTER/, no AS/ while BG/ is withheld", !took && cycles.empty());
    grant_ok = true;
    run_until([] { return !top->irq_n; }, 4000);
    ck("granted: the fetch runs", cycles.size() == 2);
    rd8(DSTAT);

    printf("master cycles: arbitration and an instruction fetch (pp. 13, 18)\n");
    // INT 0x5AA5 at 0x1000 (data manual figure 5-4)
    poke32(0x1000, 0x98080000); poke32(0x1004, 0x00005AA5);
    wr8(DIEN, 0x04);
    cycles.clear();
    bool br_seen = false, master_seen = false, bgack_with_master = true, as_without_bgack = false;
    wr32(DSP, 0x1000);
    for (int i = 0; i < 4000 && top->irq_n; i++) {
        clk1();
        if (!top->br_n) br_seen = true;
        if (!top->master_n) { master_seen = true; if (!top->bgack_oe) bgack_with_master = false; }
        if (top->ctl_oe && !top->as_n_out && !top->bgack_oe) as_without_bgack = true;
    }
    ck("BR/ asserted for the fetch", br_seen);
    ck("MASTER/ asserted when the bus was granted", master_seen);
    ck("BGACK/ driven while master", bgack_with_master);
    ck("no AS/ without bus ownership", !as_without_bgack);
    ckv("two longword fetches", cycles.size(), 2);
    ck("at DSP and DSP+4, SIZ 00, reads", cycles.size() == 2 && cycles[0].a == 0x1000 &&
       cycles[1].a == 0x1004 && cycles[0].siz == 0 && cycles[0].rd);
    ck("FETCH/ asserted during the instruction fetch (table 3-1)", cycles.size() == 2 && cycles[0].fetch);
    ck("DS/ asserted in each read cycle (p. 18)", cycles.size() == 2 && cycles[0].ds && cycles[1].ds);
    ck("IRQ/ for the INT", !top->irq_n);
    ckv("DSPS: the vector", rd32(DSPS), 0x5AA5);
    ckv("DSTAT: SIR", rd8(DSTAT) & 0x7f, 0x04);
    ck("IRQ/ released", top->irq_n);
    ck("fairness: BR/ not again within 5 BCLK of MASTER/ released (p. 4-32)",
       min_gap >= 5 && min_gap != ~0ull);
    ck("bus released: MASTER/ high, BGACK/ not driven", top->master_n && !top->bgack_oe && top->br_n);

    printf("master cycles: a write (memory move, p. 24)\n");
    // MOVE MEMORY 4, 0x2000, 0x2100; INT 1
    poke32(0x1100, 0xC0000004); poke32(0x1104, 0x2000); poke32(0x1108, 0x2100);
    poke32(0x110C, 0x98080000); poke32(0x1110, 1);
    poke32(0x2000, 0xCAFEF00D); poke32(0x2100, 0);
    cycles.clear();
    wr32(DSP, 0x1100);
    run_until([] { return !top->irq_n; }, 8000);
    ckv("memory moved through the bus", peek32(0x2100), 0xCAFEF00D);
    bool wr_seen = false;
    for (auto &c : cycles) if (!c.rd && c.a == 0x2100) wr_seen = true;
    ck("a write cycle at the destination", wr_seen);
    bool wr_ds = false;
    for (auto &c : cycles) if (!c.rd && c.a == 0x2100 && c.ds) wr_ds = true;
    ck("with DS/ (p. 24)", wr_ds);
    rd8(DSTAT);

    printf("BERR/: bus fault; BERR/ with HALT/: retry (data manual p. 2-9, p. 4-14)\n");
    berr_mode = 2; retries = 0;
    cycles.clear();
    wr32(DSP, 0x1000);
    run_until([] { return !top->irq_n; }, 8000);
    ck("a retried cycle runs again at the same address",
       cycles.size() >= 3 && cycles[0].a == 0x1000 && cycles[1].a == 0x1000);
    ckv("and the SCRIPT completes: INT", rd32(DSPS), 0x5AA5);
    rd8(DSTAT);
    berr_mode = 1;
    wr8(DIEN, 0x24);
    wr32(DSP, 0x1000);
    run_until([] { return !top->irq_n; }, 8000);
    ckv("BERR/ alone: DSTAT BF", rd8(DSTAT) & 0x7f, 0x20);
    berr_mode = 0;

    printf("tb_ncr53c710_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
