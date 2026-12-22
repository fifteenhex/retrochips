// tb_i82596_bus.cpp - the 82596CA's bus cycle (i82596_bus.sv), at its pins.
//
//     make check-i82596_bus
//
// A memory that answers the chip's own bus: HLDA after HOLD, an i486
// style single transfer per ADS (A31-2, BE3-0, W/R), wait states, RDY or
// BRDY, BOFF and AHOLD, data parity both ways. The core behind it is
// tb_i82596's business; this bench checks the protocol the pins follow
// while the chip initialises, runs a command list and updates a
// statistical counter, against the 82596CA data sheet's pin descriptions
// (1996 Networking databook pp. 1-66 to 1-69; the same text as 82596DX
// 290219-006 pp. 10-13).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi82596_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <functional>
#include <unordered_map>
#include <vector>

static Vi82596_bus *top;
static int fails, checks;
static uint64_t cyc;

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

static const int CK = 6;          // model clocks per CLK
static const int TXP = 30;        // model clocks per TxC/RxC

static std::unordered_map<uint32_t, uint8_t> mem;
static uint8_t rd8(uint32_t a) { auto i = mem.find(a); return i == mem.end() ? 0 : i->second; }
static void wr8(uint32_t a, uint8_t v) { mem[a] = v; }
static uint16_t rd16(uint32_t a) { return rd8(a) | rd8(a + 1) << 8; }
static void wr16(uint32_t a, uint16_t v) { wr8(a, v); wr8(a + 1, v >> 8); }
static void wr32(uint32_t a, uint32_t v) { wr16(a, v); wr16(a + 2, v >> 16); }
static uint32_t rd32(uint32_t a) { return rd16(a) | (uint32_t)rd16(a + 2) << 16; }

// ---- the board ---------------------------------------------------------
static int waits = 1;             // wait states per transfer
static bool use_brdy = false;
static bool bad_parity = false;   // drive the wrong DP on reads
static int boff_at = -1;          // assert BOFF on this transfer's T2 (count)
static int hlda_delay = 2;        // CLKs from HOLD to HLDA
static bool hlda_force_low = false;

// what the pins did, CLK by CLK
struct Xfer { uint32_t a; int be; bool w; bool lock; uint32_t d; int dp; int clks; bool boffed; };
static std::vector<Xfer> xfers;
static int n_ads, n_ads_no_hlda, n_ads_float, n_blast_bad, n_parity_bad_w, n_pchk, n_pchk_wrong;
static int n_float_bad, n_d_on_read, n_hold_drops;
static bool hlda_drop_mid = false;   // withdraw HLDA once, after a transfer
static bool hold_prev;
static bool lock_prev = true;
static int n_lock_release;              // LOCK going high
static bool ahold_mid = false;          // raise AHOLD in a transfer's data phase
static int ahold_state, n_a_while_ahold;
static bool in_xfer;
static Xfer cur;
static int wait_left, hold_clks, xfer_no;
static bool pchk_expect;
static uint64_t lock_low_clks;

static int par(uint32_t d) {
    int p = 0;
    for (int i = 0; i < 4; i++) p |= __builtin_parity((d >> (8 * i)) & 0xff) << i;
    return p;
}

// one CLK rising edge of the board, after the chip's outputs settled
static void clk_rise() {
    // HLDA follows HOLD
    if (top->HOLD) { if (hold_clks < 100000) hold_clks++; } else hold_clks = 0;
    if (hold_prev && !top->HOLD) n_hold_drops++;
    if (!lock_prev && top->lock_n) n_lock_release++;
    lock_prev = top->lock_n;
    // AHOLD in the middle of a transfer: from the next CLK the address floats
    if (ahold_state == 2 && top->a_oe) n_a_while_ahold++;
    if (ahold_state == 1) ahold_state = 2;
    hold_prev = top->HOLD;
    if (hlda_drop_mid && xfer_no >= 4 && !in_xfer) { hlda_force_low = true; hlda_drop_mid = false; }
    top->HLDA = !hlda_force_low && top->HOLD && hold_clks > hlda_delay;
    bool driving = top->ctl_oe;
    if (!top->HLDA && !top->HOLD && (driving || top->a_oe || top->d_oe)) n_float_bad++;
    if (!top->lock_n && driving) lock_low_clks++;
    // PCHK: one CLK after a read's data, low if the parity was wrong
    if (pchk_expect) {
        n_pchk++;
        if (top->PCHK_n != !bad_parity) n_pchk_wrong++;
        pchk_expect = false;
    } else if (!top->PCHK_n) n_pchk_wrong++;
    top->RDY_n = 1; top->BRDY_n = 1; top->BOFF_n = 1;
    if (driving && !top->ads_n) {
        n_ads++;
        if (!top->HLDA) n_ads_no_hlda++;
        if (!top->a_oe) n_ads_float++;
        in_xfer = true;
        cur = Xfer{(uint32_t)top->a << 2, (~top->be_n) & 15, (bool)top->w_r, !top->lock_n, 0, 0, 0, false};
        wait_left = waits;
        xfer_no++;
        return;
    }
    if (!in_xfer) return;
    cur.clks++;
    if (!cur.w && top->d_oe) n_d_on_read++;
    if (ahold_mid && ahold_state == 0) { top->AHOLD = 1; ahold_state = 1; }
    if (top->blast_n) n_blast_bad++;     // single transfers: BLAST low in T2
    if (boff_at == xfer_no) {
        top->BOFF_n = 0;
        boff_at = -1;
        cur.boffed = true;
        xfers.push_back(cur);
        in_xfer = false;
        return;
    }
    if (wait_left > 0) { wait_left--; return; }
    // the data phase ends at the next rising edge with RDY or BRDY low
    if (use_brdy) top->BRDY_n = 0; else top->RDY_n = 0;
    if (cur.w) {
        if (!top->d_oe) n_float_bad++;
        cur.d = top->d_out; cur.dp = top->dp_out;
        if (top->dp_out != par(top->d_out)) n_parity_bad_w++;
        for (int k = 0; k < 4; k++)
            if (cur.be >> k & 1) wr8(cur.a + k, top->d_out >> (8 * k));
    } else {
        uint32_t d = rd32(cur.a);
        top->d_in = d;
        top->dp_in = par(d) ^ (bad_parity ? 1 : 0);
        cur.d = d;
        pchk_expect = true;
    }
    xfers.push_back(cur);
    in_xfer = false;
}

// serial pins: a received frame with a bad FCS, to make a counter update
static std::vector<int> rxbits;
static size_t rxpos;
static bool rx_on;

static void step() {
    int ph = cyc % CK;
    top->CLK = ph < CK / 2;
    int sp = cyc % TXP;
    top->TxC = sp < TXP / 2;
    top->RxC = sp < TXP / 2;
    if (sp == 0) {
        if (rx_on && rxpos < rxbits.size()) top->RxD = rxbits[rxpos++];
        else if (rx_on) { rx_on = false; top->RxD = 1; }
    }
    top->CRS_n = !rx_on;
    top->eval();
    if (ph == 0) clk_rise();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    cyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) step(); }
static bool run_until(std::function<bool()> f, int max) {
    for (int i = 0; i < max; i++) { if (f()) return true; step(); }
    return f();
}
static void clks(int n) { run(n * CK); }

// a PORT access: the even word (D15-0, little endian) on the first
// strobe, the odd word (D31-16) on the second (p. 27); the other half of
// the bus carries something else each time
static void port(uint32_t v) {
    uint32_t d[2] = {0xA5A50000u | (v & 0xffff), (v & 0xffff0000u) | 0x5A5A};
    for (int i = 0; i < 2; i++) {
        top->d_in = d[i];
        top->PORT_n = 0; clks(3);
        top->PORT_n = 1; clks(3);
    }
}
static void ca() { top->CA = 1; clks(2); top->CA = 0; clks(2); }

static const uint32_t SCP = 0x1000, ISCP = 0x1100, SCB = 0x1200, CBL = 0x2000;

static void build() {
    mem.clear();
    wr16(SCP + 2, 0x44);              // SYSBUS: linear, LOCK enabled (fig. 15)
    wr32(SCP + 8, ISCP);
    wr16(ISCP, 1);
    wr32(ISCP + 4, SCB);
    for (int i = 0; i < 3; i++) {
        wr16(CBL + 16 * i, 0);
        wr16(CBL + 16 * i + 2, i == 2 ? 0xA000 : 0);   // NOPs, the last EL|I
        wr32(CBL + 16 * i + 4, CBL + 16 * (i + 1));
    }
}
static void reset() {
    top->RESET = 1; clks(10);
    top->RESET = 0; clks(6);
}
static void clear_log() {
    xfers.clear();
    n_ads = n_ads_no_hlda = n_ads_float = n_blast_bad = n_parity_bad_w = 0;
    n_pchk = n_pchk_wrong = n_float_bad = n_d_on_read = n_hold_drops = 0;
    lock_low_clks = 0; xfer_no = 0; n_lock_release = 0;
}
static bool initialise() {
    build();
    reset();
    port(SCP | 2);
    ca();
    return run_until([] { return rd16(ISCP) == 0 && rd16(SCB) == 0xA000; }, 200000);
}

static void test_init() {
    printf("initialisation over the pins\n");
    top->LE_BE_n = 1;
    reset();
    ck("after RESET: HOLD low (p. 1-68)", !top->HOLD);
    ck("... the bus floated", !top->ctl_oe && !top->a_oe && !top->d_oe);
    clear_log();
    ck("PORT, CA: initialised", initialise());
    ckv("SCB status C X and CNA", rd16(SCB), 0xA000);
    ck("transfers happened", n_ads >= 5);
    ckv("every ADS with HLDA", n_ads_no_hlda, 0);
    ckv("every ADS with the address driven", n_ads_float, 0);
    ckv("BLAST low in every data phase", n_blast_bad, 0);
    ckv("writes carry even parity on DP3-0 (p. 1-66)", n_parity_bad_w, 0);
    ckv("nothing driven without the bus", n_float_bad, 0);
    ckv("D31-0 not driven during a read's data phase", n_d_on_read, 0);
    ckv("no PCHK on good parity", n_pchk_wrong, 0);
    ck("PCHK checked after each read", n_pchk > 0);
    // the reads the data sheet's initialisation implies: SCP, ISCP, SCB
    bool scp = false, iscp = false, busy = false;
    for (auto &x : xfers) {
        if (!x.w && x.a == SCP) scp = true;
        if (!x.w && x.a == ISCP + 4) iscp = true;
        if (x.w && x.a == ISCP && x.be == 1) busy = true;
    }
    ck("read the SYSBUS dword", scp);
    ck("read the SCB address", iscp);
    ck("BUSY cleared by a one-byte write (BE0 alone)", busy);
    ck("HOLD dropped when the work is done", run_until([] { return !top->HOLD; }, 2000));
}

static void test_cycles() {
    printf("bus cycles\n");
    // a command list with RDY and three wait states
    waits = 3;
    clear_log();
    wr16(SCB + 2, 0x0100); wr32(SCB + 4, CBL); ca();
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    clks(40);
    ckv("NOP list with wait states: last block C OK", rd16(CBL + 32), 0xA000);
    bool all = true;
    for (auto &x : xfers) if (x.clks != waits + 1) all = false;
    ck("every transfer: T2 repeated for each wait state", all && !xfers.empty());
    // BRDY ends a transfer as RDY does (p. 1-67)
    use_brdy = true; waits = 0;
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    wr16(SCB + 2, 0x0100); ca();
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    ckv("BRDY: the list runs", rd16(CBL + 32), 0xA000);
    use_brdy = false;
    // BOFF: the transfer is abandoned and restarted with ADS (p. 1-67)
    clear_log();
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    wr16(SCB + 2, 0x0100); ca();
    boff_at = 3;
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    ckv("BOFF: the list still completes", rd16(CBL + 32), 0xA000);
    bool again = false;
    for (size_t i = 0; i + 1 < xfers.size(); i++)
        if (xfers[i].boffed && xfers[i + 1].a == xfers[i].a && xfers[i + 1].w == xfers[i].w &&
            xfers[i + 1].be == xfers[i].be && !xfers[i + 1].boffed) again = true;
    ck("... the backed-off transfer is run again, same address and byte enables", again);
    // parity error on a read: PCHK low for one CLK after the data (p. 1-66)
    clear_log();
    bad_parity = true;
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    wr16(SCB + 2, 0x0100); ca();
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    bad_parity = false;
    ck("bad read parity: PCHK low after each read", n_pchk > 0 && n_pchk_wrong == 0);
    // AHOLD: the address floats at once, no new cycle starts (p. 1-67)
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    clear_log();
    waits = 4;                                      // a data phase that lasts
    ahold_mid = true; ahold_state = 0; n_a_while_ahold = 0;
    wr16(SCB + 2, 0x0100); ca();
    run_until([] { return ahold_state == 2; }, 400000);
    clks(6);
    ck("AHOLD raised in a data phase", ahold_state == 2);
    ckv("... A31-2 floated from the next CLK", n_a_while_ahold, 0);
    ck("... the transfer under way still completes", !in_xfer);
    ahold_mid = false;
    waits = 0;
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    clear_log();
    wr16(SCB + 2, 0x0100); ca();
    clks(400);
    ckv("... no ADS while AHOLD is high", n_ads, 0);
    top->AHOLD = 0;
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    ckv("... the work goes on once it drops", rd16(CBL + 32), 0xA000);
    // HLDA withdrawn: HOLD released (p. 1-68)
    hlda_force_low = true;
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    clear_log();
    wr16(SCB + 2, 0x0100); ca();
    clks(400);
    ckv("no HLDA: no transfer", n_ads, 0);
    ck("... HOLD asked for", top->HOLD);
    hlda_force_low = false;
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    ckv("... granted: the work done", rd16(CBL + 32), 0xA000);
    // HLDA withdrawn while the bus is held: HOLD drops after the transfer
    // in progress (p. 1-68), and nothing starts without HLDA
    for (int i = 0; i < 3; i++) wr16(CBL + 16 * i, 0);
    clear_log();
    hlda_drop_mid = true;
    wr16(SCB + 2, 0x0100); ca();
    clks(200);
    ck("HLDA withdrawn mid-list: HOLD released", n_hold_drops >= 1);
    ckv("... no ADS without HLDA", n_ads_no_hlda, 0);
    hlda_force_low = false;
    run_until([] { return rd16(CBL + 32) == 0xA000; }, 400000);
    ckv("... granted again: the list completes", rd16(CBL + 32), 0xA000);
    waits = 1;
}

// a frame with a bad FCS: the CRC error counter's locked update
static void test_lock() {
    printf("locked counter update\n");
    wr16(SCB + 2, 0xf000); ca();
    clks(200);
    wr32(SCB + 12, 0);
    clear_log();
    rxbits.clear();
    for (int i = 0; i < 7; i++) for (int b = 0; b < 8; b++) rxbits.push_back((0x55 >> b) & 1);
    for (int b = 0; b < 8; b++) rxbits.push_back((0xD5 >> b) & 1);
    for (int i = 0; i < 6; i++) for (int b = 0; b < 8; b++) rxbits.push_back(1);   // broadcast
    for (int i = 0; i < 64; i++) for (int b = 0; b < 8; b++) rxbits.push_back((i * 37 >> b) & 1);
    rxpos = 0; rx_on = true;
    run_until([] { return !rx_on; }, 2000000);
    run_until([] { return rd32(SCB + 12) == 1; }, 200000);
    clks(50);
    ckv("CRCERRS incremented", rd32(SCB + 12), 1);
    int r = -1, w = -1;
    for (size_t i = 0; i < xfers.size(); i++) {
        if (xfers[i].a == SCB + 12 && !xfers[i].w) r = (int)i;
        if (xfers[i].a == SCB + 12 && xfers[i].w) w = (int)i;
    }
    ck("read then write of the counter", r >= 0 && w == r + 1);
    ckv("LOCK released once, after the write: held across both", n_lock_release, 1);
    if (r >= 0 && w == r + 1) {
        ck("LOCK low on both (p. 1-67: LOCK, p. 34)", xfers[r].lock && xfers[w].lock);
    }
    bool other = false;
    for (auto &x : xfers) if (x.lock && x.a != SCB + 12) other = true;
    ck("LOCK on nothing else", !other);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi82596_bus;
    top->PORT_n = 1; top->CA = 0; top->RDY_n = 1; top->BRDY_n = 1; top->BOFF_n = 1;
    top->AHOLD = 0; top->BS16_n = 1; top->BREQ = 0; top->HLDA = 0;
    top->RxD = 1; top->CRS_n = 1; top->CDT_n = 1; top->CTS_n = 0;
    test_init();
    test_cycles();
    test_lock();
    top->final();
    delete top;
    printf("\ntb_i82596_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
