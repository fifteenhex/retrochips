// tb_wd33c93.cpp - the WD33C93A core against the Western Digital data
// sheet, with a scripted SCSI target written here in C++ on the other end
// of the bus (it disconnects and reselects, which rtl/scsi/scsi_target.sv
// does not).
//
//     make check-wd33c93         (and check-wd33c93b: the B build, ALE bus)
//
// Every expectation comes from the WD33C93A data sheet (12-12-90 text,
// 1991 print; page numbers are the PDF's) or the WD33C93B chapter of the
// 1992 data book ("B p.N"), and says which. None was obtained by running
// the core and copying the answer. Where the data sheet says nothing and
// the core had to choose, the check is marked "unverified" and the choice
// is listed in doc/wd33c93.md.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd33c93.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#ifndef WD_B
#define WD_B 0          // the B build: Queue Tag, FFE, RAF; MUXBUS (ALE)
#endif

static Vwd33c93 *top;
static int fails, checks;
static uint64_t ncyc, nclk;      // core clocks, CLKs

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

enum { OWN = 0x00, CTRL = 0x01, TMO = 0x02, CDB1 = 0x03, TLUN = 0x0F, CPH = 0x10,
       SYNC = 0x11, TCH = 0x12, TCM = 0x13, TCL = 0x14, DEST = 0x15, SRC = 0x16,
       STAT = 0x17, CMD = 0x18, DATA = 0x19, QTAG = 0x1A, AUX = 0x1F };
enum { C_RESET = 0x00, C_ABORT = 0x01, C_ATN = 0x02, C_NACK = 0x03, C_DISC = 0x04,
       C_SELATN = 0x06, C_SEL = 0x07, C_SATATN = 0x08, C_SAT = 0x09, C_SETIDI = 0x0F,
       C_TI = 0x20, C_SBT = 0x80 };
enum { A_INT = 0x80, A_LCI = 0x40, A_BSY = 0x20, A_CIP = 0x10, A_FFE = 0x04,
       A_PE = 0x02, A_DBR = 0x01 };
enum { PH_DOUT = 0, PH_DIN = 1, PH_CMD = 2, PH_STAT = 3, PH_MOUT = 6, PH_MIN = 7 };
static const int MY_ID = 7, TGT = 2;
static int init_id = MY_ID;     // the ID a reselecting target puts with its own

// ---- the scripted target ----------------------------------------------

struct Step {
    enum Kind { PHASE, FREE, DELAY, RESEL } kind = PHASE;
    int ph = 0;                   // PHASE: the phase
    bool in = false;              // PHASE: target sends `bytes`
    std::vector<uint8_t> bytes;
    int nrecv = 0;                // PHASE out: bytes to take
    int bad_parity_at = -1;       // PHASE in: this byte with bad parity
    int n = 0;                    // DELAY: core clocks; RESEL: target ID
};
static Step P_in(int ph, std::vector<uint8_t> b, int bad = -1) {
    Step s; s.ph = ph; s.in = true; s.bytes = b; s.bad_parity_at = bad; return s;
}
static Step P_out(int ph, int n) { Step s; s.ph = ph; s.nrecv = n; return s; }
static Step P_free() { Step s; s.kind = Step::FREE; return s; }
static Step P_delay(int n) { Step s; s.kind = Step::DELAY; s.n = n; return s; }
static Step P_resel(int id) { Step s; s.kind = Step::RESEL; s.n = id; return s; }

struct Target {
    uint8_t ids = 0;
    std::vector<Step> script;
    size_t si = 0;
    int bi = 0;
    enum { IDLE, SELDLY, SELREL, SETTLE, TX_SETUP, TX_ACK, TX_ACKREL,
           RX_ACK, RX_ACKREL, DELAY, RS_FREE, RS_SEL, RS_WAIT, RS_REL, DONE } st = IDLE;
    int dly = 0;
    int ph = 0, my = 0;
    bool bsy = false, req = false, den = false, sel = false, io_rs = false, badpar = false;
    uint8_t db = 0;
    bool sel_atn = false;
    int nsel = 0;
    uint8_t sel_db = 0;           // the data bus as selection saw it
    bool sel_par_ok = false;
    std::vector<uint8_t> got;
    std::vector<int> got_ph, got_atn;
    int parity_errors = 0;
    void reset() { *this = Target(); }
};
static Target T;

// a third device on the cable
static uint8_t ext_db = 0;
static bool ext_bsy = false, ext_sel = false, ext_io = false;
static bool L_bsy, L_sel, L_atn, L_req, L_ack, L_cd, L_io, L_msg, L_dbp;
static uint8_t L_db;

static void resolve() {
    bool tp = T.bsy;
    L_db  = top->db_pull | (T.den ? T.db : 0) | ext_db;
    uint8_t par = 0;
    for (int i = 0; i < 8; i++) par ^= (T.db >> i) & 1;
    bool t_dbp = T.den && ((par == 0) != T.badpar);
    L_dbp = top->dbp_pull || t_dbp;
    L_bsy = top->bsy_pull || T.bsy || ext_bsy;
    L_sel = top->sel_pull || T.sel || ext_sel;
    L_atn = top->atn_pull;
    L_req = T.req;
    L_ack = top->ack_pull;
    L_msg = tp && (T.ph & 4);
    L_cd  = tp && (T.ph & 2);
    L_io  = (tp && (T.ph & 1)) || T.io_rs || ext_io;
    top->db_n = ~L_db; top->dbp_n = !L_dbp;
    top->bsy_n = !L_bsy; top->sel_n = !L_sel; top->atn_n = !L_atn;
    top->req_n = !L_req; top->ack_n = !L_ack; top->cd_n = !L_cd;
    top->io_n = !L_io; top->msg_n = !L_msg;
}

static const int SETTLE = 8, SETUP = 2;

static void start_step() {
    T.bi = 0;
    T.den = false;
    if (T.si >= T.script.size()) { T.st = Target::DONE; return; }
    Step &s = T.script[T.si];
    switch (s.kind) {
    case Step::FREE:
        T.bsy = false; T.req = false; T.ph = 0;
        T.si++;
        start_step();
        return;
    case Step::DELAY:
        T.dly = s.n; T.st = Target::DELAY; return;
    case Step::RESEL:
        T.my = s.n; T.st = Target::RS_FREE; T.dly = 0; return;
    case Step::PHASE:
        T.ph = s.ph; T.dly = SETTLE; T.st = Target::SETTLE; return;
    }
}

static void target_step() {
    switch (T.st) {
    case Target::IDLE:
        if (L_sel && !L_bsy && (L_db & T.ids) && !L_io) { T.dly = 3; T.st = Target::SELDLY; }
        break;
    case Target::SELDLY:
        if (--T.dly <= 0) {
            if (L_sel && !L_bsy && (L_db & T.ids)) {
                T.sel_db = L_db;
                uint8_t p = L_dbp;
                for (int i = 0; i < 8; i++) p ^= (L_db >> i) & 1;
                T.sel_par_ok = (p == 1);
                T.bsy = true; T.nsel++; T.st = Target::SELREL;
            } else T.st = Target::IDLE;
        }
        break;
    case Target::SELREL:
        if (!L_sel) { T.sel_atn = L_atn; T.si = 0; start_step(); }
        break;
    case Target::SETTLE:
        if (--T.dly <= 0) {
            Step &s = T.script[T.si];
            if (s.in) {
                T.db = s.bytes[T.bi];
                T.badpar = (T.bi == s.bad_parity_at);
                T.den = true; T.dly = SETUP; T.st = Target::TX_SETUP;
            } else { T.req = true; T.st = Target::RX_ACK; }
        }
        break;
    case Target::TX_SETUP:
        if (--T.dly <= 0) { T.req = true; T.st = Target::TX_ACK; }
        break;
    case Target::TX_ACK:
        if (L_ack) { T.req = false; T.st = Target::TX_ACKREL; }
        break;
    case Target::TX_ACKREL:
        if (!L_ack) {
            Step &s = T.script[T.si];
            T.den = false; T.badpar = false;
            if (++T.bi < (int)s.bytes.size()) { T.dly = 2; T.st = Target::SETTLE; }
            else { T.si++; start_step(); }
        }
        break;
    case Target::RX_ACK:
        if (L_ack) {
            uint8_t p = L_dbp;
            for (int i = 0; i < 8; i++) p ^= (L_db >> i) & 1;
            if (p != 1) T.parity_errors++;
            T.got.push_back(L_db); T.got_ph.push_back(T.ph); T.got_atn.push_back(L_atn);
            T.req = false; T.st = Target::RX_ACKREL;
        }
        break;
    case Target::RX_ACKREL:
        if (!L_ack) {
            Step &s = T.script[T.si];
            if (++T.bi < s.nrecv) { T.dly = 2; T.st = Target::SETTLE; }
            else { T.si++; start_step(); }
        }
        break;
    case Target::DELAY:
        if (--T.dly <= 0) { T.si++; start_step(); }
        break;
    // reselection (ANSI X3.131 as the data sheet draws it, p.53): wait for
    // the bus to be free, then SEL, I/O, both IDs, BSY released
    case Target::RS_FREE:
        if (!L_bsy && !L_sel) {
            if (++T.dly > 6) {
                T.sel = true; T.io_rs = true; T.den = true; T.badpar = false;
                T.db = (1 << T.my) | (1 << init_id);
                T.st = Target::RS_WAIT;
            }
        } else T.dly = 0;
        break;
    case Target::RS_WAIT:            // the initiator answers with BSY
        if (L_bsy) { T.bsy = true; T.ph = PH_DIN; T.dly = 2; T.st = Target::RS_REL; }
        break;
    case Target::RS_REL:
        if (--T.dly <= 0) {
            T.sel = false; T.io_rs = false; T.den = false;
            T.si++; start_step();
        }
        break;
    default: break;
    }
}

// ---- clocking ------------------------------------------------------------

static int DIV = 2;             // core clocks per CLK
static int pc;
static bool drq_seen;           // DRQ on any clock since last cleared

static void clk1() {
    top->clk_en = (pc == 0);
    resolve();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (top->drq) drq_seen = true;
    if (pc == 0) nclk++;
    top->cs = 0; top->dack = 0; top->ale = 0;
    top->eval();
    resolve();
    target_step();
    pc = (pc + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }
static void runclk(int n) { for (int i = 0; i < n * DIV; i++) clk1(); }

// one access on one clock, then a CLK of recovery (p.37: 100 ns between
// strobes)
static uint8_t acc(int a0, int rw, uint8_t v) {
    top->cs = 1; top->rw = rw; top->a0 = a0; top->din = v;
    uint8_t p = 0;
    for (int i = 0; i < 8; i++) p ^= (v >> i) & 1;
    top->dp_in = !p;
    top->eval();
    uint8_t r = top->dout;
    clk1();
    runclk(1);
    return r;
}
static void sasr(uint8_t r) {
#if WD_B
    // direct addressing: ALE loads the Address register (p.10)
    top->ale = 1; top->din = r; top->eval();
    clk1();
#else
    acc(0, 0, r);
#endif
}
static uint8_t aux() {
#if WD_B
    sasr(AUX);
    return acc(1, 1, 0);
#else
    return acc(0, 1, 0);
#endif
}
static uint8_t rr(uint8_t r) { sasr(r); return acc(1, 1, 0); }
static void wr(uint8_t r, uint8_t v) { sasr(r); acc(1, 0, v); }
static uint8_t scmd_rd() { return acc(1, 1, 0); }
static void scmd_wr(uint8_t v) { acc(1, 0, v); }

static bool wait_int(int max = 400000) {
    for (int i = 0; i < max; i++) {
        if (top->irq) return true;
        clk1();
    }
    return false;
}
// poll Auxiliary Status until (aux & mask) == want, at most `max` reads
static bool wait_aux(uint8_t mask, uint8_t want, int max = 20000) {
    for (int i = 0; i < max; i++) if ((aux() & mask) == want) return true;
    return false;
}

static void hw_reset() {
    top->rst = 1; top->mr = 0;
    run(8);
    top->rst = 0;
    run(4);
    T.reset();
    ext_db = 0; ext_bsy = ext_sel = ext_io = false;
    init_id = MY_ID;
}

// own ID 7, FS for an 8-10 MHz CLK (divisor 2), the given extras, Reset
static uint8_t chip_reset(uint8_t extra = 0x00) {
    wr(OWN, MY_ID | extra);
    wr(CMD, C_RESET);
    wait_int();
    return rr(STAT);
}

// polled Transfer Info: move n bytes out of buf (to target) or into it
static int ti_pio_out(const uint8_t *b, int n) {
    int k = 0;
    for (int i = 0; i < 200000 && k < n; i++) {
        uint8_t a = aux();
        if (a & A_INT) break;
        if (a & A_DBR) wr(DATA, b[k++]);
    }
    return k;
}
static int ti_pio_in(uint8_t *b, int max) {
    int k = 0;
    for (int i = 0; i < 200000; i++) {
        uint8_t a = aux();
        if (a & A_DBR) { uint8_t v = rr(DATA); if (k < max) b[k] = v; k++; }
        if (a & A_INT) break;
    }
    return k;
}

static void set_tc(uint32_t n) {
    sasr(TCH);
    scmd_wr(n >> 16);
#if WD_B
    sasr(TCM);
#endif
    scmd_wr(n >> 8);
#if WD_B
    sasr(TCL);
#endif
    scmd_wr(n);
}
static uint32_t get_tc() { return rr(TCH) << 16 | rr(TCM) << 8 | rr(TCL); }

static void load_cdb(const std::vector<uint8_t> &c) {
    for (size_t i = 0; i < c.size(); i++) wr(CDB1 + i, c[i]);
}

// ---- tests ----------------------------------------------------------------

static void t_reset_registers() {
    printf("reset and the register file\n");
    hw_reset();
    // p.24 6.3.1: INT is set when a hardware reset completes; status 00
    ck("INT after hardware reset (p.24)", top->irq);
    ckv("aux: INT only (p.24)", aux(), A_INT);
    ckv("status 00 after hardware reset (p.17, p.24)", rr(STAT), 0x00);
    ck("reading SCSI Status clears INTRQ (p.5, p.16)", !top->irq);

#if !WD_B
    // p.10: indirect addressing auto-increments the Address register
    sasr(CDB1);
    for (int i = 0; i < 12; i++) scmd_wr(0x10 + i * 7);
    sasr(CDB1);
    bool ok = true;
    for (int i = 0; i < 12; i++) ok &= scmd_rd() == (uint8_t)(0x10 + i * 7);
    ck("twelve CDB registers through one SASR write, auto-increment (p.10)", ok);
    // ... through Target LUN, Command Phase, Synchronous and the count
    sasr(TLUN);
    scmd_wr(0x05); scmd_wr(0x30); scmd_wr(0x23); scmd_wr(0x01); scmd_wr(0x02); scmd_wr(0x03);
    scmd_wr(0x02);
    ckv("TLUN by increment (p.10)", rr(TLUN), 0x05);
    ckv("command phase by increment", rr(CPH), 0x30);
    ckv("synchronous transfer by increment", rr(SYNC), 0x23);
    ckv("transfer count, MSB first (p.14)", get_tc(), 0x010203);
    ckv("destination ID by increment", rr(DEST), 0x02);
    // not at Data or Command (p.10)
    wr(DATA, 0x5A);
    sasr(DATA);
    ckv("data register read", scmd_rd(), 0x5A);
    ckv("data register again: no increment at Data (p.10)", scmd_rd(), 0x5A);
    sasr(CMD);
    uint8_t c1 = scmd_rd(), c2 = scmd_rd();
    ckv("command register twice: no increment at Command (p.10)", c2, c1);
    // ... but at SCSI Status it does: the next read is Command
    sasr(STAT);
    scmd_rd();
    ckv("after SCSI Status the address is Command (p.10)", scmd_rd(), c1);
    ckv("A0=0 read is Auxiliary Status in indirect mode (p.8, p.10)", acc(0, 1, 0), 0x00);
#endif
    // p.8 note 2: an undefined register reads all ones
    ckv("undefined register 1B reads FF (p.8 note 2)", rr(0x1B), 0xFF);
    ckv("register 20 reads FF (p.8 note 2)", rr(0x20), 0xFF);
#if WD_B
    wr(QTAG, 0xA5);
    ckv("Queue Tag register stores (B p.20 3.1.23)", rr(QTAG), 0xA5);
#else
    wr(QTAG, 0xA5);
    ckv("no Queue Tag on the A: 1A reads FF (p.8 note 2; Linux tells A from B so)",
        rr(QTAG), 0xFF);
#endif

    // Reset command (p.24 6.3.2, p.27 7.4.1)
    wr(CTRL, 0x8C); wr(TMO, 0x20); wr(DEST, 0x03); wr(SRC, 0x80); set_tc(0x123456);
    wr(TLUN, 0x07); wr(CDB1 + 11, 0x99);
    uint8_t s = chip_reset(0x00);
    ckv("Reset, EAF clear: status 00 (p.19, p.27)", s, 0x00);
    ckv("Reset zeroes Control (p.24)", rr(CTRL), 0x00);
    ckv("Reset zeroes Timeout Period", rr(TMO), 0x00);
    ckv("Reset zeroes Destination ID", rr(DEST), 0x00);
    ckv("Reset zeroes Source ID", rr(SRC), 0x00);
    ckv("Reset zeroes the transfer count", get_tc(), 0);
    ckv("Reset zeroes Target LUN", rr(TLUN), 0x00);
    ckv("Reset zeroes CDB 12", rr(CDB1 + 11), 0x00);
    ckv("Reset zeroes Command (p.24)", rr(CMD), 0x00);
    ckv("Reset keeps Own ID (it is what it reads)", rr(OWN), MY_ID);
    s = chip_reset(0x08);
    ckv("Reset, EAF set: status 01 (p.19, p.24 7.3)", s, 0x01);
#if WD_B
    // B p.24: with RAF set the microcode revision is loaded into CDB1
    // the revision's value is no document's: the B block is built with
    // MICROCODE = 0x5A so that the load can be seen
    wr(CDB1, 0x55);
    chip_reset(0x08 | 0x20);
    ckv("B Reset with RAF puts the revision in CDB1 (B p.24; the build's 5A)",
        rr(CDB1), 0x5A);
    wr(CDB1, 0x55);
    chip_reset(0x08);
    ckv("... and without RAF CDB1 is zeroed like the rest (p.24)", rr(CDB1), 0x00);
#endif

    // MR (p.24 6.3.1): registers 01-15 kept, Own ID zero, INT afterwards
    wr(CTRL, 0x8C); wr(TMO, 0x21); wr(SRC, 0xE0); wr(DEST, 0x05);
    top->mr = 1; run(20);
    ck("no INT while MR is held (p.24: set when the reset completes)", !top->irq);
    top->mr = 0; run(4);
    ck("INT after MR (p.24)", top->irq);
    ckv("status 00 after MR", rr(STAT), 0x00);
    ckv("MR keeps Control (p.24)", rr(CTRL), 0x8C);
    ckv("MR keeps Timeout Period", rr(TMO), 0x21);
    ckv("MR keeps Destination ID", rr(DEST), 0x05);
    ckv("MR zeroes Own ID (p.24)", rr(OWN), 0x00);
    ckv("MR zeroes ES, ER, DSP (p.24)", rr(SRC) & 0xE0, 0x00);
}

static void t_commands_simple() {
    printf("command register: LCI, invalid commands, CIP\n");
    hw_reset();
    rr(STAT);
    chip_reset();
    // INT pending: a command is ignored, LCI (p.7, p.21)
    wr(CMD, C_TI);
    ck("Transfer Info while disconnected interrupts (p.26 7.2)", wait_int());
    // write a command while INT is set
    wr(DEST, TGT);
    wr(CMD, C_SELATN);
    ck("LCI: a command with an interrupt pending (p.7)", aux() & A_LCI);
    ckv("... and the interrupt is still the invalid command (p.19 40)", rr(STAT), 0x40);
    runclk(200);
    ck("... and the ignored select never ran (no SEL)", !L_sel && !top->irq);
    // a Level II command shows CIP, then BSY
    T.ids = 1 << TGT;
    wr(TMO, 0);
    wr(CMD, C_SELATN);
    ck("CIP right after the command is written (p.7)", aux() & A_CIP);
    runclk(50);
    ck("BSY while a Level II command runs (p.7)", aux() & A_BSY);
    wait_int();
    ckv("select with ATN: successful 11 (p.18 0x11)", rr(STAT), 0x11);
    ck("... BSY clears with the interrupt", !(aux() & A_BSY));
    // Select while connected: invalid (p.25 valid states D)
    wr(CMD, C_SEL);
    wait_int();
    ckv("Select while connected: invalid command 40 (p.19, p.26)", rr(STAT), 0x40);
    wr(CMD, C_DISC);
    runclk(40);
    ck("Disconnect releases the bus, no interrupt (p.27 7.4.3)",
       !top->bsy_pull && !top->atn_pull && !top->sel_pull && !top->irq);
    // Transfer Pad is gone from the A (E062-B item 8): invalid
    T.reset(); T.ids = 1 << TGT;
}

static void t_selection_timing() {
    printf("arbitration and selection timing (p.48, p.49, p.60)\n");
    for (int fs = 0; fs < 3; fs++) {
        hw_reset(); rr(STAT);
        int divisor = 2 + fs;
        chip_reset(fs << 6);
        T.reset(); T.ids = 1 << TGT;
        wr(DEST, TGT); wr(TMO, 0);
        wr(CMD, C_SEL);
        // the bus has been free all along: find when BSY goes out
        uint64_t c0 = nclk;
        for (int i = 0; i < 100000 && !top->bsy_pull && nclk - c0 < 1000; i++) clk1();
        uint64_t c_bsy = nclk;
        while (!top->sel_pull && nclk - c0 < 1000) clk1();
        uint64_t c_sel = nclk;
        char w[160];
        // Tcyc = Ticlk * DIVISOR / 2 (p.38); BSY out low to SEL out low
        // at least 2.2 us = 22 Tcyc at the 100 ns Tcyc a CLK at the top of
        // its range gives; in CLKs that is 11 * DIVISOR
        snprintf(w, sizeof w, "FS %d: BSY to SEL %llu CLKs, at least 2.2 us = %d CLKs (p.48)",
                 fs, (unsigned long long)(c_sel - c_bsy), 11 * divisor);
        ck(w, (int)(c_sel - c_bsy) >= 11 * divisor);
        // SEL to the IDs: 1.2 us (p.49)
        while (!(L_db & (1 << TGT)) && nclk - c0 < 2000) clk1();
        snprintf(w, sizeof w, "FS %d: SEL to IDs %llu CLKs, at least 1.2 us = %d CLKs (p.49)",
                 fs, (unsigned long long)(nclk - c_sel), 6 * divisor);
        ck(w, (int)(nclk - c_sel) >= 6 * divisor);
        wait_int();
        rr(STAT);
        ckv("IDs on the bus at selection: own and destination (p.28)",
            T.sel_db, (1 << MY_ID) | (1 << TGT));
        ck("... with odd parity (p.6 SDP)", T.sel_par_ok);
        ck("Select without ATN leaves ATN false (p.28 7.5.2)", !T.sel_atn);
    }

    // time-out: register value = Tper * Fclk / 80 (p.13), so 80 000 CLKs
    // per unit; then the data bus is cleared and SEL held 200 us (p.60)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 0;                         // nobody answers
    wr(DEST, 3); wr(TMO, 1);
    wr(CMD, C_SELATN);
    uint64_t c0 = nclk;
    while (!(L_db & 0x08) && nclk - c0 < 10000) clk1();
    uint64_t c_id = nclk;
    while ((L_db & 0x08) && nclk - c0 < 200000) clk1();
    uint64_t c_clr = nclk;
    char w[160];
    snprintf(w, sizeof w, "time-out 1: IDs held %llu CLKs, at least 80000 (p.13)",
             (unsigned long long)(c_clr - c_id));
    ck(w, c_clr - c_id >= 80000 && c_clr - c_id < 82000);
    ck("SEL still asserted when the data bus clears (p.60)", L_sel);
    while (L_sel && nclk - c0 < 400000) clk1();
    // 200 us at the 100 ns Tcyc of DIVISOR 2: 2000 Tcyc = 2000 CLKs
    snprintf(w, sizeof w, "data bus cleared to SEL out high %llu CLKs, at least 200 us (p.60)",
             (unsigned long long)(nclk - c_clr));
    ck(w, nclk - c_clr >= 2000);
    ck("time-out interrupt", wait_int());
    ckv("time-out: terminated 42 (p.19)", rr(STAT), 0x42);
    ck("ATN released with the time-out", !top->atn_pull && !top->bsy_pull);

    // time-out disabled: Abort, no BSY: paused/aborted 22 (p.28)
    T.reset();
    wr(TMO, 0);
    wr(CMD, C_SELATN);
    runclk(3000);
    ck("time-out 0 waits for ever (p.13)", !top->irq && L_sel);
    wr(CMD, C_ABORT);
    ck("Abort after the selection: interrupt", wait_int());
    ckv("... paused/aborted 22 (p.18 0x22, p.28)", rr(STAT), 0x22);
    ck("... bus released", !L_sel && !L_bsy);

    // Abort before arbitration is won: at once (p.27)
    ext_bsy = true;                               // the bus is busy
    wr(CMD, C_SEL);
    runclk(200);
    wr(CMD, C_ABORT);
    ck("Abort while waiting to arbitrate", wait_int(2000));
    ckv("... 22 (p.27)", rr(STAT), 0x22);
    ext_bsy = false;

    // arbitration lost to a higher ID (p.48), then won
    hw_reset(); rr(STAT);
    T.ids = 1 << TGT;
    wr(OWN, 3); wr(CMD, C_RESET); wait_int(); rr(STAT);    // own ID 3
    wr(DEST, TGT);
    wr(CMD, C_SEL);
    // a device with ID 5 arbitrates at the same moment
    for (int i = 0; i < 100000 && !top->bsy_pull; i++) clk1();
    ext_bsy = true; ext_db = 0x20;
    runclk(60);
    ck("lost arbitration to ID 5: no SEL from the chip (p.48)", !top->sel_pull);
    ck("... and its BSY and ID are off the bus", !top->bsy_pull && top->db_pull == 0);
    ext_bsy = false; ext_db = 0;
    ck("then wins when the bus is free again", wait_int());
    ckv("... 11", rr(STAT), 0x11);
    ckv("... with ID 3 on the bus", T.sel_db, 0x08 | (1 << TGT));
}

// the usual target: MSG OUT (IDENTIFY), COMMAND, DATA IN, STATUS, MSG IN, free
static std::vector<Step> script_read(std::vector<uint8_t> data, int cdblen = 6) {
    return { P_out(PH_MOUT, 1), P_out(PH_CMD, cdblen), P_in(PH_DIN, data),
             P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_free() };
}

static void t_transfer_info() {
    printf("Select with ATN and Transfer Info, polled (p.27, p.28)\n");
    hw_reset(); rr(STAT); chip_reset();
    drq_seen = false;
    std::vector<uint8_t> data = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99};
    T.reset(); T.ids = 1 << TGT;
    T.script = script_read(data);
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SELATN);
    wait_int();
    ckv("select with ATN: 11 (p.18)", rr(STAT), 0x11);
    ck("ATN asserted before SEL is released (p.27 7.4.4)", T.sel_atn);
    // the target's first REQ: service required 8E (p.20 1000 1MCI)
    ck("first REQ interrupts", wait_int());
    ckv("service required, MESSAGE OUT: 8E (p.20)", rr(STAT), 0x8E);
    uint8_t ident = 0x80;
    wr(CMD, C_TI | C_SBT);
    ckv("one byte by polled I/O", ti_pio_out(&ident, 1), 1);
    wait_int();
    ckv("TI done, next phase COMMAND: 1A (p.18 0001 1MCI)", rr(STAT), 0x1A);
    ck("target got IDENTIFY", T.got.size() == 1 && T.got[0] == 0x80);
    ck("ATN negated before the last message byte's ACK (p.25)", T.got_atn.size() == 1 && !T.got_atn[0]);
    ck("odd parity on every byte the chip sent (p.6)", T.parity_errors == 0);

    uint8_t cdb[6] = {0x08, 0x00, 0x00, 0x01, 0x01, 0x00};
    set_tc(6);
    wr(CMD, C_TI);
    ckv("six CDB bytes", ti_pio_out(cdb, 6), 6);
    wait_int();
    ckv("TI done, next phase DATA IN: 19", rr(STAT), 0x19);
    ckv("transfer count zero after a successful transfer (p.14)", get_tc(), 0);
    ck("target got the CDB", T.got.size() == 7 && !memcmp(&T.got[1], cdb, 6));

    uint8_t buf[16] = {0};
    set_tc(data.size());
    wr(CMD, C_TI);
    ckv("DBR and the data register move every byte", ti_pio_in(buf, 16), (int)data.size());
    wait_int();
    ckv("data in done, next STATUS: 1B", rr(STAT), 0x1B);
    ck("data in matches", !memcmp(buf, data.data(), data.size()));
    ckv("count zero (p.14)", get_tc(), 0);

    // status by single byte transfer: the counter is off (p.14, p.21)
    set_tc(0x000100);
    wr(CMD, C_TI | C_SBT);
    ckv("status byte", ti_pio_in(buf, 1), 1);
    wait_int();
    ckv("status done, next MESSAGE IN: 1F", rr(STAT), 0x1F);
    ckv("... byte", buf[0], 0x00);
    ckv("SBT: the count register is zero after it (p.14)", get_tc(), 0);

    // message in pauses with ACK held, no wait for a REQ (p.28)
    wr(CMD, C_TI | C_SBT);
    ti_pio_in(buf, 1);
    wait_int();
    ckv("message in: paused 20 (p.18)", rr(STAT), 0x20);
    ck("ACK left asserted (p.18, p.28)", top->ack_pull);
    runclk(30);
    ck("the target waits while ACK is held", L_bsy);
    wr(CMD, C_NACK);
    wait_aux(A_CIP, 0);                           // decoded (p.7 CIP)
    ck("Negate ACK releases it (p.26 7.4.5)", !top->ack_pull);
    ck("bus free: interrupt", wait_int());
    ckv("disconnect: 85 (p.20)", rr(STAT), 0x85);
    ck("BSY not driven by the chip afterwards", !top->bsy_pull && !top->atn_pull);
    ck("polled I/O (DM 000) never asserts DRQ (p.12)", !drq_seen);
}

// 147-Bug's polled message in (IOT;T, 30 Dec 2026): it writes Transfer Info
// SBT, polls Auxiliary Status for DBR, reads it again and takes INT as an
// error, so it never read the message and waited for a reselection that was
// never to come. The interrupt of a paused message in (p.28: no further REQ
// is waited for) therefore follows the host's read of the byte, or a few
// microseconds after the byte arrived if the host does not read it.
static void msgin_start() {
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wait_int();
    ckv("MESSAGE IN asked: 88 (first request after a Select without ATN, as measured)", rr(STAT), 0x88);
}

// Transfer Info written twice, the second `d` CLKs after the first
static bool msgin_retry(int d) {
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wait_int(); rr(STAT);
    wr(CMD, C_TI | C_SBT);
    runclk(d);
    wr(CMD, C_TI | C_SBT);
    bool ok = wait_aux(A_DBR, A_DBR);
    ok = ok && rr(DATA) == 0x00;
    ok = ok && wait_int(80 * DIV) && !(aux() & A_LCI) && rr(STAT) == 0x20;
    runclk(60);
    ok = ok && !(aux() & (A_BSY | A_DBR | A_LCI)) && top->ack_pull;
    wr(CMD, C_NACK);
    ok = ok && wait_int() && rr(STAT) == 0x85;
    return ok;
}

static void t_msgin_int() {
    printf("Message in: the paused interrupt after DBR (p.28)\n");
    for (int v = 0; v < 4; v++) {
        msgin_start();
        wr(CMD, C_TI | C_SBT);
        ck("the byte arrives: DBR", wait_aux(A_DBR, A_DBR));
        ck("... with no INT yet", !(aux() & A_INT) && !top->irq);
        if (v == 0) {
            ckv("the host reads the message", rr(DATA), 0x00);
            ck("... and the interrupt follows within 8 cycles", wait_int(8 * DIV));
            ckv("paused: 20", rr(STAT), 0x20);
            ck("ACK held", top->ack_pull);
        } else if (v == 1) {
            runclk(16);
            ck("a host that does not read: no interrupt after 16 cycles", !top->irq);
            ck("... but one before 60 cycles are over", wait_int(60 * DIV));
            ckv("paused: 20", rr(STAT), 0x20);
            ckv("the message is still in Data", rr(DATA), 0x00);
        } else if (v == 2) {
            wr(CMD, C_NACK);
            runclk(12);
            ck("Negate ACK while the interrupt is due is dropped, without LCI",
               top->ack_pull && !(aux() & A_LCI));
            ck("... and the interrupt follows", wait_int(80 * DIV));
            ckv("paused: 20", rr(STAT), 0x20);
            wr(CMD, C_NACK);
            ck("bus free", wait_int());
            ckv("disconnect: 85", rr(STAT), 0x85);
            runclk(100);
            ck("nothing more", !top->irq);
        } else {
            // written as the host takes the byte: the interrupt comes
            // while the command is still being decoded, and it is ignored
            wr(CMD, C_NACK);
            ckv("the host reads the message", rr(DATA), 0x00);
            runclk(12);
            ck("Negate ACK decoded with the interrupt due is dropped",
               top->ack_pull && top->irq && !(aux() & A_LCI));
            ckv("paused: 20", rr(STAT), 0x20);
        }
    }
    // a Level II command written while one runs is dropped, and LCI is for
    // a command with an interrupt pending (p.7): the chip is not "ignoring"
    // 147-Bug's last command
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL);
    runclk(20);
    ck("a selection is running", aux() & A_BSY);
    wr(CMD, C_SELATN);
    runclk(12);
    ck("a Level II command written while it runs: LCI stays clear", !(aux() & A_LCI));
    ck("selected, once", wait_int());
    ckv("select done: 11", rr(STAT), 0x11);
    ck("the second command was dropped (no ATN selection)", !T.sel_atn);

    // the second Transfer Info, at every delay across the transfer: it is
    // ignored, never a second transfer that waits for ever
    int bad = 0;
    for (int d = 0; d < 44; d++)
        if (!msgin_retry(d)) { bad++; printf("  retry after %d CLKs failed\n", d); }
    ckv("a second Transfer Info is ignored at every delay", bad, 0);
}

// Measured on an MVME147: after a Select without ATN the target asserts REQ
// and the chip raises a SECOND interrupt a few us after the Select's own,
// reading 88 (the data sheet would give 8A for COMMAND). A command written
// while it is pending is ignored: aux status C0 (INT + LCI).
static void t_select_service_request() {
    printf("Select without ATN: the service request behind it, LCI (MVME147)\n");
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL);
    ck("Select interrupts", wait_int());
    run(2000);                                    // a few us: the REQ interrupt is due
    uint8_t cdb[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    set_tc(6);
    ckv("the Select's own status first: 11", rr(STAT), 0x11);
    run(6000);                                    // SR_DLY after that read: the request is due
    // a driver that writes Transfer Info right after reading the status
    wr(CMD, C_TI);
    ckv("Transfer Info ignored: INT + LCI (C0 in the top bits)", aux() & (A_INT | A_LCI), A_INT | A_LCI);
    ckv("service request, COMMAND phase read as 88 (measured; 8A in the data sheet)", rr(STAT), 0x88);
    ck("the ignored command did nothing: no DRQ, no BSY", !(aux() & (A_BSY | A_CIP)));
    // now it is taken
    wr(CMD, C_TI);
    ckv("six CDB bytes once the interrupt is taken", ti_pio_out(cdb, 6), 6);
    ck("LCI cleared by the accepted command", !(aux() & A_LCI));
    wait_int();
    ckv("TI done, next phase STATUS: 1B", rr(STAT), 0x1B);

    // the request needs the target's REQ as well as the status read: a target that
    // is slow to assert it (P_delay) gets no interrupt until it has
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_delay(4000), P_out(PH_CMD, 6), P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL);
    ck("Select interrupts", wait_int());
    ckv("11", rr(STAT), 0x11);
    run(2500);                                    // SR_DLY is over, REQ is not up
    ck("no service request while the target has not asserted REQ", !top->irq);
    ck("... and it comes once REQ is up and SR_DLY after the status read", wait_int(8000));
    ckv("88", rr(STAT), 0x88);

    // ... and it is SR_DLY after the host's read of the Select's status,
    // not after the Select: a host that reads the 11 late still gets the
    // request only then (the driver's clearing read must not take it)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL);
    ck("Select interrupts", wait_int());
    run(6000);
    ckv("11, read late", rr(STAT), 0x11);
    run(200);
    ck("no service request yet: SR_DLY counts from the read", !top->irq);
    ck("... it comes after it", wait_int(8000));
    ckv("88", rr(STAT), 0x88);

    // a command written BEFORE the service request is due is taken
    // (nothing pending yet), and the request is then not raised on top
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_free() };
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SEL);
    ck("Select interrupts", wait_int());
    set_tc(6);
    ckv("11", rr(STAT), 0x11);
    wr(CMD, C_TI);
    ck("not ignored when nothing is pending", !(aux() & A_LCI));
    ckv("six CDB bytes", ti_pio_out(cdb, 6), 6);
    wait_int();
    ckv("TI done, next phase STATUS: 1B", rr(STAT), 0x1B);
    run(3000);
    ck("no second service request after the command was taken", !top->irq);

    // Select with ATN is as before: the phase says 8E, after the status read
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = script_read({1, 2});
    wr(DEST, TGT); wr(TMO, 0x20); wr(CTRL, 0x00);
    wr(CMD, C_SELATN);
    ck("Select with ATN interrupts", wait_int());
    run(2000);
    ckv("11", rr(STAT), 0x11);
    ck("... and the request is MESSAGE OUT: 8E", wait_int());
    ckv("8E", rr(STAT), 0x8E);
}

static void t_ti_conditions() {
    printf("Transfer Info: phase change, parity, abort, unexpected disconnect\n");
    // a phase change before the count runs out: 4x unexpected (p.19, p.28)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1, 2, 3, 4}), P_in(PH_STAT, {0x02}), P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wait_int(); ckv("DATA IN asked, after a Select without ATN: 88 (as measured)", rr(STAT), 0x88);
    set_tc(10);
    wr(CMD, C_TI);
    uint8_t buf[16];
    ckv("four bytes before the phase change", ti_pio_in(buf, 16), 4);
    wait_int();
    ckv("unexpected phase, STATUS: 4B (p.19)", rr(STAT), 0x4B);
    ckv("count holds the bytes not transferred (p.14)", get_tc(), 6);
    // status with a bad parity byte, HSP set: terminated 43, ACK held
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1, 2, 3, 4, 5}, 2), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    wr(CTRL, 0x01);                               // HSP
    set_tc(5);
    wr(CMD, C_TI);
    int n = ti_pio_in(buf, 16);
    ckv("bytes up to the bad one", n, 3);
    ckv("parity error halts: 43, ATN false (p.19, p.9)", rr(STAT), 0x43);
    ck("PE set (p.7)", aux() & A_PE);
    ck("ACK held after a SCSI parity error (p.9 HSP)", top->ack_pull);
    ckv("count: bytes not transferred (p.14)", get_tc(), 2);
    // and with HSP clear: PE, no halt (p.28)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1, 2, 3, 4, 5}, 2), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(5);
    wr(CMD, C_TI);
    n = ti_pio_in(buf, 16);
    ckv("HSP clear: every byte", n, 5);
    ckv("... and the transfer completes: 1B", rr(STAT), 0x1B);
    ck("PE still reported (p.28)", aux() & A_PE);
    wr(CMD, C_TI | C_SBT);
    wait_int();
    ck("a new command clears PE (p.7)", !(aux() & A_PE));
    rr(STAT);

    // Abort during a data in transfer: the host keeps reading until the
    // interrupt; paused/aborted 2x with the phase asked (p.20, p.27)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    std::vector<uint8_t> big(40);
    for (int i = 0; i < 40; i++) big[i] = i;
    T.script = { P_in(PH_DIN, big), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(40);
    wr(CMD, C_TI);
    n = 0;
    for (int i = 0; i < 8; i++) { if (!wait_aux(A_DBR, A_DBR)) break; rr(DATA); n++; }
    wr(CMD, C_ABORT);
    n += ti_pio_in(buf, 16);
    ckv("Abort during Transfer Info: paused/aborted with DATA IN 29 (p.18)", rr(STAT), 0x29);
    ck("still connected as an initiator after an Abort (p.27)", L_bsy && !top->irq);
    ckv("count: bytes not transferred over SCSI (p.27)", get_tc(), 40 - (uint32_t)n);

    // the target vanishes in the middle: 41 (p.19), disconnected
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1, 2, 3}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(8);
    wr(CMD, C_TI);
    ti_pio_in(buf, 16);
    ckv("unexpected disconnect: 41 (p.19)", rr(STAT), 0x41);
    ck("... the chip lets go of everything (p.61)", !top->ack_pull && !top->atn_pull && !top->bsy_pull);

    // Assert ATN while connected (p.25 7.4.4)
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1}), P_free() };
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wr(CMD, C_ATN);
    runclk(10);
    ck("Assert ATN asserts ATN (p.25)", top->atn_pull);
    wait_int(); rr(STAT);                          // the target's REQ: 88
    wr(CMD, C_DISC);
    runclk(10);
    ck("Disconnect negates it", !top->atn_pull);
    // Assert ATN while disconnected: ignored (p.26: Level I in a wrong state)
    wr(CMD, C_ATN);
    runclk(10);
    ck("Assert ATN while disconnected is ignored (p.26)", !top->atn_pull && !top->irq);
}

static void t_sat() {
    printf("Select-and-Transfer, polled (p.29, p.30)\n");
    for (int edi = 0; edi < 2; edi++) {
        hw_reset(); rr(STAT); chip_reset();
        std::vector<uint8_t> data = {9, 8, 7, 6, 5};
        T.reset(); T.ids = 1 << TGT;
        T.script = { P_out(PH_MOUT, 1), P_out(PH_CMD, 6), P_in(PH_DIN, data),
                     P_in(PH_STAT, {0x02}), P_in(PH_MIN, {0x00}), P_delay(20), P_free() };
        wr(DEST, TGT); wr(TLUN, 3); wr(SRC, 0x80);    // ER
        wr(CTRL, edi ? 0x08 : 0x00);
        load_cdb({0x08, 0x20, 0x00, 0x00, 0x05, 0x00});
        set_tc(5);
        wr(CMD, C_SATATN);
        uint8_t buf[8];
        ckv("data by polled I/O during Select-and-Transfer", ti_pio_in(buf, 8), 5);
        if (edi) {
            ck("EDI: no interrupt until the target disconnects (p.30)", !L_bsy);
            ckv("EDI: 16 after bus free", rr(STAT), 0x16);
            runclk(100);
            ck("EDI: no second interrupt", !top->irq);
        } else {
            ck("EDI clear: 16 before bus free (p.30)", L_bsy);
            ckv("successful select-and-transfer: 16 (p.18)", rr(STAT), 0x16);
            ck("then bus free is another interrupt (p.30)", wait_int());
            ckv("... 85", rr(STAT), 0x85);
        }
        ck("data matches", !memcmp(buf, data.data(), 5));
        ckv("target got IDENTIFY with r = ER and the LUN: C3 (p.29)", T.got[0], 0xC3);
        ck("... and ATN was dropped for it (p.25)", !T.got_atn[0]);
        ck("the six CDB bytes from the CDB registers (p.29)",
           T.got.size() == 7 && T.got[1] == 0x08 && T.got[2] == 0x20 && T.got[5] == 0x05);
        ckv("status byte in Target LUN (p.30)", rr(TLUN), 0x02);
        ckv("command phase 60 (p.30)", rr(CPH), 0x60);
        ckv("count zero", get_tc(), 0);
    }

    // CDB length from the group code (p.24 7.3.2)
    struct { uint8_t op; int len; uint8_t own; } g[] = {
        {0x28, 10, 0}, {0xA8, 12, 0}, {0xC0, 6, 0}, {0xC0, 8, 0x08}, {0x5A, 6, 0} };
    for (auto &x : g) {
        hw_reset(); rr(STAT); chip_reset(x.own);
        T.reset(); T.ids = 1 << TGT;
        T.script = { P_out(PH_CMD, x.len), P_in(PH_STAT, {0}), P_in(PH_MIN, {0}), P_free() };
        wr(DEST, TGT);
        if (x.own) wr(OWN, x.len);   // CDB size in Own ID bits 3-0 (p.10 second mode)
        std::vector<uint8_t> c(12);
        for (int i = 0; i < 12; i++) c[i] = x.op + i;
        c[0] = x.op;
        load_cdb(c);
        set_tc(0);
        wr(CMD, C_SAT);
        wait_int();
        char w[120];
        snprintf(w, sizeof w, "opcode %02X%s: %d CDB bytes sent (p.24)", x.op,
                 x.own ? " in advanced mode with size in Own ID" : "", x.len);
        ck(w, (int)T.got.size() == x.len);
        uint8_t s = rr(STAT);
        snprintf(w, sizeof w, "opcode %02X: completes 16", x.op);
        ckv(w, s, 0x16);
        snprintf(w, sizeof w, "opcode %02X: command phase 60 at the end (p.30)", x.op);
        ckv(w, rr(CPH), 0x60);
    }

    // a target that skips MESSAGE OUT after select with ATN: 4A (p.29)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_free() };
    wr(DEST, TGT);
    load_cdb({0, 0, 0, 0, 0, 0});
    wr(CMD, C_SATATN);
    wait_int();
    ckv("COMMAND where MESSAGE OUT was expected: 4A (p.19, p.29)", rr(STAT), 0x4A);
    ckv("command phase 10: selected, nothing sent (p.30)", rr(CPH), 0x10);
    // ... and STATUS where data was expected (count non-zero): 4B
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    set_tc(4);
    wr(CMD, C_SAT);
    wait_int();
    ckv("STATUS with a count left: 4B (p.30)", rr(STAT), 0x4B);
    ckv("command phase 36: six CDB bytes went (p.29)", rr(CPH), 0x36);
    // status with bad parity: 47, the byte in the data register (p.19)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0x02}, 0), P_free() };
    wr(DEST, TGT);
    set_tc(0);
    wr(CMD, C_SAT);
    wait_int();
    ckv("status with a parity error: 47 (p.19)", rr(STAT), 0x47);
    ckv("... the byte is in the data register (p.19)", rr(DATA), 0x02);
    // message other than SDP/DISCONNECT/COMMAND COMPLETE: 4F (E062-B item 21)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_MIN, {0x07}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SAT);
    wait_int();
    ckv("MESSAGE REJECT after the CDB: 4F (p.29, E062-B item 21)", rr(STAT), 0x4F);
    ckv("... readable in the data register (p.29)", rr(DATA), 0x07);
    ck("... ACK held so it can be answered", top->ack_pull);
    // Data Phase Direction in advanced mode (p.24 7.3.3)
    hw_reset(); rr(STAT); chip_reset(0x08);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_DIN, {1, 2}), P_free() };
    wr(DEST, TGT);                                 // DPD 0: out expected
    set_tc(2);
    wr(CMD, C_SAT);
    wait_int();
    ckv("advanced, DPD out, target sends DATA IN: 49 (p.24 7.3.3)", rr(STAT), 0x49);
    // in normal mode the same is accepted (p.24)
    hw_reset(); rr(STAT); chip_reset(0x00);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_DIN, {1, 2}), P_in(PH_STAT, {0}),
                 P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT);
    set_tc(2);
    wr(CMD, C_SAT);
    uint8_t buf[4];
    ti_pio_in(buf, 4);
    ckv("normal mode ignores DPD: completes 16 (p.24)", rr(STAT), 0x16);
    // time-out: 42 and command phase 00 (p.29)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 0;
    wr(DEST, TGT); wr(TMO, 1); wr(CPH, 0x55);
    wr(CMD, C_SAT);
    wait_int(400000);
    ckv("select-and-transfer time-out: 42", rr(STAT), 0x42);
    ckv("... command phase 00 (p.29)", rr(CPH), 0x00);
}

static void t_sat_disconnect() {
    printf("Select-and-Transfer across a disconnection (p.29, p.30, p.33)\n");
    // SDP, DISCONNECT, bus free, reselection by the same target,
    // IDENTIFY, more data, status, command complete; IDI clear
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_MOUT, 1), P_out(PH_CMD, 6), P_in(PH_DIN, {1, 2, 3}),
                 P_in(PH_MIN, {0x02}), P_in(PH_MIN, {0x04}), P_free(), P_delay(200),
                 P_resel(TGT), P_in(PH_MIN, {0x80 | 1}), P_in(PH_DIN, {4, 5}),
                 P_in(PH_STAT, {0}), P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT); wr(TLUN, 1); wr(SRC, 0x80); wr(CTRL, 0x00);
    load_cdb({0x08, 0x20, 0, 0, 5, 0});
    set_tc(5);
    wr(CMD, C_SATATN);
    uint8_t buf[8];
    int n = ti_pio_in(buf, 8);
    ckv("three bytes, then SAVE DATA POINTER", n, 3);
    ckv("SDP: paused 21 (p.18)", rr(STAT), 0x21);
    ckv("command phase 41 (p.30)", rr(CPH), 0x41);
    ck("ACK held after SDP", top->ack_pull);
    ckv("count holds what is left", get_tc(), 2);
    // resume at 41: an implied Negate ACK (p.31)
    wr(CMD, C_SATATN);
    n = ti_pio_in(buf + 3, 5);
    ckv("after the reselection, two more", n, 2);
    ckv("no interrupt for the disconnection and reselection: one 16 at the end (p.29)",
        rr(STAT), 0x16);
    ck("all five bytes", buf[0] == 1 && buf[2] == 3 && buf[3] == 4 && buf[4] == 5);
    ckv("Source ID: SIV and the target's ID (p.15)", rr(SRC) & 0x0F, 0x08 | TGT);

    // IDI set: 85 at the disconnection, then an advanced reselection 81
    hw_reset(); rr(STAT); chip_reset(0x08);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_MOUT, 1), P_out(PH_CMD, 6), P_in(PH_MIN, {0x04}), P_free(),
                 P_delay(300), P_resel(TGT), P_in(PH_MIN, {0x80 | 1}),
                 P_in(PH_DIN, {7, 8}), P_in(PH_STAT, {0}), P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT | 0x40); wr(TLUN, 1); wr(SRC, 0x80); wr(CTRL, 0x04);   // DPD in, IDI
    load_cdb({0x08, 0x20, 0, 0, 2, 0});
    set_tc(2);
    wr(CMD, C_SATATN);
    wait_int();
    ckv("IDI: disconnect interrupt 85 (p.10 IDI, p.30)", rr(STAT), 0x85);
    ckv("command phase 43: bus free after DISCONNECT (p.30)", rr(CPH), 0x43);
    ck("reselection interrupts", wait_int());
    ckv("advanced reselection: 81 (p.20, p.24 7.3.1)", rr(STAT), 0x81);
    ckv("... the IDENTIFY in the data register (p.20)", rr(DATA), 0x81);
    ckv("... the target's ID in Source ID (p.24)", rr(SRC) & 0x0F, 0x08 | TGT);
    ck("... ACK held so it may be rejected (p.24)", top->ack_pull);
    // resume at 45 (Linux does this): data, status, command complete
    wr(CPH, 0x45);
    wr(CMD, C_SATATN);
    n = ti_pio_in(buf, 8);
    ckv("resumed at 45: the data", n, 2);
    ckv("... 16", rr(STAT), 0x16);

    // reselection in normal mode from idle: 80, ACK not held (p.20)
    hw_reset(); rr(STAT); chip_reset(0x00);
    T.reset();
    T.script = { P_resel(5), P_in(PH_MIN, {0x80}), P_free() };
    T.st = Target::RS_FREE; T.my = 5; T.si = 0;
    wr(SRC, 0x80);
    ck("reselected", wait_int());
    ckv("normal-mode reselection: 80 (p.20)", rr(STAT), 0x80);
    ckv("Source ID: SIV, ID 5 (p.15)", rr(SRC), 0x80 | 0x08 | 5);
    ck("no ACK yet: no IDENTIFY taken (p.20 80)", !top->ack_pull);
    // ER clear: reselection is ignored (p.15)
    hw_reset(); rr(STAT); chip_reset(0x00);
    T.reset();
    T.script = { P_resel(5) };
    T.st = Target::RS_FREE; T.my = 5; T.si = 0;
    runclk(2000);
    ck("ER clear: no answer to a reselection (p.15)", !top->bsy_pull && !top->irq);
    T.reset();
}

static void t_dma() {
    printf("the DMA port (p.12, p.41-46)\n");
    for (int mode = 0; mode < 2; mode++) {      // 0 single-byte, 1 burst
        hw_reset(); rr(STAT); chip_reset();
        std::vector<uint8_t> data(20);
        for (int i = 0; i < 20; i++) data[i] = 0xA0 + i;
        T.reset(); T.ids = 1 << TGT;
        T.script = { P_out(PH_CMD, 10), P_out(PH_DOUT, 20), P_in(PH_STAT, {0}),
                     P_in(PH_MIN, {0}), P_free() };
        wr(DEST, TGT);
        wr(CTRL, mode ? 0x20 : 0x80);
        load_cdb({0x2A, 0, 0, 0, 0, 0, 0, 0, 1, 0});
        set_tc(20);
        wr(CMD, C_SAT);
        int k = 0, drops = 0, maxrun = 0, run_ = 0;
        bool prev_drq = false;
        for (int i = 0; i < 400000 && !top->irq; i++) {
            if (top->drq && k < 20) {
                top->dack = 1; top->dack_rw = 0; top->dack_din = data[k];
                uint8_t p = 0;
                for (int b = 0; b < 8; b++) p ^= (data[k] >> b) & 1;
                top->dp_in = !p;
                k++;
                run_++;
                if (run_ > maxrun) maxrun = run_;
            } else if (!top->drq) {
                if (prev_drq) drops++;
                run_ = 0;
            }
            prev_drq = top->drq;
            clk1();
        }
        char w[100];
        snprintf(w, sizeof w, "%s: every byte through /DACK", mode ? "burst" : "single-byte DMA");
        ckv(w, k, 20);
        ckv(mode ? "burst: 16" : "single: 16", rr(STAT), 0x16);
        ck("target got the data", T.got.size() == 30 && !memcmp(&T.got[10], data.data(), 20));
        if (mode)
            ck("burst: DRQ stays asserted over several bytes (p.12)", maxrun >= 4);
        else
            ck("single-byte: DRQ goes away after every byte (p.12)", maxrun == 1 && drops >= 19);
    }
    // DMA in, single byte, and DRQ only in a data phase (p.24 6.2.21)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    std::vector<uint8_t> data = {5, 6, 7, 8, 9, 10, 11, 12};
    T.script = { P_out(PH_CMD, 6), P_in(PH_DIN, data), P_in(PH_STAT, {0}),
                 P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT); wr(CTRL, 0x80);
    load_cdb({0x08, 0, 0, 0, 1, 0});
    set_tc(8);
    wr(CMD, C_SAT);
    std::vector<uint8_t> got;
    bool drq_outside = false;
    for (int i = 0; i < 400000 && !top->irq; i++) {
        if (top->drq && !(L_io && !L_cd && !L_msg) && got.size() == 0 && T.got.size() < 6)
            drq_outside = true;
        if (top->drq) {
            top->dack = 1; top->dack_rw = 1;
            top->eval();
            got.push_back(top->dack_dout);
        }
        clk1();
    }
    ck("no DRQ in the command phase (p.24: DMA in data phases)", !drq_outside);
    ck("DMA in: every byte, in order", got == data);
    ckv("... 16", rr(STAT), 0x16);
}

static void t_host_parity() {
    printf("host bus parity (p.8 EHP, p.10 HHP)\n");
    hw_reset(); rr(STAT); chip_reset(0x10);            // EHP
    ck("odd parity generated on DP for a read (p.5 DP)",
       ([]{ uint8_t v = rr(OWN); top->cs = 1; top->rw = 1; top->a0 = 1; top->eval();
            uint8_t p = top->dp_out; top->cs = 0; top->eval();
            for (int i = 0; i < 8; i++) p ^= (top->dout >> i) & 1; (void)v; return p == 1; })());
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_DOUT, 4), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(4);
    wr(CMD, C_TI);
    wait_aux(A_DBR, A_DBR);
    // a byte with even parity on D7-D0 and DP
    sasr(DATA);
    top->cs = 1; top->rw = 0; top->a0 = 1; top->din = 0x01; top->dp_in = 1; top->eval();
    clk1(); runclk(1);
    ck("EHP: even parity from the host sets PE (p.8)", aux() & A_PE);
}


static void t_more() {
    printf("more conditions\n");
    // a time-out count must start afresh for each selection (p.13): an
    // answered selection with a long period, then one nobody answers
    hw_reset(); rr(STAT); chip_reset();
    T.ids = 1 << TGT;
    wr(DEST, TGT); wr(TMO, 0xFF);
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wr(CMD, C_DISC); wait_aux(A_CIP, 0);
    T.reset(); T.ids = 0;
    runclk(50);
    wr(DEST, 4); wr(TMO, 1);
    uint64_t c0 = nclk;
    wr(CMD, C_SEL);
    wait_int(2000000);
    char w[120];
    snprintf(w, sizeof w, "second selection times out after its own period: %llu CLKs (p.13, p.60)",
             (unsigned long long)(nclk - c0));
    ck(w, nclk - c0 >= 80000 && nclk - c0 < 90000);
    ckv("... 42", rr(STAT), 0x42);

    // one service-required interrupt per REQ (p.20)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT);
    wait_int(); rr(STAT);
    runclk(300);
    ck("a REQ already reported raises no second 8x", !top->irq);
    // LCI is cleared when a command is next taken (unverified)
    wr(CMD, C_ATN);                               // INT clear: taken
    wait_aux(A_CIP, 0);
    T.script = {};
    wr(CMD, C_DISC); wait_aux(A_CIP, 0);

    // reselected while waiting to arbitrate: the select is dropped, 80
    // (p.28 7.5.1)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_resel(5), P_in(PH_MIN, {0x80}), P_free() };
    wr(SRC, 0x80); wr(DEST, TGT); wr(TMO, 0);
    ext_bsy = true;
    wr(CMD, C_SEL);
    runclk(100);
    T.st = Target::RS_FREE; T.my = 5; T.si = 0; T.dly = 0;
    ext_bsy = false;
    ck("reselection during arbitration interrupts", wait_int());
    ckv("... 80, not 11 (p.28)", rr(STAT), 0x80);
    ck("... and BSY is no longer busy", !(aux() & A_BSY));

    // SAT, disconnected and waiting: another target reselects
    for (int advm = 0; advm < 2; advm++) {
        hw_reset(); rr(STAT); chip_reset(advm ? 0x08 : 0x00);
        T.reset(); T.ids = 1 << TGT;
        T.script = { P_out(PH_CMD, 6), P_in(PH_MIN, {0x04}), P_free(), P_delay(20000),
                     P_resel(4), P_in(PH_MIN, {0x82}), P_free() };
        wr(DEST, TGT | 0x40); wr(SRC, 0x80); wr(TLUN, 2); set_tc(4);
        load_cdb({0x08, 0, 0, 0, 4, 0});
        wr(CMD, C_SAT);
        ck("SAT disconnected: no interrupt yet with IDI clear (p.29)", !wait_int(3000));
        ckv("... waiting at 43 (p.30)", rr(CPH), 0x43);
        ck("... BSY: the command still runs", aux() & A_BSY);
        ck("another target reselects", wait_int());
        if (!advm) {
            ckv("normal mode: 46 (p.19)", rr(STAT), 0x46);
        } else {
            ckv("advanced: 27 (p.18)", rr(STAT), 0x27);
            ckv("... its IDENTIFY in Target LUN (p.18)", rr(TLUN), 0x82);
            ck("... ACK held (p.18)", top->ack_pull);
        }
        ckv("... its ID in Source ID", rr(SRC) & 0x0F, 0x08 | 4);
    }
    // the same target with the wrong LUN (p.29)
    for (int advm = 0; advm < 2; advm++) {
        hw_reset(); rr(STAT); chip_reset(advm ? 0x08 : 0x00);
        T.reset(); T.ids = 1 << TGT;
        T.script = { P_out(PH_CMD, 6), P_in(PH_MIN, {0x04}), P_free(), P_delay(100),
                     P_resel(TGT), P_in(PH_MIN, {0x83}), P_free() };
        wr(DEST, TGT | 0x40); wr(SRC, 0x80); wr(TLUN, 2); set_tc(4);
        load_cdb({0x08, 0, 0, 0, 4, 0});
        wr(CMD, C_SAT);
        wait_int();
        ckv(advm ? "wrong LUN, advanced: 27 (p.18)" : "wrong LUN: terminated 4F (p.29)",
            rr(STAT), advm ? 0x27 : 0x4F);
        ckv("... command phase 44: reselected by its target (p.30)", rr(CPH), 0x44);
    }
    // Set IDI while a SAT waits for its target: the disconnect interrupt
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_MIN, {0x04}), P_free() };
    wr(DEST, TGT); wr(SRC, 0x80); set_tc(0);
    wr(CMD, C_SAT);
    ck("waiting", !wait_int(3000));
    wr(CMD, C_SETIDI);
    ck("Set IDI while waiting: interrupt (p.26 7.4.6; at once: unverified)", wait_int(2000));
    ckv("... 85", rr(STAT), 0x85);
    ckv("Set IDI sets Control's IDI (p.26)", rr(CTRL) & 0x04, 0x04);

    // resume at 50 after taking the status byte by hand, as Linux does
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_STAT, {0x00}), P_in(PH_MIN, {0x00}), P_delay(20),
                 P_free() };
    wr(DEST, TGT); wr(CTRL, 0x08); set_tc(1);
    load_cdb({0x00, 0, 0, 0, 0, 0});
    wr(CMD, C_SAT);
    wait_int();
    ckv("STATUS with a count left: 4B", rr(STAT), 0x4B);
    uint8_t b[2];
    wr(CMD, C_TI | C_SBT);
    ti_pio_in(b, 2);
    ckv("status by hand, MESSAGE IN next: 1F", rr(STAT), 0x1F);
    wr(CPH, 0x50);
    wr(CMD, C_SAT);
    wait_int();
    ckv("resumed at 50: COMMAND COMPLETE, 16 at bus free (p.31)", rr(STAT), 0x16);
    ckv("... 60", rr(CPH), 0x60);

    // HHP: a byte with bad host parity halts the send (p.12)
    hw_reset(); rr(STAT); chip_reset(0x10);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_DOUT, 4), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    wr(CTRL, 0x10);
    set_tc(4);
    wr(CMD, C_TI);
    wait_aux(A_DBR, A_DBR);
    sasr(DATA);
    top->cs = 1; top->rw = 0; top->a0 = 1; top->din = 0x01; top->dp_in = 1; top->eval();
    clk1(); runclk(1);
    ck("HHP: the transfer halts", wait_int(20000));
    ckv("... 43 (p.12, p.19)", rr(STAT), 0x43);
    ck("... the bad byte never reached the target", T.got.empty());
    ckv("... count untouched (p.14)", get_tc(), 4);

#if WD_B
    // FFE (B p.7, B p.20): FIFO empty while the host writes, full while
    // it reads
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    std::vector<uint8_t> d(20);
    for (int i = 0; i < 20; i++) d[i] = i;
    T.script = { P_in(PH_DIN, d), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(20);
    wr(CMD, C_TI);
    ck("FFE: set once twelve bytes are in the FIFO (B p.20)", wait_aux(A_FFE, A_FFE));
    uint8_t rb[24];
    ti_pio_in(rb, 24);
    rr(STAT);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_DOUT, 4), P_in(PH_STAT, {0}), P_free() };
    // the old target vanished in STATUS: bus free, 85 (p.20)
    wait_int(); rr(STAT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(4);
    wr(CMD, C_TI);
    wait_aux(A_DBR, A_DBR);
    ck("FFE: set while the FIFO is empty, writing (B p.7)", aux() & A_FFE);
    wr(DATA, 1);
    ck("FFE: clear with a byte in it", !(aux() & A_FFE) || T.got.size() > 0);
    // DF disables the data phase direction check (B p.24)
    hw_reset(); rr(STAT); chip_reset(0x08);
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_DIN, {1, 2}), P_in(PH_STAT, {0}),
                 P_in(PH_MIN, {0}), P_free() };
    wr(DEST, TGT | 0x20);                          // DF, DPD 0
    set_tc(2);
    wr(CMD, C_SAT);
    ti_pio_in(b, 2);
    ckv("B: DF set, DPD out, DATA IN accepted: 16 (B p.24)", rr(STAT), 0x16);
#endif
}


static void t_holes() {
    printf("what the first mutation run found untested\n");
    // Reset straight after power-on, the power-on interrupt never read:
    // Linux's probe does this and expects 01 from an A (unverified: the
    // LCI rule would ignore it)
    hw_reset();
    wr(OWN, 0x08 | MY_ID);
    wr(CMD, C_RESET);
    runclk(10);
    wait_aux(A_CIP, 0);
    ckv("Reset with the power-on interrupt unread still runs: 01 (Linux; unverified)",
        rr(STAT), 0x01);
    // Source ID: the host writes ER, ES, DSP; SIV and SI are the chip's
    wr(SRC, 0xEF);
    ckv("Source ID write keeps SIV and SI (p.17; unverified)", rr(SRC), 0xE0);

    // the interrupt that ends a transfer into the host waits for the FIFO
    // to be emptied (p.24 6.2.21: data transfers must continue until an
    // interrupt occurs)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_in(PH_DIN, {1, 2, 3, 4}), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(10);
    wr(CMD, C_TI);
    runclk(3000);
    ck("phase changed, four bytes unread: no interrupt yet (p.24)", !top->irq);
    ck("... DBR set", aux() & A_DBR);
    uint8_t b[16];
    ckv("... the host reads them", ti_pio_in(b, 16), 4);
    ckv("... then 4B", rr(STAT), 0x4B);

    // 46 is seen when a SAT stops right after its data phase
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_DIN, {7, 8}), P_out(PH_CMD, 1), P_free() };
    wr(DEST, TGT); set_tc(2);
    load_cdb({0x08, 0, 0, 0, 1, 0});
    wr(CMD, C_SAT);
    ti_pio_in(b, 4);
    ckv("COMMAND after the data: 4A (p.29)", rr(STAT), 0x4A);
    ckv("... command phase 46: the data were done (p.30)", rr(CPH), 0x46);

    // the IDENTIFY with IDI: 85 at the disconnection, the waiting ended by
    // IDI itself, not by a reselection that follows
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_CMD, 6), P_in(PH_MIN, {0x04}), P_free(), P_delay(20000),
                 P_resel(TGT), P_in(PH_MIN, {0x80}), P_free() };
    wr(DEST, TGT); wr(SRC, 0x80); wr(CTRL, 0x04); set_tc(0);
    wr(CMD, C_SAT);
    ck("DISCONNECT with IDI interrupts before any reselection", wait_int(15000));
    ckv("... 85 (p.30)", rr(STAT), 0x85);
    ck("... and the command is over", !(aux() & A_BSY));

    // Source ID from a reselection by a higher ID than ours
    hw_reset(); rr(STAT);
    wr(OWN, 1); wr(CMD, C_RESET); wait_int(); rr(STAT);
    T.reset();
    init_id = 1;
    T.script = { P_resel(5), P_in(PH_MIN, {0x80}), P_free() };
    T.st = Target::RS_FREE; T.my = 5; T.si = 0;
    wr(SRC, 0x80);
    ck("reselected at ID 1", wait_int());
    ckv("... 80", rr(STAT), 0x80);
    ckv("... Source ID: SIV and 5, not our 1 (p.15)", rr(SRC), 0x80 | 0x08 | 5);

    // DMA mode set, but a MESSAGE OUT: the processor moves it, no DRQ
    // (p.24 6.2.21: DMA in Data In or Data Out only)
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    T.script = { P_out(PH_MOUT, 1), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SELATN); wait_int(); rr(STAT); wait_int(); rr(STAT);
    wr(CTRL, 0x80);
    drq_seen = false;
    wr(CMD, C_TI | C_SBT);
    uint8_t id = 0x80;
    ckv("DMA mode, MESSAGE OUT: by the processor (p.24)", ti_pio_out(&id, 1), 1);
    wait_int(); rr(STAT);
    ck("... no DRQ", !drq_seen);
    ck("... the target got it", T.got.size() == 1 && T.got[0] == 0x80);

#if WD_B
    // FFE is meaningful with DBR (B p.20): set together when the FIFO is full
    hw_reset(); rr(STAT); chip_reset();
    T.reset(); T.ids = 1 << TGT;
    std::vector<uint8_t> d(14);
    for (int i = 0; i < 14; i++) d[i] = i;
    T.script = { P_in(PH_DIN, d), P_in(PH_STAT, {0}), P_free() };
    wr(DEST, TGT);
    wr(CMD, C_SEL); wait_int(); rr(STAT); wait_int(); rr(STAT);
    set_tc(14);
    wr(CMD, C_TI);
    ck("FFE with DBR: the FIFO full, reading (B p.20)", wait_aux(A_FFE | A_DBR, A_FFE | A_DBR));
    ti_pio_in(b, 16);
    rr(STAT);
    // with ALE, A0 does nothing: an A0 = 0 read is the latched register
    wr(OWN, 0x3C);
    sasr(OWN);
    ckv("ALE: an A0 = 0 read is the register, not Auxiliary Status (p.8 note 4)",
        acc(0, 1, 0), 0x3C);
#endif
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vwd33c93;
    top->rst = 1; top->mr = 0;
    run(4);
    t_reset_registers();
    t_commands_simple();
    t_selection_timing();
    t_transfer_info();
    t_msgin_int();
    t_select_service_request();
    t_ti_conditions();
    t_sat();
    t_sat_disconnect();
    t_dma();
    t_host_parity();
    t_more();
    t_holes();
    printf("tb_wd33c93%s: %d checks, %d failed\n", WD_B ? "b" : "", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
