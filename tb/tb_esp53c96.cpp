// tb_esp53c96.cpp - the 53C96 core against the NCR data sheet, with a
// scripted SCSI target written here in C++ (independent of
// rtl/esp/scsi_target.sv) on the other end of the bus.
//
//     make check-esp53c96
//
// Every expectation comes from the NCR 53C94/95/96 data sheet (February
// 1990) and names the page; the few that come only from the SCSI
// standard's procedure or from the ROM's trace say so. None was obtained
// by running the core and copying the answer.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vesp53c96_tb_top.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vesp53c96_tb_top *top;
static int fails, checks;
static uint64_t ncyc, nclk;      // core clocks, 53C96 CLKs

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

enum { TCL = 0, TCM = 1, FIFO = 2, CMD = 3, STAT = 4, DEST = 4, INTR = 5,
       TMO = 5, SEQ = 6, SPER = 6, FFLAGS = 7, SOFF = 7, CFG1 = 8, CCF = 9,
       CFG2 = 11, CFG3 = 12 };
enum { PH_DOUT = 0, PH_DIN = 1, PH_CMD = 2, PH_STAT = 3, PH_MOUT = 6, PH_MIN = 7 };
enum { SZ_LONG = 0, SZ_BYTE = 1, SZ_WORD = 2 };
static const int MY_ID = 7;

// ---- the scripted target ----------------------------------------------

struct Step {
    int ph;                       // phase; -1 = go bus free (disconnect)
    bool in;                      // true: target sends `bytes`
    std::vector<uint8_t> bytes;
    int nrecv;                    // out phases: bytes to take
    int bad_parity_at;            // in phases: send this byte with bad parity
    int abandon = 0;              // in phases: give up on ACK after this many clocks
};

struct Target {
    uint8_t ids = 0;              // IDs present
    std::vector<Step> script;
    size_t si = 0;
    int bi = 0;
    enum { IDLE, SELDLY, SELREL, SETTLE, TX_SETUP, TX_ACK, TX_ACKREL,
           RX_ACK, RX_ACKREL, DONE } st = IDLE;
    int dly = 0;
    int ph = 0;
    bool bsy = false, req = false, den = false, badpar = false;
    uint8_t db = 0;
    bool sel_atn = false;
    int sel_id = -1, nsel = 0;
    std::vector<uint8_t> got;     // every byte received, in order
    std::vector<int> got_ph;
    std::vector<int> got_atn;     // ATN as it stood when the byte's ACK came
    int parity_errors = 0;        // bytes from the chip with bad parity
    int ack_without_req = 0;      // ACK newly asserted while REQ was not
    bool hold_bsy_busy = false;   // keep BSY asserted as another device
    void reset() { *this = Target(); }
};
static Target T;

// the bus as it stands: chip's pulls OR target's OR external
static uint8_t ext_db = 0;
static bool ext_rst = false, ext_bsy = false, ext_sel = false;
static bool L_bsy, L_sel, L_atn, L_req, L_ack, L_cd, L_io, L_msg, L_rst, L_dbp;
static uint8_t L_db;

static void resolve() {
    bool tp = T.bsy;  // phase lines only while the target is connected
    L_db  = top->db_pull | (T.den ? T.db : 0) | ext_db;
    uint8_t par = 0;
    for (int i = 0; i < 8; i++) par ^= (T.db >> i) & 1;
    bool t_dbp = T.den && ((par == 0) != T.badpar);
    L_dbp = top->dbp_pull || t_dbp;
    L_bsy = top->bsy_pull || T.bsy || ext_bsy || T.hold_bsy_busy;
    L_sel = top->sel_pull || ext_sel;
    L_atn = top->atn_pull;
    L_req = top->req_pull || T.req;
    L_ack = top->ack_pull;
    L_msg = top->msg_pull || (tp && (T.ph & 4));
    L_cd  = top->cd_pull  || (tp && (T.ph & 2));
    L_io  = top->io_pull  || (tp && (T.ph & 1));
    L_rst = top->rst_pull || ext_rst;
    top->db_n = ~L_db; top->dbp_n = !L_dbp;
    top->bsy_n = !L_bsy; top->sel_n = !L_sel; top->atn_n = !L_atn;
    top->req_n = !L_req; top->ack_n = !L_ack; top->cd_n = !L_cd;
    top->io_n = !L_io; top->msg_n = !L_msg; top->rst_n = !L_rst;
}

static const int SETTLE = 6, SETUP = 2;

static void start_step() {
    if (T.si >= T.script.size()) { T.st = Target::DONE; return; }
    Step &s = T.script[T.si];
    T.bi = 0;
    T.den = false;
    if (s.ph < 0) {          // bus free
        T.bsy = false; T.req = false; T.ph = 0;
        T.st = Target::DONE;
        return;
    }
    T.ph = s.ph;
    T.dly = SETTLE;
    T.st = Target::SETTLE;
}

// one core clock of the target, after the edge, on the bus as resolved
static void target_step() {
    if (L_rst) { bool hb = T.hold_bsy_busy; uint8_t ids = T.ids;
                 T.bsy = T.req = T.den = false; T.st = Target::IDLE;
                 T.ids = ids; T.hold_bsy_busy = hb; return; }
    static bool ack_was = false;
    if (top->ack_pull && !ack_was && !L_req) T.ack_without_req++;
    ack_was = top->ack_pull;
    switch (T.st) {
    case Target::IDLE:
        if (L_sel && !L_bsy && (L_db & T.ids) && !L_io) {
            T.dly = 3;
            T.st = Target::SELDLY;
        }
        break;
    case Target::SELDLY:
        if (--T.dly <= 0) {
            if (L_sel && !L_bsy && (L_db & T.ids)) {
                for (int i = 0; i < 8; i++) if (L_db & T.ids & (1 << i)) T.sel_id = i;
                T.bsy = true;
                T.nsel++;
                T.st = Target::SELREL;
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
                T.den = true;
                T.dly = SETUP;
                T.st = Target::TX_SETUP;
            } else {
                T.req = true;
                T.st = Target::RX_ACK;
            }
        }
        break;
    case Target::TX_SETUP:
        if (--T.dly <= 0) { T.req = true; T.dly = 0; T.st = Target::TX_ACK; }
        break;
    case Target::TX_ACK:
        if (L_ack) { T.req = false; T.st = Target::TX_ACKREL; }
        else if (T.script[T.si].abandon && ++T.dly >= T.script[T.si].abandon) {
            T.req = false; T.den = false; T.si++; start_step();
        }
        break;
    case Target::TX_ACKREL:
        if (!L_ack) {
            Step &s = T.script[T.si];
            if (++T.bi < (int)s.bytes.size()) {
                T.dly = 2; T.st = Target::SETTLE;
            } else { T.si++; start_step(); }
        }
        break;
    case Target::RX_ACK:
        if (L_ack) {
            uint8_t p = L_dbp;
            for (int i = 0; i < 8; i++) p ^= (L_db >> i) & 1;
            if (p != 1) T.parity_errors++;
            T.got.push_back(L_db);
            T.got_ph.push_back(T.ph);
            T.got_atn.push_back(L_atn);
            T.req = false;
            T.st = Target::RX_ACKREL;
        }
        break;
    case Target::RX_ACKREL:
        if (!L_ack) {
            Step &s = T.script[T.si];
            if (++T.bi < s.nrecv) { T.dly = 2; T.st = Target::SETTLE; }
            else { T.si++; start_step(); }
        }
        break;
    case Target::DONE:
        break;
    }
}

// ---- clocking ------------------------------------------------------------

static int DIV = 4;
static int pc;

static void clk1() {
    top->clk_en = (pc == 0);
    resolve();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (pc == 0) nclk++;
    top->cs = 0;
    top->eval();
    resolve();
    target_step();
    pc = (pc + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }
static void runclk(int n) { for (int i = 0; i < n * DIV; i++) clk1(); }

static uint8_t peek(int r) {
    top->cs = 0; top->rs = r; top->eval();
    return top->dout;
}
static uint8_t rd(int r) {
    top->cs = 1; top->rw = 1; top->rs = r; top->eval();
    uint8_t v = top->dout;
    clk1(); run(2);
    return v;
}
static void wr(int r, uint8_t v) {
    top->cs = 1; top->rw = 0; top->rs = r; top->din = v;
    clk1(); run(2);
}
static bool wait_int(uint64_t limit = 2000000) {
    for (uint64_t i = 0; i < limit; i++) {
        if (top->irq) return true;
        clk1();
    }
    return false;
}
static int pdma(bool read, int siz, uint32_t wdata, uint32_t *rdata, int limit = 200000) {
    top->preq = 1; top->prw = read; top->psiz = siz; top->pdin = wdata;
    for (int i = 0; i < limit; i++) {
        clk1();
        if (top->pack) { if (rdata) *rdata = top->pdout; top->preq = 0; clk1(); return 0; }
        if (top->perr) { top->preq = 0; clk1(); return 1; }
    }
    top->preq = 0; clk1();
    return 2;
}

static void reset() {
    T.reset();
    ext_db = 0; ext_rst = ext_bsy = ext_sel = false;
    top->rst = 1; top->preq = 0; top->cs = 0;
    run(8);
    top->rst = 0;
    run(8);
}
static void init(int ccf = 2, int tmo = 0x08) {
    wr(CMD, 0x02); wr(CMD, 0x00);
    wr(CFG1, 0x40 | MY_ID); wr(CCF, ccf); wr(TMO, tmo);
}

// script helpers
static Step S_in(int ph, std::vector<uint8_t> b, int badp = -1) { return Step{ph, true, b, 0, badp}; }
static Step S_out(int ph, int n) { return Step{ph, false, {}, n, -1}; }
static Step S_free() { return Step{-1, false, {}, 0, -1}; }

// ---------------------------------------------------------------------

static void test_registers() {
    printf("registers and reset (pp. 13-27)\n");
    reset();
    ckv("status 0 after reset", peek(STAT), 0x00);
    ckv("interrupt 0 after reset", peek(INTR), 0x00);
    ckv("FIFO flags 0 after reset", peek(FFLAGS), 0x00);
    ckv("config 2 cleared by reset (p. 25)", peek(CFG2), 0x00);
    ckv("config 3 cleared by reset (p. 26)", peek(CFG3), 0x00);
    ck("no interrupt, no DRQ", !top->irq && !top->drq);
    // config 1-3 read back what is written (p. 23, 25, 26)
    wr(CFG1, 0x5a); wr(CFG2, 0xa5); wr(CFG3, 0x3c);
    ckv("config 1 reads back", peek(CFG1), 0x5a);
    ckv("config 2 reads back", peek(CFG2), 0xa5);
    ckv("config 3 reads back", peek(CFG3), 0x3c);
    // write-only registers do not alias the readable ones
    wr(TMO, 0x11); wr(SPER, 0x12); wr(SOFF, 0x00); wr(CCF, 3); wr(DEST, 5);
    ckv("config 1 unchanged by the write-only registers", peek(CFG1), 0x5a);
    ckv("interrupt register not the time-out register", peek(INTR), 0x00);
    // the count register is loaded into the counter by a DMA command only
    wr(TCL, 0x34); wr(TCM, 0x12);
    ckv("counter not loaded by writing the count (p. 13)", peek(TCL) | peek(TCM) << 8, 0);
    wr(CMD, 0x00);
    runclk(4);
    ckv("non-DMA NOP does not load it (p. 13)", peek(TCL) | peek(TCM) << 8, 0);
    wr(CMD, 0x80);
    runclk(4);
    ckv("DMA NOP loads it", peek(TCL) | peek(TCM) << 8, 0x1234);
    ckv("DMA NOP: no interrupt (p. 29)", top->irq, 0);
    ckv("command register reads the last command", peek(CMD), 0x80);
    // reset chip: configuration cleared but the ID (p. 24); count kept (p. 13)
    wr(CMD, 0x02);
    runclk(4);
    ckv("reset chip clears config 1 but bits 2..0", peek(CFG1), 0x02);
    ckv("reset chip clears config 2", peek(CFG2), 0x00);
    ckv("reset chip clears config 3", peek(CFG3), 0x00);
    wr(CMD, 0x80);
    runclk(4);
    ckv("transfer count survives reset chip (p. 13)", peek(TCL) | peek(TCM) << 8, 0x1234);
    // count of zero is 65536 (p. 13): one byte later it reads FFFF
}

static void test_fifo() {
    printf("FIFO (p. 14) and gross error (p. 15)\n");
    reset(); init();
    wr(FIFO, 0x11); wr(FIFO, 0x22); wr(FIFO, 0x33);
    ckv("three bytes", peek(FFLAGS) & 0x1f, 3);
    ckv("first in", rd(FIFO), 0x11);
    ckv("second", rd(FIFO), 0x22);
    ckv("two read, one left", peek(FFLAGS) & 0x1f, 1);
    ckv("third", rd(FIFO), 0x33);
    ckv("empty", peek(FFLAGS) & 0x1f, 0);
    for (int i = 0; i < 16; i++) wr(FIFO, 0x40 + i);
    ckv("sixteen bytes", peek(FFLAGS) & 0x1f, 16);
    ckv("no gross error yet", peek(STAT) & 0x40, 0);
    wr(FIFO, 0x99);
    ckv("seventeenth byte: gross error (p. 15 item 1)", peek(STAT) & 0x40, 0x40);
    ckv("still sixteen", peek(FFLAGS) & 0x1f, 16);
    ckv("the overflow did not replace the first byte", rd(FIFO), 0x40);
    wr(CMD, 0x01);
    runclk(4);
    ckv("flush empties it (p. 29)", peek(FFLAGS) & 0x1f, 0);
    ckv("flush zeroes the bottom byte: an empty read gives 0 (p. 14)", rd(FIFO), 0x00);
    ckv("gross error does not interrupt (p. 15)", top->irq, 0);
    // gross error stays until an interrupt is serviced
    wr(CMD, 0x10);       // TI while disconnected: illegal
    ck("illegal command interrupts", wait_int(1000));
    ckv("gross error and interrupt in status", peek(STAT) & 0xc0, 0xc0);
    ckv("illegal command bit (p. 16)", rd(INTR), 0x40);
    ckv("interrupt read clears INT and gross error (p. 15)", peek(STAT) & 0xc0, 0x00);
    ck("INT output released", !top->irq);
    ckv("reading again: interrupt register now zero", rd(INTR), 0x00);
}

static void test_commands_illegal() {
    printf("command groups (p. 15, 30, 32)\n");
    reset(); init();
    const uint8_t bad[] = {0x10, 0x11, 0x12, 0x18, 0x1a, 0x1b, 0x20, 0x29, 0x04, 0x05, 0x30, 0x7f, 0x47};
    for (uint8_t c : bad) {
        wr(CMD, c);
        char m[80];
        snprintf(m, sizeof m, "command %02x while disconnected is illegal", c);
        ck(m, wait_int(1000) && (rd(INTR) & 0x40));
    }
    wr(CMD, 0x44);
    runclk(4);
    ck("enable selection: no interrupt (table 19)", !top->irq);
    wr(CMD, 0x45);
    ck("disable selection: interrupts", wait_int(1000));
    ckv("function complete", rd(INTR), 0x08);
}

static void test_queue() {
    printf("two-deep command register (p. 14)\n");
    reset(); init(2, 1);
    T.ids = 0;
    for (int i = 0; i < 6; i++) wr(FIFO, i);
    wr(DEST, 3);
    wr(CMD, 0x41);           // selects nobody: times out
    wr(CMD, 0x01);           // stacked: flush
    ckv("second command waits: FIFO untouched", peek(FFLAGS) & 0x1f, 6);
    wr(CMD, 0x00);           // a third: the top is overwritten
    ckv("third command: gross error (p. 15 item 2)", peek(STAT) & 0x40, 0x40);
    ck("time-out interrupt", wait_int(4000000));
    runclk(20);
    ckv("flush has not run while the interrupt is pending", peek(FFLAGS) & 0x1f, 6);
    ckv("disconnect (table 8)", rd(INTR), 0x20);
    runclk(4);
    ckv("after the interrupt read the stacked flush ran", peek(FFLAGS) & 0x1f, 0);
}

// The ROM's start-up and probe, esp-seq.txt: reset, configure, select
// each ID without ATN by DMA with a count of 1; a time-out means no
// device. With the ROM's CCF 5 and time-out $A7 the time-out is real
// time: 167 * 8192 * 5 CLKs (p. 17).
static void test_rom_sequence() {
    printf("ROM sequence (qtrace/esp-seq.txt)\n");
    reset();
    int olddiv = DIV;
    DIV = 1;                 // no pseudo-DMA during the probe of absent IDs
    T.ids = 1 << 2;
    wr(CMD, 0x02); wr(CMD, 0x00); wr(CMD, 0x01);
    wr(CFG1, 0x47); wr(11, 0x00); wr(12, 0x04);
    wr(CCF, 0x05); wr(TMO, 0xa7); wr(SOFF, 0x00);
    ckv("ROM reads the interrupt register: 0", rd(INTR), 0x00);
    ckv("ROM polls status: 0", rd(STAT), 0x00);
    // bus reset: RST for 130 * CCF CLKs (p. 29); config 1 bit 6 set, so
    // no interrupt (p. 24)
    wr(CMD, 0x03);
    uint64_t t0 = nclk;
    while (top->rst_pull && nclk - t0 < 5000) clk1();
    uint64_t rlen = nclk - t0;
    ck("RST asserted for 130 * 5 CLKs", rlen >= 640 && rlen <= 655);
    runclk(50);
    ck("no reset interrupt with config 1 bit 6 set", !top->irq);
    for (int id = 6; id >= 3; id--) {
        wr(DEST, id); wr(CMD, 0x01);
        wr(TCM, 0); wr(TCL, 1);
        uint64_t s0 = nclk;
        wr(CMD, 0xc1);
        bool got = wait_int(8000000);
        uint64_t took = nclk - s0;
        char m[96];
        snprintf(m, sizeof m, "ID %d absent: interrupt", id);
        ck(m, got);
        if (id == 6) {
            uint64_t lo = 167ull * 8192 * 5;
            printf("       time-out took %llu CLKs (%.1f ms at 16.5 MHz)\n",
                   (unsigned long long)took, took / 16500.0);
            ck("not before RV * 8192 * CCF CLKs", took >= lo);
            ck("within the 200 us abort time and arbitration after it (1100 * CCF CLKs)",
               took <= lo + 1100 * 5);
        }
        ckv("status 0x80: INT, bus free, no TC (p. 15)", rd(STAT), 0x80);
        ckv("interrupt 0x20, disconnected (table 8)", rd(INTR), 0x20);
        ckv("sequence step 0", peek(SEQ) & 7, 0);
        ck("bus left free", !L_bsy && !L_sel && !L_atn);
    }
    DIV = olddiv;
    // ID 2: a CD-ROM with no disc (QEMU's): COMMAND, then STATUS
    T.script = {S_out(PH_CMD, 6), S_in(PH_STAT, {0x02}), S_in(PH_MIN, {0x00}), S_free()};
    wr(DEST, 2); wr(CMD, 0x01);
    wr(TCM, 0); wr(TCL, 1);
    wr(CMD, 0xc1);
    int w = 0;
    while ((peek(STAT) & 7) != PH_CMD && w < 3000000) { clk1(); w++; }
    ckv("ROM sees status 0x02: COMMAND, no interrupt", rd(STAT), 0x02);
    ck("DRQ: the chip asks for the count's one byte", top->drq);
    wr(CFG1, 0xc7);
    const uint8_t c5[5] = {0x08, 0x00, 0x00, 0x00, 0x01};
    for (int i = 0; i < 5; i++) wr(FIFO, c5[i]);
    runclk(400);
    ckv("FIFO flags: none left (bits 4..0)", rd(FFLAGS) & 0x1f, 0x00);
    ckv("status 0x02", rd(STAT), 0x02);
    ckv("the pseudo-DMA byte", pdma(false, SZ_BYTE, 0, nullptr), 0);
    ck("interrupt", wait_int());
    ckv("status 0x93", rd(STAT), 0x93);
    wr(CFG1, 0x47);
    ckv("FIFO flags: step 4 in bits 7..5 (p. 23; QEMU reads 0x00)", rd(FFLAGS), 0x80);
    ckv("interrupt 0x18 (table 8, step 4)", rd(INTR), 0x18);
    ckv("target took six CDB bytes", (unsigned)T.got.size(), 6);
    ck("in COMMAND phase", T.got_ph.size() == 6 && T.got_ph[0] == PH_CMD && T.got_ph[5] == PH_CMD);
    ck("in the order written", T.got.size() == 6 && T.got[0] == 0x08 && T.got[4] == 0x01 && T.got[5] == 0x00);
    ckv("with good parity", T.parity_errors, 0);
    wr(CMD, 0x01); wr(CMD, 0x01);
    ckv("status 0x13", rd(STAT), 0x13);
    wr(CMD, 0x11);
    ck("interrupt", wait_int());
    ckv("status 0x97", rd(STAT), 0x97);
    ckv("FIFO flags 0x02", rd(FFLAGS), 0x02);
    ckv("interrupt 0x08", rd(INTR), 0x08);
    ckv("FIFO: status", rd(FIFO), 0x02);
    ckv("FIFO: message", rd(FIFO), 0x00);
    wr(CMD, 0x12);
    ck("interrupt", wait_int());
    ckv("interrupt 0x20", rd(INTR), 0x20);
    ckv("no ACK without REQ on the bus", T.ack_without_req, 0);
}

// The sequence step while a selection is under way. The data sheet's
// counter is "set to zero at the beginning of certain commands ... then
// incremented at specific points in the various algorithms" (p. 17), and
// table 8 names the points for a selection without ATN: 2 once selected,
// 3 in the command transfer, 4 at the end. Built SEQ_LIVE = 1 the core
// counts so (the Quadra 700 ROM's probe polls it: $4089_8E12); built 0 it
// sets the step only where the sequence stops (the Quadra 800 build).
// tb_esp53c96_seqlive.cpp is this bench with ESP_SEQ_LIVE defined.
static void test_seq_running() {
    printf("the sequence step while a DMA select waits for its CDB\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_STAT, {0x00}), S_in(PH_MIN, {0x00}), S_free()};
    wr(DEST, 0); wr(CMD, 0x01);
    wr(TCM, 0); wr(TCL, 1);
    wr(CMD, 0xc1);
    unsigned seen = 0;                // bit n: step n read while running
    int w = 0;
    while (!top->irq && w < 3000000) {
        seen |= 1u << (peek(SEQ) & 7);
        if ((peek(STAT) & 7) == PH_CMD && top->drq) break;
        clk1(); w++;
    }
    ck("the target asks for the CDB, the chip for its DMA byte", top->drq && !top->irq);
    for (int i = 0; i < 300; i++) { seen |= 1u << (peek(SEQ) & 7); clk1(); }
    unsigned now = peek(SEQ) & 7;
#ifdef ESP_SEQ_LIVE
    ck("step 2 seen once selected (table 8)", seen & 4);
    ckv("step 3 while in the command transfer (table 8)", now, 3);
    ck("never 4 before the end", !(seen & 0x10));
#else
    ckv("step 0 while the sequence runs (set at the stop)", seen, 1);
#endif
    const uint8_t c5[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
    for (int i = 0; i < 5; i++) wr(FIFO, c5[i]);
    runclk(400);
    ckv("the pseudo-DMA byte", pdma(false, SZ_BYTE, 0, nullptr), 0);
    ck("interrupt", wait_int());
    ckv("step 4 at the end either way (table 8)", peek(SEQ) & 7, 4);
    ckv("bus service + function complete", rd(INTR), 0x18);
    ckv("six CDB bytes", (unsigned)T.got.size(), 6);
    wr(CMD, 0x11);
    ck("interrupt", wait_int());
    rd(INTR);
    wr(CMD, 0x12);
    ck("interrupt", wait_int());
    ckv("disconnected", rd(INTR), 0x20);
}

static void test_arbitration() {
    printf("arbitration and selection on the pins\n");
    reset(); init(2, 0x08);
    T.ids = 1 << 1;
    T.script = {S_out(PH_MOUT, 1), S_out(PH_CMD, 6), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    T.hold_bsy_busy = true;               // the bus is busy
    wr(FIFO, 0x80);
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 1);
    wr(CMD, 0x42);
    runclk(200);
    ck("waits for bus free: no BSY of its own", !top->bsy_pull);
    T.hold_bsy_busy = false;
    uint64_t tb = 0, ts = 0;
    for (int i = 0; i < 4000 && !ts; i++) {
        clk1();
        if (!tb && top->bsy_pull) {
            tb = nclk;
            ckv("arbitration: only its own ID bit on the bus", top->db_pull, 0x80);
            ck("ATN not yet", !top->atn_pull);
        }
        if (!ts && top->sel_pull) ts = nclk;
    }
    ck("SEL after BSY", tb && ts > tb);
    ck("arbitration delay 2.4 us: at least 12 units of CCF CLKs (ANSI)", ts - tb >= 12 * 2);
    for (int i = 0; i < 400 && top->db_pull != 0x82; i++) clk1();
    ckv("selection: own ID and target ID", top->db_pull, 0x82);
    ck("ATN with the selection (select with ATN)", top->atn_pull);
    for (int i = 0; i < 4000 && !T.bsy; i++) clk1();
    ck("the target answered with BSY", T.bsy);
    ck("and the chip had released its own BSY (selection, not arbitration)", !top->bsy_pull);
    ck("interrupt", wait_int());
    ckv("step 4", peek(SEQ) & 7, 4);
    ckv("bus service + function complete", rd(INTR), 0x18);
    ck("target saw ATN", T.sel_atn);
    ckv("message byte in MESSAGE OUT", T.got.size() >= 1 ? T.got[0] : 0xee, 0x80);
    ckv("seven bytes", (unsigned)T.got.size(), 7);
    ck("ATN released by the time the CDB went", !L_atn);

    // losing arbitration: a higher ID on the bus
    reset(); init(2, 0x08);
    T.ids = 1 << 1;
    T.script = {S_out(PH_CMD, 6), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    wr(DEST, 1);
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(CFG1, 0x40 | 3);                              // own ID 3
    wr(CMD, 0x41);
    for (int i = 0; i < 4000 && !top->bsy_pull; i++) clk1();
    ext_db = 0x10;                                   // ID 4 arbitrates too
    ext_bsy = true;
    runclk(40);
    ck("lost: SEL never asserted", !top->sel_pull);
    ck("lost: BSY and ID released", !top->bsy_pull && top->db_pull == 0);
    ext_db = 0; ext_bsy = false;
    ck("retries and wins after", wait_int());
    ckv("selection complete", rd(INTR), 0x18);
}

static void test_select_steps() {
    printf("selection sequence steps (tables 8, 9, 11)\n");
    // target changes phase after three of six CDB bytes
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 3), S_in(PH_STAT, {0x02}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0x10 + i);
    wr(DEST, 0); wr(CMD, 0x41);
    ck("interrupt", wait_int());
    ckv("step 3: premature phase change (table 8)", peek(SEQ) & 7, 3);
    ckv("three CDB bytes left in the FIFO", peek(FFLAGS) & 0x1f, 3);
    ckv("bus service + function complete", rd(INTR), 0x18);
    // target never goes to COMMAND
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_in(PH_MIN, {0x07}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, i);
    wr(DEST, 0); wr(CMD, 0x41);
    ck("interrupt", wait_int());
    ckv("step 2: target did not assert command phase (table 8)", peek(SEQ) & 7, 2);
    ckv("MESSAGE IN", peek(STAT) & 7, PH_MIN);
    ckv("bus service + function complete", rd(INTR), 0x18);
    // select with ATN, target goes straight to COMMAND
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_free()};
    for (int i = 0; i < 7; i++) wr(FIFO, i);
    wr(DEST, 0); wr(CMD, 0x42);
    ck("interrupt", wait_int());
    ckv("step 0: target did not assert message out (table 9)", peek(SEQ) & 7, 0);
    ck("ATN still driven (table 9)", top->atn_pull);
    ckv("bus service + function complete", rd(INTR), 0x18);
    // select with ATN3: three message bytes, ATN dropped before the third
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_MOUT, 3), S_out(PH_CMD, 6), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    const uint8_t m3[9] = {0x80, 0x20, 0x05, 0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 9; i++) wr(FIFO, m3[i]);
    wr(DEST, 0); wr(CMD, 0x46);
    ck("interrupt", wait_int());
    ckv("step 4 (table 10)", peek(SEQ) & 7, 4);
    ckv("nine bytes", (unsigned)T.got.size(), 9);
    ck("three in MESSAGE OUT then six in COMMAND",
       T.got_ph.size() == 9 && T.got_ph[2] == PH_MOUT && T.got_ph[3] == PH_CMD);
    ck("ATN released", !top->atn_pull);
    rd(INTR);
}

// select with ATN and stop, then the rest of the message by transfer
// information: ATN stays up through the stop and drops before the ACK
// of the last byte (pp. 31, 33)
static void test_selatns() {
    printf("select with ATN and stop, then a three-byte message out\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_MOUT, 4), S_out(PH_CMD, 6), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    wr(FIFO, 0xc0);
    wr(DEST, 0); wr(CMD, 0x43);
    ck("interrupt", wait_int());
    ckv("step 1 (table 11)", peek(SEQ) & 7, 1);
    ckv("bus service + function complete", rd(INTR), 0x18);
    ck("ATN still asserted after the stop", top->atn_pull);
    ckv("one byte taken", (unsigned)T.got.size(), 1);
    wr(FIFO, 0x01); wr(FIFO, 0x01); wr(FIFO, 0x07);
    wr(CMD, 0x10);
    ck("interrupt", wait_int());
    ckv("bus service: target wants COMMAND", rd(INTR), 0x10);
    ckv("four message bytes in all", (unsigned)T.got.size(), 4);
    ck("ATN was up for bytes 1-3", T.got_atn.size() == 4 && T.got_atn[0] && T.got_atn[1] && T.got_atn[2]);
    ck("and down for the last byte's ACK", T.got_atn.size() == 4 && !T.got_atn[3]);
}

// DMA data phases through the pseudo-DMA port
static void test_dma_in() {
    printf("DMA DATA IN by pseudo-DMA longwords and words\n");
    reset(); init();
    T.ids = 1 << 0;
    std::vector<uint8_t> data;
    for (int i = 0; i < 12; i++) data.push_back(0xa0 + i);
    T.script = {S_out(PH_CMD, 6), S_in(PH_DIN, data), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 12); wr(TCM, 0);
    wr(CMD, 0x90);
    uint32_t a = 0, b = 0, c = 0;
    ckv("longword 1", pdma(true, SZ_LONG, 0, &a), 0);
    ckv("longword 2", pdma(true, SZ_LONG, 0, &b), 0);
    ckv("word", pdma(true, SZ_WORD, 0, &c), 0);
    ckv("bytes 0-3 first byte in D31..24", a, 0xa0a1a2a3);
    ckv("bytes 4-7", b, 0xa4a5a6a7);
    ckv("bytes 8-9 on D31..16", c >> 16, 0xa8a9);
    uint32_t d = 0;
    ckv("byte", pdma(true, SZ_BYTE, 0, &d), 0);
    ckv("byte 10 on D31..24", d >> 24, 0xaa);
    ckv("byte 11", (pdma(true, SZ_BYTE, 0, &d), d >> 24), 0xab);
    ck("interrupt", wait_int());
    ckv("bus service at STATUS (p. 33)", rd(INTR), 0x10);
    ckv("counter at zero", peek(TCL) | peek(TCM) << 8, 0);
    ckv("TC status bit", peek(STAT) & 0x10, 0x10);

    printf("premature end of DATA IN: residual and the last odd byte\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_DIN, {1, 2, 3, 4, 5}), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 8); wr(TCM, 0);
    wr(CMD, 0x90);
    runclk(400);
    ckv("five bytes waiting in the FIFO", peek(FFLAGS) & 0x1f, 5);
    ckv("already counted on ACK, before any DMA (p. 13)", peek(TCL) | peek(TCM) << 8, 3);
    pdma(true, SZ_WORD, 0, &a);
    pdma(true, SZ_WORD, 0, &b);
    ckv("words 1-2, 3-4", (a >> 16) << 16 | (b >> 16), 0x01020304);
    runclk(200);
    ck("DRQ for the residual byte with save-residual clear (p. 26)", top->drq);
    pdma(true, SZ_WORD, 0, &c);
    ckv("residual on the first lane, ones on the second (p. 26)", c >> 16, 0x05ff);
    ck("interrupt", wait_int());
    ckv("bus service", rd(INTR), 0x10);
    ckv("counter: three not received (async data in counts on ACK, p. 13)",
        peek(TCL) | peek(TCM) << 8, 3);
    ckv("TC clear", peek(STAT) & 0x10, 0);

    printf("save residual byte (config 3 bit 2)\n");
    reset(); init();
    wr(CFG3, 0x04);
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_DIN, {9, 8, 7}), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 3); wr(TCM, 0);
    wr(CMD, 0x90);
    pdma(true, SZ_WORD, 0, &a);
    ckv("one word", a >> 16, 0x0908);
    ck("interrupt without DRQ for the residual", wait_int() && !top->drq);
    ckv("the residual byte is left in the FIFO", peek(FFLAGS) & 0x1f, 1);
    ckv("for the CPU to read", rd(FIFO), 7);
    ckv("bus service", rd(INTR), 0x10);
}

// Save residual byte on the way OUT: only an odd count has a residual.
static void test_srb_out() {
    printf("save residual byte, data out: no effect (the Quadra ROM's write)\n");
    uint32_t a = 0;
    // As the ROM does it (smol68k's 53C96 trace): three bytes through the
    // FIFO register to align the source, a DMA count of what is left (13,
    // odd), longs, and the last byte by pseudo-DMA, which takes DREQ
    reset(); init();
    wr(CFG3, 0x04);
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 16), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(CMD, 0x01);
    run(50);                 // the ROM's flush is long done when it writes
    for (int i = 0; i < 3; i++) wr(FIFO, 0x10 + i);
    wr(TCL, 13); wr(TCM, 0);
    wr(CMD, 0x90);
    int r = 0;
    for (int i = 0; i < 3; i++)
        r |= pdma(false, SZ_LONG, (uint32_t)(0x13 + 4 * i) << 24 | (0x14 + 4 * i) << 16 |
                  (0x15 + 4 * i) << 8 | (0x16 + 4 * i), nullptr);
    run(50);
    ck("odd count, last byte: DRQ all the same", top->drq);
    r |= pdma(false, SZ_BYTE, 0x1f << 24, &a);
    ckv("odd count: every DMA byte by pseudo-DMA", r, 0);
    ck("interrupt", wait_int());
    ckv("sixteen bytes after the CDB", (unsigned)T.got.size(), 22);
    ck("in order, the FIFO's three first",
       T.got.size() == 22 && T.got[6] == 0x10 && T.got[9] == 0x13 && T.got[21] == 0x1f);
    rd(INTR);
    // even: 14 bytes, a single byte first, words, then a single byte
    reset(); init();
    wr(CFG3, 0x04);
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 14), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 14); wr(TCM, 0);
    wr(CMD, 0x90);
    r = pdma(false, SZ_BYTE, 0x20 << 24, nullptr);
    for (int i = 0; i < 6; i++) r |= pdma(false, SZ_WORD, (0x21 + 2 * i) << 24 | (0x22 + 2 * i) << 16, nullptr);
    run(50);
    ck("even count, last byte: DRQ", top->drq);
    r |= pdma(false, SZ_BYTE, 0x2d << 24, &a);
    ckv("even count: every byte by pseudo-DMA", r, 0);
    ck("interrupt", wait_int());
    ckv("fourteen bytes after the CDB", (unsigned)T.got.size(), 20);
    ck("the last by pseudo-DMA", T.got.size() == 20 && T.got[19] == 0x2d);
    rd(INTR);
}

static void test_dma_out() {
    printf("DMA DATA OUT by pseudo-DMA, and transfer pad\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 10), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 10); wr(TCM, 0);
    wr(CMD, 0x90);
    ckv("longword", pdma(false, SZ_LONG, 0x11223344, nullptr), 0);
    ckv("longword", pdma(false, SZ_LONG, 0x55667788, nullptr), 0);
    ckv("word", pdma(false, SZ_WORD, 0x99aa0000, nullptr), 0);
    ck("DRQ off at terminal count", !top->drq);
    ck("interrupt", wait_int());
    ckv("bus service", rd(INTR), 0x10);
    ckv("ten bytes after the CDB", (unsigned)T.got.size(), 16);
    ck("in order, first lane first",
       T.got.size() == 16 && T.got[6] == 0x11 && T.got[9] == 0x44 && T.got[15] == 0xaa);
    ckv("good parity on every byte", T.parity_errors, 0);

    // an odd count ended by a word: the count has one byte left, so the
    // word moves only its first byte (doc/esp53c96.md, unverified facts:
    // the model's choice, no document says)
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 9), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 9); wr(TCM, 0);
    wr(CMD, 0x90);
    ckv("longword", pdma(false, SZ_LONG, 0x11223344, nullptr), 0);
    ckv("longword", pdma(false, SZ_LONG, 0x55667788, nullptr), 0);
    ckv("word with one byte left", pdma(false, SZ_WORD, 0x99aa0000, nullptr), 0);
    ck("interrupt", wait_int());
    ckv("bus service", rd(INTR), 0x10);
    ckv("nine bytes after the CDB, not ten", (unsigned)T.got.size(), 15);
    ck("the last is the word's first byte", T.got.size() == 15 && T.got[14] == 0x99);
    ckv("FIFO empty: the second byte never entered", rd(FFLAGS) & 0x1f, 0);

    // transfer pad: the target wants four more bytes than there are
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 4), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0xff);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 4); wr(TCM, 0);
    wr(CMD, 0x98);
    ck("interrupt", wait_int());
    ckv("bus service", rd(INTR), 0x10);
    ck("four null bytes (p. 33)", T.got.size() == 10 && T.got[6] == 0 && T.got[9] == 0);
    ck("pad makes no DMA requests", !top->drq);
}

static void test_message_in_dma() {
    printf("message in by DMA, ACK held; set and reset ATN\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_MIN, {0x04}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 1); wr(TCM, 0);
    wr(CMD, 0x90);
    uint32_t d = 0;
    ckv("the byte by pseudo-DMA", pdma(true, SZ_BYTE, 0, &d), 0);
    ckv("DISCONNECT message", d >> 24, 0x04);
    ck("interrupt", wait_int());
    ckv("function complete (p. 33)", rd(INTR), 0x08);
    ck("ACK left asserted", top->ack_pull);
    wr(CMD, 0x1a);
    runclk(4);
    ck("set ATN", top->atn_pull);
    ck("set ATN: no interrupt", !top->irq);
    wr(CMD, 0x1b);
    runclk(4);
    ck("reset ATN", !top->atn_pull);
    wr(CMD, 0x12);
    ck("message accepted releases ACK", (runclk(4), !top->ack_pull));
    ck("interrupt", wait_int());
    ckv("target went free: disconnect", rd(INTR), 0x20);
    ckv("disconnected: initiator commands are illegal again",
        (wr(CMD, 0x10), wait_int(1000), rd(INTR)), 0x40);
}

static void test_parity() {
    printf("parity checking (config 1 bit 4, p. 24)\n");
    reset(); init();
    wr(CFG1, 0x50 | MY_ID);
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_STAT, {0x00}, 0), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    ckv("no parity error on good bytes", peek(STAT) & 0x20, 0);
    wr(CMD, 0x10);
    runclk(200);
    ck("ATN asserted for the bad byte (p. 32)", top->atn_pull);
    ckv("parity error bit (p. 16)", peek(STAT) & 0x20, 0x20);
    // with checking off, no report
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_STAT, {0x00}, 0), S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(CMD, 0x10);
    runclk(200);
    ckv("checking off: no parity error", peek(STAT) & 0x20, 0);
    ck("checking off: no ATN", !top->atn_pull);
}

static void test_slow_cable() {
    printf("data set-up before ACK (p. 11, p. 24)\n");
    for (int slow = 0; slow < 2; slow++) {
        reset(); init();
        if (slow) wr(CFG1, 0xc0 | MY_ID);
        T.ids = 1 << 0;
        T.script = {S_out(PH_CMD, 6), S_free()};
        for (int i = 0; i < 6; i++) wr(FIFO, 0x5a);
        wr(DEST, 0); wr(CMD, 0x41);
        uint64_t tdata = 0, tack = 0;
        for (int i = 0; i < 200000 && !tack; i++) {
            clk1();
            if (T.st == Target::RX_ACK && !tdata && top->db_pull == 0x5a) tdata = nclk;
            if (tdata && top->ack_pull) tack = nclk;
        }
        char m[80];
        snprintf(m, sizeof m, "%s: data at least %d CLK before ACK", slow ? "slow cable" : "normal", 1 + slow);
        ck(m, tack && tack - tdata >= (uint64_t)(1 + slow));
        snprintf(m, sizeof m, "%s: and not more than %d", slow ? "slow cable" : "normal", 2 + slow);
        ck(m, tack && tack - tdata <= (uint64_t)(2 + slow));
    }
}

static void test_disconnect_and_reset() {
    printf("unexpected disconnect, SCSI reset, phase latch\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_in(PH_DIN, {1, 2}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int(); rd(INTR);
    wr(TCL, 8); wr(TCM, 0);
    wr(CMD, 0x10);           // non-DMA: one byte per command
    wait_int();
    ckv("first byte: bus service", rd(INTR), 0x10);
    rd(FIFO);
    wr(CMD, 0x10);           // the second, after which the target leaves
    ck("interrupt", wait_int());
    ckv("target dropped BSY: disconnect (p. 32)", rd(INTR), 0x20);
    // reset seen on the bus, reporting enabled
    reset(); init();
    wr(CFG1, MY_ID);
    ext_rst = true; runclk(10); ext_rst = false;
    ck("interrupt", wait_int(1000));
    ckv("SCSI reset detected (p. 16)", rd(INTR), 0x80);
    // reset SCSI bus command with reporting enabled: RST loops back
    wr(CMD, 0x03);
    ck("RST driven", top->rst_pull);
    ck("interrupt from the loop-back (table 19 note)", wait_int(5000));
    ckv("reset detected", rd(INTR), 0x80);
    ck("RST released after 130 * CCF CLKs", (runclk(300), !top->rst_pull));
    // phase latch: status keeps the phase of the interrupt
    reset(); init();
    wr(CFG2, 0x40);
    T.ids = 1 << 0;
    // the target gives up on its STATUS byte and moves to MESSAGE IN
    // while the interrupt is pending
    Step st = S_in(PH_STAT, {0});
    st.abandon = 3000;
    T.script = {S_out(PH_CMD, 6), st, S_in(PH_MIN, {0}), S_free()};
    for (int i = 0; i < 6; i++) wr(FIFO, 0);
    wr(DEST, 0); wr(CMD, 0x41);
    wait_int();
    ckv("phase at the interrupt: STATUS", peek(STAT) & 7, PH_STAT);
    run(4000);
    ck("the bus is now in MESSAGE IN", L_msg && L_io && L_cd);
    ckv("status still reports the latched STATUS (p. 25)", peek(STAT) & 7, PH_STAT);
    rd(INTR);
    ckv("reopened by the interrupt read: MESSAGE IN", peek(STAT) & 7, PH_MIN);
}

static void test_pdma_stall() {
    printf("pseudo-DMA: the cycle is held until DRQ, bus error when the chip has stopped\n");
    reset(); init();
    T.ids = 1 << 0;
    T.script = {S_out(PH_CMD, 6), S_out(PH_DOUT, 2), S_in(PH_STAT, {0}), S_in(PH_MIN, {0}), S_free()};
    wr(TCL, 6); wr(TCM, 0);
    wr(DEST, 0); wr(CMD, 0xc1);   // DMA select: the CDB comes by DMA
    top->preq = 1; top->prw = 0; top->psiz = SZ_LONG; top->pdin = 0x00010203;
    int acks = 0;
    for (int i = 0; i < 200 && !acks; i++) { clk1(); acks += top->pack; }
    ckv("before selection: no DRQ, the cycle is held", acks, 0);
    top->preq = 0; clk1();
    ckv("longword 1 of the CDB", pdma(false, SZ_LONG, 0x00010203, nullptr), 0);
    ckv("word 3", pdma(false, SZ_WORD, 0x04050000, nullptr), 0);
    ck("interrupt: CDB taken, target wants data", wait_int());
    ckv("step 4", peek(SEQ) & 7, 4);
    ckv("FIFO empty", peek(FFLAGS) & 0x1f, 0);
    ck("no DRQ after the count", !top->drq);
    ckv("a read now: no DMA, interrupt pending: bus error", pdma(true, SZ_WORD, 0, nullptr), 1);
    rd(INTR);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vesp53c96_tb_top;
    test_registers();
    test_fifo();
    test_commands_illegal();
    test_queue();
    test_rom_sequence();
    test_seq_running();
    test_arbitration();
    test_select_steps();
    test_selatns();
    test_dma_in();
    test_dma_out();
    test_srb_out();
    test_message_in_dma();
    test_parity();
    test_slow_cable();
    test_disconnect_and_reset();
    test_pdma_stall();
    top->final();
    delete top;
#ifdef ESP_SEQ_LIVE
    printf("tb_esp53c96_seqlive: %d checks, %d failed\n", checks, fails);
#else
    printf("tb_esp53c96: %d checks, %d failed\n", checks, fails);
#endif
    return fails ? 1 : 0;
}
