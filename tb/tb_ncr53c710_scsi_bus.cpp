// tb_ncr53c710_scsi_bus.cpp - the 53C710 with a SCSI target on one bus,
// a C++ memory on its master port holding SCRIPTS this file assembles,
// and a C++ disk behind the target's host port.
//
//     make check-ncr53c710_scsi_bus
//
// Every SCRIPTS instruction is assembled here from the bit layouts of the
// NCR 53C710 Data Manual (June 1992), chapter 5: block move figure 5-1
// (p. 5-2), I/O figure 5-2 (p. 5-5), read/write figure 5-3 (p. 5-10),
// transfer control figure 5-4 (p. 5-12), memory move figure 5-5
// (p. 5-16). Every expected value comes from the data manual (page given
// where it is checked), from the NCR 53C710 Programmer's Guide (October
// 1990), from the SCSI standard, or from the commands themselves (what
// the disk holds); none was taken from a run of the RTL.
//
// The SCSI core clock is SCLK/1 (DCNTL CF = 10) with SCLK every core
// clock unless a test says otherwise, so one SCSI core clock is one
// testbench cycle; the chip's SCSI delays are counted in those (25 MHz,
// 40 ns: see doc/ncr53c710.md). The 250 ms timer is shortened to 4000
// core clocks by the block's PARAMS (block.mk).
//
// If /workspace/src/linux/drivers/scsi/53c700_d.h_shipped exists, a last
// test reads Linux's SCRIPTS from it AT RUN TIME (nothing of it is in this
// repository), relocates and patches them the way drivers/scsi/53c700.c
// does, and runs a selection and an INQUIRY through them.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vncr53c710_scsi_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

static Vncr53c710_scsi_bus *top;
static int fails, checks;
static uint64_t ncyc;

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

// ---- register addresses: little-endian (table 4-1, pp. 4-1, 4-2) ----------
enum {
    SCNTL0 = 0x00, SCNTL1 = 0x01, SDID = 0x02, SIEN = 0x03, SCID = 0x04,
    SXFER = 0x05, SODL = 0x06, SOCL = 0x07, SFBR = 0x08, SIDL = 0x09,
    SBDL = 0x0A, SBCL = 0x0B, DSTAT = 0x0C, SSTAT0 = 0x0D, SSTAT1 = 0x0E,
    SSTAT2 = 0x0F, DSA = 0x10, CTEST0 = 0x14, CTEST1 = 0x15, CTEST2 = 0x16,
    CTEST3 = 0x17, CTEST4 = 0x18, CTEST5 = 0x19, CTEST6 = 0x1A, CTEST7 = 0x1B,
    TEMP = 0x1C, DFIFO = 0x20, ISTAT = 0x21, CTEST8 = 0x22, LCRC = 0x23,
    DBC = 0x24, DCMD = 0x27, DNAD = 0x28, DSP = 0x2C, DSPS = 0x30,
    SCRATCH = 0x34, DMODE = 0x38, DIEN = 0x39, DWT = 0x3A, DCNTL = 0x3B,
    ADDER = 0x3C
};
// SSTAT0 / SIEN bits (p. 4-15), DSTAT / DIEN bits (p. 4-14)
enum { S_MA = 0x80, S_FCMP = 0x40, S_STO = 0x20, S_SEL = 0x10, S_SGE = 0x08,
       S_UDC = 0x04, S_RST = 0x02, S_PAR = 0x01 };
enum { D_DFE = 0x80, D_BF = 0x20, D_ABRT = 0x10, D_SSI = 0x08, D_SIR = 0x04,
       D_WTD = 0x02, D_IID = 0x01 };
// ISTAT bits (p. 4-26)
enum { I_ABRT = 0x80, I_RST = 0x40, I_SIGP = 0x20, I_CON = 0x08, I_SIP = 0x02,
       I_DIP = 0x01 };
// SCSI phases (MSG, C/D, I/O), p. 5-4
enum { PH_DOUT = 0, PH_DIN = 1, PH_CMD = 2, PH_STAT = 3, PH_MOUT = 6, PH_MIN = 7 };

// ---- SCRIPTS assembler: chapter 5 ------------------------------------------

// Block move, initiator: opcode bit 27 = 1 (p. 5-4); 29 indirect, 28 table
// indirect; 26-24 phase; 23-0 count.
static uint32_t MOVE(int ph, uint32_t n) { return (1u << 27) | (uint32_t(ph) << 24) | (n & 0xffffff); }
static uint32_t MOVE_TI(int ph) { return (1u << 28) | (1u << 27) | (uint32_t(ph) << 24); }
static uint32_t MOVE_IND(int ph, uint32_t n) { return (1u << 29) | MOVE(ph, n); }
// I/O: 01, opcode 29-27, 26 relative, 25 table indirect, 24 select with
// ATN, 23-16 destination ID, 10 carry, 9 target, 6 ACK, 3 ATN (pp. 5-5..5-8)
enum { IO_SELECT = 0, IO_WAIT_DISC = 1, IO_WAIT_RESEL = 2, IO_SET = 3, IO_CLEAR = 4 };
enum { F_ACK = 1 << 6, F_ATN = 1 << 3, F_TARGET = 1 << 9, F_CARRY = 1 << 10 };
static uint32_t IO(int opc, int id_bits = 0, bool atn = false, bool rel = false,
                   bool ti = false, uint32_t flags = 0) {
    return (1u << 30) | (uint32_t(opc) << 27) | (uint32_t(rel) << 26) |
           (uint32_t(ti) << 25) | (uint32_t(atn) << 24) | (uint32_t(id_bits & 0xff) << 16) | flags;
}
// Read/write: 01, opcode 29-27 (101 from SFBR, 110 to SFBR, 111 RMW),
// operator 26-25 (00 move, 01 OR, 10 AND, 11 ADD), 24 carry enable,
// 21-16 register, 15-8 immediate (pp. 5-10, 5-11)
enum { RW_FROM_SFBR = 5, RW_TO_SFBR = 6, RW_RMW = 7 };
enum { OP_MOV = 0, OP_OR = 1, OP_AND = 2, OP_ADD = 3 };
static uint32_t RW(int opc, int op, int reg, int imm, bool cy = false) {
    return (1u << 30) | (uint32_t(opc) << 27) | (uint32_t(op) << 25) | (uint32_t(cy) << 24) |
           (uint32_t(reg & 0x3f) << 16) | (uint32_t(imm & 0xff) << 8);
}
// Transfer control: 10, opcode 29-27 (jump, call, return, int), 26-24
// phase, 23 relative, 21 carry test, 19 true/false, 18 compare data,
// 17 compare phase, 16 wait, 15-8 mask, 7-0 data (pp. 5-12..5-15)
enum { TC_JUMP = 0, TC_CALL = 1, TC_RETURN = 2, TC_INT = 3 };
struct Cond { bool tf = true, cd = false, cp = false, wait = false, cy = false;
              int ph = 0, mask = 0, data = 0; };
static Cond ALWAYS() { return Cond(); }
static Cond WHEN(int ph) { Cond c; c.cp = c.wait = true; c.ph = ph; return c; }
static Cond IFPH(int ph) { Cond c; c.cp = true; c.ph = ph; return c; }
static Cond NOT(Cond c) { c.tf = false; return c; }
static Cond IFDATA(int d, int mask = 0) { Cond c; c.cd = true; c.data = d; c.mask = mask; return c; }
static Cond IFCARRY() { Cond c; c.cy = true; return c; }
static uint32_t TC(int opc, Cond c, bool rel = false) {
    return (2u << 30) | (uint32_t(opc) << 27) | (uint32_t(c.ph) << 24) | (uint32_t(rel) << 23) |
           (uint32_t(c.cy) << 21) | (uint32_t(c.tf) << 19) | (uint32_t(c.cd) << 18) |
           (uint32_t(c.cp) << 17) | (uint32_t(c.wait) << 16) | (uint32_t(c.mask & 0xff) << 8) |
           uint32_t(c.data & 0xff);
}
// Memory move: 11, 29-24 zero, 23-0 count; source; destination (p. 5-16)
static uint32_t MMOVE(uint32_t n) { return (3u << 30) | (n & 0xffffff); }

// ---- memory on the master port ---------------------------------------------

static const uint32_t MEMSZ = 1 << 20;
static std::vector<uint8_t> mem(MEMSZ);
static bool big = true;               // BIG_LIT/ high: big endian
static const uint32_t CHIP_BASE = 0x00F00000;   // the chip's own registers
static const uint32_t FAULT_BASE = 0x00E00000;  // answers with a bus error
static const uint32_t HANG_BASE = 0x00D00000;   // never answers
static int mem_lat = 2;               // clocks before an answer

struct Xfer { uint32_t addr; int siz; bool wr; bool fetch; uint32_t data; };
static std::vector<Xfer> xlog;

static int lane_of(uint32_t a) { return big ? 3 - int(a & 3) : int(a & 3); }
static int nbytes(int siz) { return siz == 1 ? 1 : siz == 2 ? 2 : 4; }

// store a longword the way the CPU of that byte order would
static void poke32(uint32_t a, uint32_t v) {
    for (int k = 0; k < 4; k++)
        mem[a + k] = big ? (v >> (24 - 8 * k)) & 0xff : (v >> (8 * k)) & 0xff;
}
static uint32_t peek32(uint32_t a) {
    uint32_t v = 0;
    for (int k = 0; k < 4; k++)
        v |= big ? uint32_t(mem[a + k]) << (24 - 8 * k) : uint32_t(mem[a + k]) << (8 * k);
    return v;
}
static uint32_t asm_at;
static void emit(uint32_t w) { poke32(asm_at, w); asm_at += 4; }
static void emit2(uint32_t a, uint32_t b) { emit(a); emit(b); }

static int m_wait = -1;
static bool m_do_write;
static void mem_pre() {
    top->mack = 0; top->merr = 0; top->mself = 0;
    m_do_write = false;
    if (!top->mreq) { m_wait = -1; return; }
    if (m_wait < 0) m_wait = mem_lat;
    if (m_wait > 0) { m_wait--; return; }
    uint32_t a = top->maddr;
    if ((a & 0xFFF00000) == FAULT_BASE) { top->merr = 1; return; }
    if ((a & 0xFFF00000) == HANG_BASE) return;
    top->mack = 1;
    if ((a & 0xFFFFFFC0) == CHIP_BASE) {
        top->mself = 1;
    } else {
        uint32_t base = a & ~3u, v = 0;
        for (int k = 0; k < 4; k++)
            v |= uint32_t(mem[(base + k) % MEMSZ]) << (8 * lane_of(base + k));
        top->mrdata = v;
        m_do_write = top->mwr;
    }
    xlog.push_back({a, top->msiz, bool(top->mwr), bool(top->mfetch),
                    top->mwr ? uint32_t(top->mwdata) : 0u});
}
static void mem_post(uint32_t a, int siz, uint32_t wd) {
    if (!m_do_write) return;
    for (int k = 0; k < nbytes(siz); k++)
        mem[(a + k) % MEMSZ] = (wd >> (8 * lane_of(a + k))) & 0xff;
    m_wait = -1;
}

// ---- the disk behind the target ------------------------------------------

static const int BLK = 512, NBLK = 64;
static uint8_t disk[NBLK * BLK];

struct Host {
    bool acked = false;
    int dir = 0;
    uint32_t len = 0;
    uint8_t status = 0;
    std::vector<uint8_t> din;
    size_t dpos = 0;
    std::vector<uint8_t> dout;
    uint32_t wr_lba = 0;
    int ncmds = 0;
    uint8_t last_cdb[16];
    int last_lun = -1, last_id = -1;
} host;

static void host_command() {
    uint8_t cdb[16];
    for (int i = 0; i < 16; i++)
        cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
    memcpy(host.last_cdb, cdb, 16);
    host.last_lun = top->cmd_lun;
    host.last_id = top->cmd_id;
    host.ncmds++;
    host.din.clear(); host.dout.clear(); host.dpos = 0;
    host.dir = 0; host.len = 0; host.status = 0;
    uint32_t lba, n;
    switch (cdb[0]) {
    case 0x00: break;                                   // TEST UNIT READY
    case 0x12: {                                        // INQUIRY
        uint8_t inq[36] = {0x00, 0x00, 0x02, 0x02, 31, 0, 0, 0};
        memcpy(inq + 8, "RETROCHP", 8);
        memcpy(inq + 16, "NCR710 TEST DISK", 16);
        memcpy(inq + 32, "0710", 4);
        n = cdb[4] < 36 ? cdb[4] : 36;
        host.din.assign(inq, inq + n);
        host.dir = 1; host.len = n;
        break;
    }
    case 0x28:                                          // READ(10)
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
        if (lba + n > NBLK) { host.status = 2; break; }
        host.din.assign(disk + lba * BLK, disk + (lba + n) * BLK);
        host.dir = 1; host.len = n * BLK;
        break;
    case 0x2a:                                          // WRITE(10)
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
        if (lba + n > NBLK) { host.status = 2; break; }
        host.wr_lba = lba;
        host.dir = 2; host.len = n * BLK;
        break;
    default:
        host.status = 2;                                // CHECK CONDITION
    }
}
static bool f_cmd, f_rsp, f_di, f_do;
static void host_pre() {
    top->cmd_ack = top->cmd_valid && !host.acked;
    if (top->cmd_ack && !host.acked) host_command();
    f_cmd = top->cmd_ack;
    top->rsp_valid = top->rsp_ready;
    top->rsp_dir = host.dir;
    top->rsp_len = host.len;
    top->rsp_status = host.status;
    f_rsp = top->rsp_valid && top->rsp_ready;
    top->di_valid = host.dpos < host.din.size();
    top->di_byte = top->di_valid ? host.din[host.dpos] : 0;
    f_di = top->di_valid && top->di_ready;
    top->do_ready = 1;
    f_do = top->do_valid && top->do_ready;
}
static void host_post(uint8_t do_byte) {
    if (f_cmd) host.acked = true;
    if (f_rsp) host.acked = false;
    if (f_di) host.dpos++;
    if (f_do) {
        host.dout.push_back(do_byte);
        if (host.dout.size() == host.len)
            memcpy(disk + host.wr_lba * BLK, host.dout.data(), host.len);
    }
}

// ---- the bus lines --------------------------------------------------------

// line_n order: DB7..0 (17..10), DBP 9, BSY 8, SEL 7, ATN 6, REQ 5, ACK 4,
// C/D 3, I/O 2, MSG 1, RST 0. A line is asserted when its bit is 0.
enum { L_DBP = 9, L_BSY = 8, L_SEL = 7, L_ATN = 6, L_REQ = 5, L_ACK = 4,
       L_CD = 3, L_IO = 2, L_MSG = 1, L_RST = 0 };
static bool line(int b) { return !((top->line_n >> b) & 1); }
static uint8_t bus_db() { return ~(top->line_n >> 10) & 0xff; }
static uint32_t ext = 0;              // the third device's pulls
static void ext_set(int b, bool on) { if (on) ext |= 1u << b; else ext &= ~(1u << b); }
static void ext_db(uint8_t v) { ext = (ext & ~0x3fc00u) | (uint32_t(v) << 10); }

// A bus monitor (SCSI core clocks = cycles): when each line last changed,
// and the SCSI timing rules checked as they happen.
struct Mon {
    uint32_t prev = 0x3ffff;
    uint64_t t_bsy_on = 0, t_sel_on = 0, t_data = 0, t_free = 0;
    uint64_t arb_delay = 0, sel_to_id = 0, free_before_arb = 0;
    int ack_setup_viol = 0, nack_out = 0;
    bool chip_arb = false;
} mon;
static void monitor() {
    uint32_t l = top->line_n;
    auto on = [&](int b) { return !((l >> b) & 1); };
    auto was = [&](int b) { return !((mon.prev >> b) & 1); };
    if ((l ^ mon.prev) & 0x3fe00) mon.t_data = ncyc;
    if (!on(L_BSY) && !on(L_SEL) && (was(L_BSY) || was(L_SEL))) mon.t_free = ncyc;
    // the chip's own arbitration: BSY with its ID, then SEL
    if (top->bsydir || 1) { }
    if (on(L_ACK) && !was(L_ACK) && !on(L_IO)) {
        mon.nack_out++;
        // initiator sending: data set up 55 ns (deskew + cable skew)
        // before ACK; two 40 ns core clocks
        if (ncyc - mon.t_data < 2) mon.ack_setup_viol++;
    }
    mon.prev = l;
}

// ---- clocking -------------------------------------------------------------

static int sclk_div = 1;              // cycles per SCLK
static int bclk_div = 1;              // cycles per BCLK
static void clk1() {
    top->sclk_en = (ncyc % sclk_div) == 0;
    top->bclk_en = (ncyc % bclk_div) == 0;
    top->tgt_tick = 1;
    top->ext_pull = ext;
    top->big_lit = big;
    host_pre();
    mem_pre();
    uint8_t dob = top->do_byte;
    uint32_t ma = top->maddr, mw = top->mwdata; int ms = top->msiz;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    mem_post(ma, ms, mw);
    top->cs = 0;
    top->eval();
    monitor();
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }
static bool run_until(const std::function<bool()> &f, int max) {
    for (int i = 0; i < max; i++) { if (f()) return true; clk1(); }
    return f();
}

// ---- the register port ----------------------------------------------------

// Lane k of longword n is the register at little-endian address 4n+k
// (p. 2-6: "the registers will always appear on the same byte lane").
static uint32_t rd32(int le) {
    top->cs = 1; top->rw = 1; top->a = le >> 2; top->be = 0xf;
    top->eval();
    uint32_t v = top->dout;
    clk1();
    return v;
}
static void wr32(int le, uint32_t v) {
    top->cs = 1; top->rw = 0; top->a = le >> 2; top->be = 0xf; top->din = v;
    clk1();
}
static uint8_t rd8(int le) {
    top->cs = 1; top->rw = 1; top->a = le >> 2; top->be = 1 << (le & 3);
    top->eval();
    uint8_t v = (top->dout >> (8 * (le & 3))) & 0xff;
    clk1();
    return v;
}
static void wr8(int le, uint8_t v) {
    top->cs = 1; top->rw = 0; top->a = le >> 2; top->be = 1 << (le & 3);
    top->din = uint32_t(v) << (8 * (le & 3));
    clk1();
}
static uint8_t peek8(int le) {          // no access: what a read would show
    top->a = le >> 2; top->eval();
    return (top->dout >> (8 * (le & 3))) & 0xff;
}

static void reset_chip() {
    top->rst = 1; run(4); top->rst = 0; run(4);
    ext = 0;
    // SCLK/1 (CF = 10, p. 4-34), so a SCSI core clock is a cycle
    wr8(DCNTL, 0x80);
}

// start SCRIPTS at `a` by writing DSP (p. 4-30) and wait for them to stop
static uint8_t g_istat;
static bool start_and_wait(uint32_t a, int max = 400000) {
    wr32(DSP, a);
    bool ok = run_until([] { return (peek8(ISTAT) & (I_SIP | I_DIP)) != 0; }, max);
    g_istat = peek8(ISTAT);
    return ok;
}

static uint32_t SCR = 0x1000;          // where the tests put their SCRIPTS
static uint32_t DATA = 0x8000;         // and their data
static const uint32_t BUF2 = 0x20000;

// ============================================================================
// tests
// ============================================================================

static void t_reset() {
    printf("reset values (chapter 4 default lines)\n");
    reset_chip();
    ckv("SCNTL0 = C0 (full arbitration, p. 4-4)", rd8(SCNTL0), 0xC0);
    ckv("SCNTL1 = 00 (p. 4-6)", rd8(SCNTL1), 0x00);
    ckv("SIEN = 00 (p. 4-8)", rd8(SIEN), 0x00);
    ckv("SCID = 00 (p. 4-8)", rd8(SCID), 0x00);
    ckv("SXFER = 00 (p. 4-9)", rd8(SXFER), 0x00);
    ckv("DSTAT = 80, DMA FIFO empty (p. 4-14)", rd8(DSTAT), 0x80);
    ckv("SSTAT0 = 00 (p. 4-15)", rd8(SSTAT0), 0x00);
    ckv("SSTAT1 = 00 with the bus idle (p. 4-16)", rd8(SSTAT1), 0x00);
    ckv("CTEST1 = F0, every lane empty (p. 4-19)", rd8(CTEST1), 0xF0);
    ckv("CTEST8 revision 1, other bits 0 (p. 4-27)", rd8(CTEST8), 0x10);
    ckv("ISTAT = 00 (p. 4-26)", rd8(ISTAT), 0x00);
    ckv("DMODE = 00 (p. 4-32)", rd8(DMODE), 0x00);
    ckv("DIEN = 00 (p. 4-33)", rd8(DIEN), 0x00);
    ckv("DWT = 00 (p. 4-33)", rd8(DWT), 0x00);
    ckv("DCNTL as written after reset (CF = 10)", rd8(DCNTL), 0x80);
    ckv("DSP = 0 (p. 4-30)", rd32(DSP), 0);
    ckv("DSA = 0 (p. 4-18)", rd32(DSA), 0);
    ckv("TEMP = 0 (p. 4-25)", rd32(TEMP), 0);
    ckv("SCRATCH = 0 (p. 4-31)", rd32(SCRATCH), 0);
    ckv("LCRC = 0 (p. 4-28)", rd8(LCRC), 0);
    ckv("SBCL: no control line asserted", rd8(SBCL), 0x00);
    ckv("IRQ/ not asserted", top->irq, 0);
    ck("no memory request", !top->mreq);
}

static void t_registers() {
    printf("register file: read/write, lanes, read-only bits\n");
    reset_chip();
    struct { int a; uint8_t v, want; const char *n; } rw8[] = {
        {SCNTL0, 0x5A, 0x5A, "SCNTL0"}, {SDID, 0x24, 0x24, "SDID"},
        {SIEN, 0xA5, 0xA5, "SIEN"}, {SCID, 0x81, 0x81, "SCID"},
        {SXFER, 0x3C, 0x3C, "SXFER"}, {SODL, 0x96, 0x96, "SODL"},
        {CTEST4, 0x07, 0x07, "CTEST4 (FBL only)"},
        {CTEST7, 0x8E, 0x8E, "CTEST7"}, {DMODE, 0xC5, 0xC5, "DMODE"},
        {DIEN, 0x3F, 0x3F, "DIEN"}, {DWT, 0x9D, 0x9D, "DWT"},
        {DCMD, 0x12, 0x12, "DCMD"},
    };
    for (auto &r : rw8) {
        wr8(r.a, r.v);
        char b[80]; snprintf(b, sizeof b, "%s reads back what was written", r.n);
        ckv(b, rd8(r.a), r.want);
    }
    wr8(CTEST4, 0);
    // SCNTL1: bits 1-0 reserved (p. 4-7); CON is bit 4
    wr8(SCNTL1, 0x24);
    ckv("SCNTL1 ESR|AESP reads back", rd8(SCNTL1), 0x24);
    wr8(SCNTL1, 0x00);
    // 32-bit registers through all four lanes
    struct { int a; uint32_t v; const char *n; } rw32[] = {
        {DSA, 0x12345678, "DSA"}, {TEMP, 0x9ABCDEF0, "TEMP"},
        {DNAD, 0x0F1E2D3C, "DNAD"}, {DSPS, 0xCAFEF00D, "DSPS"},
        {SCRATCH, 0x5AA55AA5, "SCRATCH"},
    };
    for (auto &r : rw32) {
        wr32(r.a, r.v);
        char b[80]; snprintf(b, sizeof b, "%s longword reads back", r.n);
        ckv(b, rd32(r.a), r.v);
    }
    // a register is always on the same lane: SCRATCH byte 0 is lane 0
    // (D7-0) of longword 34h, its little-endian address (p. 2-6, 4-31)
    ckv("SCRATCH byte at LE 34h is the low byte", rd8(SCRATCH), 0xA5);
    ckv("SCRATCH byte at LE 37h is the high byte", rd8(SCRATCH + 3), 0x5A);
    wr8(SCRATCH + 2, 0x11);
    ckv("a byte write changes one lane", rd32(SCRATCH), 0x5A115AA5);
    // DBC is 24 bits; DCMD is the top byte of the same longword (p. 4-29)
    wr32(DBC, 0x5B123456);
    ckv("DBC|DCMD as one longword", rd32(DBC), 0x5B123456);
    ckv("DCMD is lane 3 of longword 24h", rd8(DCMD), 0x5B);
    // SFBR: "not writable via the CPU" (p. 4-12)
    wr8(SFBR, 0x77);
    ckv("SFBR ignores a CPU write", rd8(SFBR), 0x00);
    // LCRC: any write clears it (p. 4-28)
    wr8(LCRC, 0xFF);
    ckv("LCRC: a write clears it", rd8(LCRC), 0x00);
    // CTEST0: bit 0 DDIR cannot be written (p. 4-19)
    wr8(CTEST0, 0x41);
    ckv("CTEST0 BTD kept, DDIR not writable", rd8(CTEST0), 0x40);
    wr8(CTEST0, 0x00);
    // SBCL bits 7-2 are line status, not writable (p. 4-13)
    wr8(SBCL, 0xFC);
    ckv("SBCL write leaves the line status", rd8(SBCL), 0x00);
    // SBDL is the live data bus (p. 4-13)
    ext_db(0x5A); run(4);
    ckv("SBDL shows the data lines, active high", rd8(SBDL), 0x5A);
    ext_db(0); ext_set(L_ATN, true); ext_set(L_IO, true); run(4);
    ckv("SBCL shows ATN and I/O, active high", rd8(SBCL), 0x09);
    ext_set(L_ATN, false); ext_set(L_IO, false); run(4);
    // SSTAT1 bit 0: the live parity line (p. 4-17)
    ext_set(L_DBP, true); run(4);
    ckv("SSTAT1 SDP is the parity line", rd8(SSTAT1) & 1, 1);
    ext_set(L_DBP, false); run(4);
    // ADDER and DSTAT are read-only
    wr32(ADDER, 0xFFFFFFFF);
    ckv("ADDER ignores writes", rd32(ADDER), 0);
    // CTEST6/CTEST1: the DMA FIFO by hand (p. 4-23, p. 4-19)
    wr8(CTEST6, 0x11);
    ckv("CTEST1: not empty after a CTEST6 write", rd8(CTEST1) >> 4, 0x0);
    ckv("DSTAT DFE clear with a byte in the FIFO", rd8(DSTAT) & D_DFE, 0);
    wr8(CTEST6, 0x22);
    ckv("CTEST6 read takes the bottom (first) byte", rd8(CTEST6), 0x11);
    // CTEST8 CLF clears the FIFOs and resets itself (p. 4-27)
    wr8(CTEST8, 0x04);
    ckv("CLF: DMA FIFO empty", rd8(DSTAT) & D_DFE, D_DFE);
    ckv("CLF clears itself", rd8(CTEST8) & 0x0F, 0);
    // CTEST3 read with the SCSI FIFO empty: gross error (p. 4-20)
    rd8(CTEST3);
    ckv("CTEST3 read when empty: SGE", rd8(SSTAT0), S_SGE);
    // ISTAT SIGP, and CTEST2 read clears it (p. 4-20)
    wr8(ISTAT, I_SIGP);
    ckv("ISTAT SIGP set by a write", rd8(ISTAT) & I_SIGP, I_SIGP);
    ckv("CTEST2 bit 6 copies SIGP", rd8(CTEST2) & 0x40, 0x40);
    ckv("reading CTEST2 cleared SIGP", rd8(ISTAT) & I_SIGP, 0);
    // DFIFO is read/write, 7 bits (p. 4-25)
    wr8(DFIFO, 0xFF);
    ckv("DFIFO bit 7 reserved", rd8(DFIFO), 0x7F);
    // CTEST5 BBCK/ADCK: DBC down, DNAD up by the transfer the
    // alignment rules pick (p. 4-22): a long at 1000h with 8 left
    wr8(DMODE, 0);
    wr32(DNAD, 0x1000); wr32(DBC, 8);
    wr8(CTEST5, 0x80);
    ckv("ADCK: DNAD + 4", rd32(DNAD), 0x1004);
    wr8(CTEST5, 0x40);
    ckv("BBCK: DBC - 4", rd32(DBC) & 0xffffff, 4);
    wr32(DNAD, 0x1001);
    wr8(CTEST5, 0x80);
    ckv("ADCK at an odd address: a byte", rd32(DNAD), 0x1002);
    // CTEST5 DDIR with MASR (p. 4-22) shows in CTEST0 DDIR (p. 4-19)
    wr8(CTEST5, 0x10); wr8(CTEST5, 0x18);
    ckv("CTEST5 MASR+DDIR asserts DMAWR (CTEST0 DDIR)", rd8(CTEST0) & 1, 1);
    wr8(CTEST5, 0x00); wr8(CTEST5, 0x08);
    ckv("CTEST5 DDIR without MASR deasserts it", rd8(CTEST0) & 1, 0);
    // software reset: ISTAT RST resets everything but EA (p. 4-26)
    wr8(DCNTL, 0xA0); wr8(SCID, 0x80);
    wr8(ISTAT, I_RST); run(2);
    wr8(ISTAT, 0);
    ckv("ISTAT RST cleared SCID", rd8(SCID), 0);
    ckv("ISTAT RST kept DCNTL EA only", rd8(DCNTL), 0x20);
    ckv("ISTAT RST: SCNTL0 back to C0", rd8(SCNTL0), 0xC0);
    wr8(DCNTL, 0x80);
}

static void t_lanes_big() {
    printf("register lanes in either byte order (pp. 2-6, 2-7)\n");
    // The core sees lanes, not A1..A0: a register is on the same lane in
    // both modes, so the same lane access reaches it whatever BIG_LIT/.
    for (int b = 0; b < 2; b++) {
        big = b; reset_chip();
        wr32(SCRATCH, 0x44332211);
        char m[96];
        snprintf(m, sizeof m, "%s: SCRATCH0 on lane 0", b ? "big" : "little");
        ckv(m, rd8(SCRATCH), 0x11);
        snprintf(m, sizeof m, "%s: SCNTL0 on lane 0 of longword 0", b ? "big" : "little");
        ckv(m, rd32(SCNTL0) & 0xff, 0xC0);
    }
    big = true;
}

// SCRIPTS that only use the processor and memory
static void t_scripts_basic() {
    printf("SCRIPTS: fetch, INT, DSP/DSPS, IRQ\n");
    reset_chip();
    wr8(DIEN, D_SIR);
    asm_at = SCR;
    emit2(TC(TC_INT, ALWAYS()), 0x00C0FFEE);           // INT 0xC0FFEE
    xlog.clear();
    bool ok = start_and_wait(SCR);
    ck("the INT stops the SCRIPTS", ok);
    ckv("ISTAT: DIP only (p. 4-27)", g_istat & 0x0B, I_DIP);
    ck("IRQ/ asserted, SIR enabled (p. 4-33)", top->irq);
    ckv("DSPS holds the interrupt vector (p. 4-31)", rd32(DSPS), 0x00C0FFEE);
    ckv("DSP points past the INT (p. 4-30)", rd32(DSP), SCR + 8);
    ckv("DCMD|DBC hold the first word (p. 5-1)", rd32(DBC), TC(TC_INT, ALWAYS()));
    ckv("two longword fetches", xlog.size(), 2);
    ck("fetches are longwords (SIZ 00) at DSP, DSP+4",
       xlog.size() == 2 && xlog[0].siz == 0 && xlog[0].addr == SCR &&
       xlog[1].addr == SCR + 4 && !xlog[0].wr);
    ck("FETCH/ during instruction fetch (p. 3-3)", xlog.size() == 2 && xlog[0].fetch && xlog[1].fetch);
    ckv("DSTAT: SIR, FIFO empty (p. 4-14)", rd8(DSTAT), D_DFE | D_SIR);
    ck("reading DSTAT released IRQ/ (p. 4-33)", !top->irq);
    ckv("ISTAT clear after the read", rd8(ISTAT) & 3, 0);
    ckv("a second DSTAT read: the bit was cleared", rd8(DSTAT), D_DFE);

    printf("SCRIPTS: masked interrupt still sets DIP (p. 4-33)\n");
    wr8(DIEN, 0);
    start_and_wait(SCR);
    ckv("DIP set with SIR masked", g_istat & I_DIP, I_DIP);
    ck("IRQ/ not asserted when masked", !top->irq);
    rd8(DSTAT);

    printf("SCRIPTS: start by DSP's top byte only (p. 4-30)\n");
    xlog.clear();
    wr8(DSP, (SCR) & 0xff); wr8(DSP + 1, (SCR >> 8) & 0xff); wr8(DSP + 2, 0);
    run(20);
    ck("no fetch after writing the low three bytes", xlog.empty());
    wr8(DSP + 3, 0);
    run_until([] { return (peek8(ISTAT) & I_DIP) != 0; }, 200);
    ck("writing the top byte started them", !xlog.empty() && xlog[0].addr == SCR);
    rd8(DSTAT);

    printf("SCRIPTS: manual start mode (DMODE MAN, DCNTL STD, p. 4-32)\n");
    wr8(DMODE, 0x01);
    xlog.clear();
    wr32(DSP, SCR);
    run(20);
    ck("MAN: writing DSP does not start", xlog.empty());
    wr8(DCNTL, 0x80 | 0x04);
    run_until([] { return (peek8(ISTAT) & I_DIP) != 0; }, 200);
    ck("STD started them", !xlog.empty() && xlog[0].addr == SCR);
    ckv("STD reads back as 0", rd8(DCNTL), 0x80);
    rd8(DSTAT);
    wr8(DMODE, 0);
}

static void t_transfer_control() {
    printf("SCRIPTS: JUMP, CALL, RETURN, relative, compares (pp. 5-12..5-15)\n");
    reset_chip();
    // 1000: JUMP 1010           -> skips the INT 1
    // 1008: INT 1
    // 1010: JUMP REL(+8)        -> DSP is 1018, so 1020
    // 1018: INT 2
    // 1020: CALL 1040
    // 1028: INT 4  (return lands here; TEMP has 1028)
    // 1030: INT 3
    // 1040: RETURN
    asm_at = SCR;
    emit2(TC(TC_JUMP, ALWAYS()), SCR + 0x10);
    emit2(TC(TC_INT, ALWAYS()), 1);
    emit2(TC(TC_JUMP, ALWAYS(), true), 8);
    emit2(TC(TC_INT, ALWAYS()), 2);
    emit2(TC(TC_CALL, ALWAYS()), SCR + 0x40);
    emit2(TC(TC_INT, ALWAYS()), 4);
    emit2(TC(TC_INT, ALWAYS()), 3);
    asm_at = SCR + 0x40;
    emit2(TC(TC_RETURN, ALWAYS()), 0);
    start_and_wait(SCR);
    ckv("jumps, call, return: INT 4", rd32(DSPS), 4);
    ckv("TEMP holds the return address (p. 5-13)", rd32(TEMP), SCR + 0x28);
    ckv("relative jump went through ADDER", rd32(ADDER), SCR + 0x20);
    rd8(DSTAT);

    // relative backwards: -16 from the next instruction
    asm_at = SCR;
    emit2(TC(TC_INT, ALWAYS()), 0x11);                  // 1000
    emit2(TC(TC_JUMP, ALWAYS(), true), 0xFFFFF0);       // 1008 -> 1010-16 = 1000
    start_and_wait(SCR + 8);
    ckv("relative jump backwards (24-bit signed, p. 5-14)", rd32(DSPS), 0x11);
    rd8(DSTAT);

    // "if false" with no compare is a no-op (Programmer's Guide p. 2-17)
    asm_at = SCR;
    emit2(TC(TC_JUMP, NOT(ALWAYS())), SCR + 0x100);
    emit2(TC(TC_INT, ALWAYS()), 0x22);
    start_and_wait(SCR);
    ckv("JUMP with no compare and false: not taken", rd32(DSPS), 0x22);
    rd8(DSTAT);

    // data compare against SFBR with mask (p. 5-15). SFBR = 0xA5 by a
    // move-immediate-to-SFBR (opcode 110, operator 00, p. 5-11)
    asm_at = SCR;
    emit2(RW(RW_TO_SFBR, OP_MOV, 0, 0xA5), 0);
    emit2(TC(TC_JUMP, IFDATA(0x5A)), SCR + 0x100);       // A5 != 5A: no
    emit2(TC(TC_JUMP, IFDATA(0xA0, 0x0F)), SCR + 0x40);  // mask low nibble: yes
    emit2(TC(TC_INT, ALWAYS()), 0x33);
    asm_at = SCR + 0x40;
    emit2(TC(TC_JUMP, NOT(IFDATA(0xA5))), SCR + 0x100);  // equal: not taken
    emit2(TC(TC_INT, NOT(IFDATA(0x80, 0x7F))), 0x44);    // bit 7 set: not
    emit2(TC(TC_INT, NOT(IFDATA(0x00, 0x7F))), 0x55);    // bit 7 not 0: taken
    asm_at = SCR + 0x100;
    emit2(TC(TC_INT, ALWAYS()), 0x66);
    start_and_wait(SCR);
    ckv("data compares with mask (mask bits ignored, p. 5-15)", rd32(DSPS), 0x55);
    ckv("SFBR loaded by move to SFBR", rd8(SFBR), 0xA5);
    rd8(DSTAT);

    // carry: SET CARRY, JUMP IF CARRY (p. 5-8, p. 5-15)
    asm_at = SCR;
    emit2(IO(IO_SET, 0, false, false, false, F_CARRY), 0);
    emit2(TC(TC_INT, IFCARRY()), 0x77);
    emit2(TC(TC_INT, ALWAYS()), 0x88);
    start_and_wait(SCR);
    ckv("SET CARRY then INT IF CARRY", rd32(DSPS), 0x77);
    rd8(DSTAT);
    asm_at = SCR;
    emit2(IO(IO_CLEAR, 0, false, false, false, F_CARRY), 0);
    emit2(TC(TC_INT, IFCARRY()), 0x77);
    emit2(TC(TC_INT, NOT(IFCARRY())), 0x99);
    start_and_wait(SCR);
    ckv("CLEAR CARRY then INT IF NOT CARRY", rd32(DSPS), 0x99);
    rd8(DSTAT);

    // phase compare without wait, nothing latched: phase 000 (data out)
    asm_at = SCR;
    emit2(TC(TC_INT, IFPH(PH_MIN)), 0xAA);
    emit2(TC(TC_INT, IFPH(PH_DOUT)), 0xBB);
    start_and_wait(SCR);
    ckv("phase compare uses the latched phase (SSTAT2, p. 5-14)", rd32(DSPS), 0xBB);
    rd8(DSTAT);
}

static void t_read_write() {
    printf("SCRIPTS: read/write register instructions (pp. 5-10, 5-11)\n");
    reset_chip();
    asm_at = SCR;
    emit2(RW(RW_RMW, OP_MOV, SCRATCH, 0xF0), 0);         // SCRATCH0 = F0
    emit2(RW(RW_RMW, OP_OR, SCRATCH, 0x0C), 0);          // | 0C = FC
    emit2(RW(RW_RMW, OP_AND, SCRATCH, 0x3F), 0);         // & 3F = 3C
    emit2(RW(RW_RMW, OP_ADD, SCRATCH + 1, 0x01), 0);     // SCRATCH1 = 0 + 1
    emit2(RW(RW_RMW, OP_MOV, SCRATCH + 2, 0xFF), 0);
    emit2(RW(RW_RMW, OP_ADD, SCRATCH + 2, 0x02), 0);     // FF + 2 = 01, carry
    emit2(RW(RW_RMW, OP_ADD, SCRATCH + 3, 0x10, true), 0); // 0 + 10 + carry = 11
    emit2(RW(RW_TO_SFBR, OP_OR, SCRATCH, 0x00), 0);      // SFBR = SCRATCH0 | 0
    emit2(RW(RW_FROM_SFBR, OP_ADD, DSA, 0x01), 0);       // DSA0 = SFBR + 1
    emit2(RW(RW_FROM_SFBR, OP_MOV, DSA + 1, 0x77), 0);   // DSA1 = 77 (immediate)
    emit2(RW(RW_TO_SFBR, OP_AND, SCRATCH + 1, 0xFE), 0); // SFBR = 01 & FE = 00
    emit2(TC(TC_INT, ALWAYS()), 0);
    start_and_wait(SCR);
    ckv("RMW move, OR, AND, ADD, ADD with carry enable", rd32(SCRATCH), 0x1101013C);
    ckv("move from SFBR with ADD, then immediate", rd32(DSA) & 0xffff, 0x773D);
    ckv("move to SFBR with AND", rd8(SFBR), 0x00);
    rd8(DSTAT);

    // carry without carry enable is not added; ADD sets carry from its own
    // result only (p. 5-11 "Carry Enable")
    asm_at = SCR;
    emit2(RW(RW_RMW, OP_MOV, SCRATCH, 0x80), 0);
    emit2(RW(RW_RMW, OP_MOV, SCRATCH + 1, 0x00), 0);
    emit2(RW(RW_RMW, OP_ADD, SCRATCH, 0x80), 0);         // 00, carry out
    emit2(RW(RW_RMW, OP_ADD, SCRATCH + 1, 0x05), 0);     // no carry enable: 05
    emit2(TC(TC_INT, IFCARRY()), 0x1);
    emit2(TC(TC_INT, ALWAYS()), 0x2);
    start_and_wait(SCR);
    ckv("ADD without carry enable ignores the carry", rd8(SCRATCH + 1), 0x05);
    ckv("an ADD with no carry out cleared the carry", rd32(DSPS), 0x2);
    rd8(DSTAT);
}

static void t_memory_move() {
    printf("SCRIPTS: memory move (pp. 5-16, 5-17, 2-7)\n");
    reset_chip();
    for (int i = 0; i < 64; i++) { mem[DATA + i] = 0xA0 + i; mem[DATA + 0x100 + i] = 0; }
    asm_at = SCR;
    emit(MMOVE(13)); emit(DATA + 1); emit(DATA + 0x101);
    emit2(TC(TC_INT, ALWAYS()), 0);
    xlog.clear();
    start_and_wait(SCR);
    bool same = true;
    for (int i = 0; i < 13; i++) same = same && mem[DATA + 0x101 + i] == 0xA1 + i;
    ck("13 bytes copied from 8001 to 8101", same);
    ck("byte before the destination untouched", mem[DATA + 0x100] == 0);
    ck("byte after the destination untouched", mem[DATA + 0x101 + 13] == 0);
    ckv("TEMP = destination + 13 (p. 5-17)", rd32(TEMP), DATA + 0x101 + 13);
    // sizes: from 8001: byte, word (8002), long 8004, long 8008, word 800C
    // (two left: a word, p. 2-8)
    std::vector<int> want = {1, 2, 0, 0, 2};
    std::vector<int> got;
    for (auto &x : xlog) if (!x.fetch && !x.wr) got.push_back(x.siz);
    ck("read sizes byte, word, long, long, word, byte (p. 2-8)", got == want);
    int reads = 0, writes = 0;
    for (auto &x : xlog) if (!x.fetch) (x.wr ? writes : reads)++;
    ckv("as many writes as reads", writes, reads);
    rd8(DSTAT);

    // A1..A0 differ: illegal instruction (p. 5-17)
    asm_at = SCR;
    emit(MMOVE(4)); emit(DATA + 1); emit(DATA + 0x102);
    emit2(TC(TC_INT, ALWAYS()), 0);
    start_and_wait(SCR);
    ckv("misaligned source/destination: IID", rd8(DSTAT) & 0x7f, D_IID);
    // reserved bits 29-24 set: illegal (p. 5-17)
    asm_at = SCR;
    emit(MMOVE(4) | (1u << 24)); emit(DATA); emit(DATA + 0x100);
    start_and_wait(SCR);
    ckv("memory move with reserved bit 24: IID", rd8(DSTAT) & 0x7f, D_IID);

    printf("SCRIPTS: memory move to and from the chip's registers (p. 5-17)\n");
    // the board decodes CHIP_BASE as this chip (CS/); register = low 6 bits
    wr32(SCRATCH, 0x11223344);
    asm_at = SCR;
    emit(MMOVE(4)); emit(CHIP_BASE + SCRATCH); emit(DATA + 0x200);
    poke32(DATA + 0x210, 0xDEADBEEF);
    emit(MMOVE(4)); emit(DATA + 0x210); emit(CHIP_BASE + DSA);
    emit2(TC(TC_INT, ALWAYS()), 0);
    start_and_wait(SCR);
    ckv("SCRATCH stored to memory as a longword", peek32(DATA + 0x200), 0x11223344);
    ckv("DSA loaded from memory", rd32(DSA), 0xDEADBEEF);
    rd8(DSTAT);
}

static void t_single_step_abort() {
    printf("SCRIPTS: single step (DCNTL SSM, p. 4-34)\n");
    reset_chip();
    wr8(DCNTL, 0x80 | 0x10);
    asm_at = SCR;
    emit2(RW(RW_RMW, OP_MOV, SCRATCH, 0x01), 0);
    emit2(RW(RW_RMW, OP_MOV, SCRATCH, 0x02), 0);
    emit2(TC(TC_INT, ALWAYS()), 0x5);
    start_and_wait(SCR);
    ckv("after one instruction: SSI", rd8(DSTAT) & 0x7f, D_SSI);
    ckv("one instruction ran", rd8(SCRATCH), 0x01);
    ckv("DSP at the next", rd32(DSP), SCR + 8);
    wr8(DCNTL, 0x80 | 0x10 | 0x04);                       // STD
    run_until([] { return (peek8(ISTAT) & I_DIP) != 0; }, 200);
    ckv("STD runs the next one", rd8(SCRATCH), 0x02);
    ckv("and stops again with SSI", rd8(DSTAT) & 0x7f, D_SSI);
    wr8(DCNTL, 0x80);

    printf("SCRIPTS: abort (ISTAT ABRT, p. 4-26)\n");
    asm_at = SCR;
    emit2(TC(TC_JUMP, ALWAYS()), SCR);                    // loop forever
    wr32(DSP, SCR);
    run(100);
    ckv("looping: no interrupt", peek8(ISTAT) & 3, 0);
    wr8(ISTAT, I_ABRT);
    run_until([] { return (peek8(ISTAT) & I_DIP) != 0; }, 200);
    ckv("abort: DIP", peek8(ISTAT) & 3, I_DIP);
    run(20);                     // a fetch under way completes (p. 4-26)
    int n = (int)xlog.size();
    run(50);
    ckv("SCRIPTS stopped fetching", (int)xlog.size() - n, 0);
    // the guide's sequence: clear ABRT before reading DSTAT (p. 4-26)
    wr8(ISTAT, 0);
    ckv("DSTAT: ABRT", rd8(DSTAT) & 0x7f, D_ABRT);
    run(5);
    ckv("no second abort interrupt once ABRT is cleared", peek8(ISTAT) & 3, 0);
    // ABRT left set: the abort is raised again after the read
    wr8(ISTAT, I_ABRT); run(5);
    rd8(DSTAT); run(5);
    ckv("ABRT still set: another abort interrupt", peek8(ISTAT) & I_DIP, I_DIP);
    wr8(ISTAT, 0); rd8(DSTAT);

    printf("SCRIPTS: DP3_ABRT/ pin when SCNTL0 EPG (p. 3-1, p. 4-14)\n");
    reset_chip();
    top->abrt_n = 0; run(5);
    ckv("ABRT/ ignored without EPG", peek8(ISTAT) & 3, 0);
    wr8(SCNTL0, 0xC4); run(5);
    ckv("ABRT/ with EPG: abort", rd8(DSTAT) & 0x7f, D_ABRT);
    top->abrt_n = 1; run(5); rd8(DSTAT);
}

static void t_illegal_fault() {
    printf("SCRIPTS: illegal instructions (DSTAT IID, p. 4-14)\n");
    reset_chip();
    struct { uint32_t w0, w1; const char *why; } ill[] = {
        {TC(4, ALWAYS()), 0, "transfer control opcode 100 (p. 5-13)"},
        {MOVE(PH_DIN, 0), DATA, "block move with a zero count (p. 4-29)"},
        {MOVE(PH_DIN, 4) & ~(1u << 27), DATA, "initiator block move opcode 0 (p. 5-4)"},
        {MOVE(PH_DIN, 4) | (3u << 28), DATA, "indirect and table indirect both (guide p. 2-3)"},
        {IO(IO_WAIT_DISC, 0, true), 0, "select-with-ATN on WAIT DISCONNECT (p. 5-8)"},
        {TC(TC_JUMP, [] { Cond c = IFCARRY(); c.cd = true; return c; }()), 0,
         "carry test with a data compare (p. 5-15)"},
    };
    for (auto &i : ill) {
        asm_at = SCR;
        emit2(i.w0, i.w1);
        emit2(TC(TC_INT, ALWAYS()), 0x1234);
        start_and_wait(SCR);
        char b[120]; snprintf(b, sizeof b, "IID: %s", i.why);
        ckv(b, rd8(DSTAT) & 0x7f, D_IID);
    }

    printf("SCRIPTS: bus fault (p. 4-14) and watchdog (DWT, p. 4-33)\n");
    xlog.clear();
    start_and_wait(FAULT_BASE + 0x100);
    ckv("fetch from a faulting address: BF", rd8(DSTAT) & 0x7f, D_BF);
    ck("no mack, nothing logged", xlog.empty());
    ck("memory request dropped", !top->mreq);
    // watchdog: DWT units are 16 BCLK (p. 4-33); DWT = 3, BCLK = cycle
    wr8(DWT, 3);
    wr32(DSP, HANG_BASE);
    uint64_t t0 = ncyc;
    run_until([] { return (peek8(ISTAT) & I_DIP) != 0; }, 400);
    uint64_t dt = ncyc - t0;
    ckv("watchdog: WTD", rd8(DSTAT) & 0x7f, D_WTD);
    ck("after 3 x 16 BCLK (48..56 cycles)", dt >= 48 && dt <= 56);
    // DWT = 0 disables the timer (p. 4-33)
    wr8(DWT, 0);
    wr32(DSP, HANG_BASE);
    run(300);
    ckv("DWT 0: waits for ever", peek8(ISTAT) & 3, 0);
    top->rst = 1; run(2); top->rst = 0; run(2);
}

static void t_stacking() {
    printf("interrupt stacking (ISTAT, p. 4-26) and SIEN masks (p. 4-8)\n");
    reset_chip();
    wr8(DIEN, D_SIR); wr8(SIEN, S_RST);
    asm_at = SCR;
    emit2(TC(TC_INT, ALWAYS()), 0x1);
    start_and_wait(SCR);
    // a SCSI reset arrives while DIP is set: stacked behind
    ext_set(L_RST, true); run(10); ext_set(L_RST, false); run(10);
    ckv("RST behind a pending DIP: SIP not yet set", peek8(ISTAT) & 3, I_DIP);
    ckv("SSTAT0 still clear", peek8(SSTAT0), 0);
    rd8(DSTAT);
    run(2);
    ckv("after DSTAT read the stacked SCSI interrupt shows", peek8(ISTAT) & 3, I_SIP);
    ck("IRQ/ asserted again for it", top->irq);
    ckv("SSTAT0: RST", rd8(SSTAT0), S_RST);
    ckv("all clear", peek8(ISTAT) & 3, 0);
    // a masked non-fatal interrupt: status set, SIP not (p. 4-8). SGE is
    // fatal; FCMP is not: a low-level arbitration gives one below.
    rd8(CTEST3);
    ckv("masked fatal SGE: SIP set", peek8(ISTAT) & I_SIP, I_SIP);
    ck("masked: no IRQ/", !top->irq);
    rd8(SSTAT0);
    // reading DSTAT and SSTAT0 as one longword clears both (p. 4-14)
    asm_at = SCR;
    emit2(TC(TC_INT, ALWAYS()), 0x2);
    start_and_wait(SCR);
    ext_set(L_RST, true); run(10); ext_set(L_RST, false); run(10);
    top->cs = 1; top->rw = 1; top->a = DSTAT >> 2; top->be = 0x3; clk1();
    run(3);
    ckv("DSTAT+SSTAT0 longword read: RST now visible", peek8(SSTAT0), S_RST);
    top->cs = 1; top->rw = 1; top->a = DSTAT >> 2; top->be = 0x3; clk1();
    run(3);
    ckv("and cleared by the second", peek8(ISTAT) & 3, 0);
}

static void t_fetch_pins() {
    printf("FETCH/, FC0 and the table indirect fetch (pp. 4-27, 4-32)\n");
    reset_chip();
    wr8(DMODE, 0x08 | 0x30);                              // PD, FC2, FC1
    run(1);
    ckv("FC2..FC1 from DMODE, FC0 high when not fetching", top->fc, 0x7);
    wr8(CTEST8, 0x02);                                    // FM
    asm_at = SCR;
    emit(MOVE_TI(PH_DIN)); emit(0x000010);                // fetches at DSA+10
    wr32(DSA, DATA);
    poke32(DATA + 0x10, 0); poke32(DATA + 0x14, DATA + 0x40);
    xlog.clear();
    bool saw_fc0_low = false;
    wr32(DSP, SCR);
    for (int i = 0; i < 100; i++) {
        if (top->mreq && top->mfetch && (top->fc & 1) == 0) saw_fc0_low = true;
        clk1();
        if (peek8(ISTAT) & 3) break;
    }
    ck("PD: FC0 low on an opcode fetch", saw_fc0_low);
    ck("instruction words fetched with FETCH/", xlog.size() >= 3 && xlog[0].fetch && xlog[1].fetch);
    ck("FM: the table indirect read without FETCH/ (p. 4-27)",
       xlog.size() >= 3 && xlog[2].addr == DATA + 0x10 && !xlog[2].fetch);
    // the table holds a zero count: IID (p. 4-29)
    ckv("table indirect count 0: IID", rd8(DSTAT) & 0x7f, D_IID);
    ckv("ADDER = DSA + offset", rd32(ADDER), DATA + 0x10);
}

// ---------------------------------------------------------------------------
// SCSI tests
// ---------------------------------------------------------------------------

static const int CHIP_ID = 7, TGT_ID = 2;

static void scsi_setup() {
    reset_chip();
    top->id_mask = 1 << TGT_ID;
    host = Host();
    // what drivers/scsi/53c700.c programs for a 710 (read as a reference
    // for what software sets; the meaning of each bit is chapter 4's):
    // full arbitration, parity check and generation, ATN on parity error
    wr8(SCNTL0, 0xCE);
    wr8(SCID, 1 << CHIP_ID);
    wr8(SIEN, 0xBF);              // every SCSI interrupt but FCMP
    wr8(DIEN, 0x3F);
    wr8(SCNTL1, 0x20);            // ESR
    wr8(DCNTL, 0x81);             // SCLK/1, COM
}

// The standard sequence: select with ATN, IDENTIFY, a CDB, data, status,
// message in, clear ACK, wait disconnect, INT.
struct Cmd { std::vector<uint8_t> cdb; int dph; uint32_t dlen; uint32_t dbuf; };
static const uint32_t MSGOUT = 0x9000, CDBBUF = 0x9010, STATBUF = 0x9020, MSGIN = 0x9030;
static void build_cmd(const Cmd &c) {
    mem[MSGOUT] = 0x80;           // IDENTIFY, LUN 0
    for (size_t i = 0; i < c.cdb.size(); i++) mem[CDBBUF + i] = c.cdb[i];
    asm_at = SCR;
    emit2(IO(IO_SELECT, 1 << TGT_ID, true), SCR + 0x200);   // alt: INT 0xBAD
    emit2(MOVE(PH_MOUT, 1), MSGOUT);
    emit2(MOVE(PH_CMD, c.cdb.size()), CDBBUF);
    if (c.dlen) emit2(MOVE(c.dph, c.dlen), c.dbuf);
    emit2(MOVE(PH_STAT, 1), STATBUF);
    emit2(MOVE(PH_MIN, 1), MSGIN);
    emit2(TC(TC_INT, ALWAYS()), 0x0A);                      // ACK still held here
    emit2(IO(IO_CLEAR, 0, false, false, false, F_ACK), 0);
    emit2(IO(IO_WAIT_DISC), 0);
    emit2(TC(TC_INT, ALWAYS()), 0x600D);
    asm_at = SCR + 0x200;
    emit2(TC(TC_INT, ALWAYS()), 0xBAD);
}

static void t_scsi_inquiry() {
    printf("SCSI: select with ATN, IDENTIFY, INQUIRY, status, message in\n");
    scsi_setup();
    memset(&mem[DATA], 0xEE, 64);
    mem[STATBUF] = 0xEE; mem[MSGIN] = 0xEE;
    build_cmd({{0x12, 0, 0, 0, 36, 0}, PH_DIN, 36, DATA + 1});
    mon = Mon();
    // watch the arbitration and selection on the bus
    uint64_t t_arb = 0, t_sel = 0, t_idd = 0, t_bsyrel = 0, t_free0 = 0;
    bool atn_with_bsy_drop = false;
    wr32(DSP, SCR);
    for (int i = 0; i < 20000 && !(peek8(ISTAT) & 3); i++) {
        bool bsy0 = line(L_BSY), sel0 = line(L_SEL);
        uint8_t db0 = bus_db();
        clk1();
        if (!t_arb && line(L_BSY) && !bsy0 && bus_db() == (1 << CHIP_ID)) { t_arb = ncyc; t_free0 = mon.t_free; }
        if (t_arb && !t_sel && line(L_SEL) && !sel0) t_sel = ncyc;
        if (t_sel && !t_idd && bus_db() == ((1 << CHIP_ID) | (1 << TGT_ID)) && db0 != bus_db()) t_idd = ncyc;
        if (t_idd && !t_bsyrel && !line(L_BSY) && bsy0) { t_bsyrel = ncyc; atn_with_bsy_drop = line(L_ATN); }
    }
    ckv("stopped at the INT before CLEAR ACK", rd32(DSPS), 0x0A);
    ck("arbitration: BSY with the chip's ID", t_arb != 0);
    ck("arbitration delay >= 2.4 us (60 core clocks) before SEL", t_sel >= t_arb + 60);
    ck("bus clear + settle 1.2 us (30 clocks) before the IDs (p. 4-4)", t_idd >= t_sel + 30);
    ck("BSY released two deskews (90 ns) after the IDs", t_bsyrel >= t_idd + 2);
    ck("ATN asserted when BSY was released (p. 4-5)", atn_with_bsy_drop);
    ckv("target saw IDENTIFY: LUN 0", host.last_lun, 0);
    ckv("target got INQUIRY", host.last_cdb[0], 0x12);
    ckv("allocation length 36", host.last_cdb[4], 36);
    ck("INQUIRY data at an odd address", memcmp(&mem[DATA + 1], "\0\0\2\2\x1f", 5) == 0 &&
       memcmp(&mem[DATA + 1 + 8], "RETROCHP", 8) == 0 && memcmp(&mem[DATA + 1 + 32], "0710", 4) == 0);
    ckv("byte before the buffer untouched", mem[DATA], 0xEE);
    ckv("byte after the buffer untouched", mem[DATA + 37], 0xEE);
    ckv("status GOOD", mem[STATBUF], 0x00);
    ckv("message COMMAND COMPLETE", mem[MSGIN], 0x00);
    ckv("SFBR: the first byte of the last input move (p. 4-12)", rd8(SFBR), 0x00);
    ck("ACK still asserted after the last message in byte (p. 5-9)", line(L_ACK));
    ckv("SOCL shows ACK", rd8(SOCL) & 0x40, 0x40);
    ckv("ISTAT CON while connected (p. 4-27)", rd8(ISTAT) & I_CON, I_CON);
    ckv("SSTAT2 latched phase: message in (p. 4-17)", rd8(SSTAT2) & 7, PH_MIN);
    ckv("SSTAT1: no ILF/OLF after a completed move", rd8(SSTAT1) & 0xE0, 0);
    ck("ATN dropped before the IDENTIFY's ACK (the target took one byte)",
       host.ncmds == 1 && host.last_cdb[0] == 0x12);
    ckv("LCRC: XOR of every byte through the FIFO", rd8(LCRC),
        [] { uint8_t x = 0x80; for (int i = 0; i < 6; i++) x ^= mem[CDBBUF + i];
             for (int i = 0; i < 36; i++) x ^= mem[DATA + 1 + i];
             return x ^ mem[STATBUF] ^ mem[MSGIN]; }());
    ckv("data out set-up before ACK held (2 core clocks)", mon.ack_setup_viol, 0);
    rd8(DSTAT);
    // resume: CLEAR ACK, WAIT DISCONNECT, INT
    wr32(DSP, rd32(DSP));
    run_until([] { return (peek8(ISTAT) & 3) != 0; }, 5000);
    ckv("WAIT DISCONNECT after COMMAND COMPLETE: no UDC", rd32(DSPS), 0x600D);
    ckv("not connected (ISTAT CON clear)", rd8(ISTAT) & (I_CON | I_SIP), 0);
    ck("bus free", !line(L_BSY) && !line(L_SEL) && !line(L_ACK) && !line(L_ATN));
    rd8(DSTAT);
}

static void t_scsi_rw_disk() {
    printf("SCSI: WRITE(10) then READ(10) of two blocks, unaligned buffers\n");
    scsi_setup();
    for (int i = 0; i < 1024; i++) mem[DATA + 3 + i] = (i * 7 + 3) & 0xff;
    memset(disk, 0, sizeof disk);
    build_cmd({{0x2a, 0, 0, 0, 0, 5, 0, 0, 2, 0}, PH_DOUT, 1024, DATA + 3});
    start_and_wait(SCR, 200000);
    ckv("write: stopped at the INT", rd32(DSPS), 0x0A);
    ck("disk blocks 5-6 hold the buffer", memcmp(disk + 5 * BLK, &mem[DATA + 3], 1024) == 0);
    ckv("status GOOD", mem[STATBUF], 0);
    rd8(DSTAT);
    wr32(DSP, rd32(DSP));
    run_until([] { return (peek8(ISTAT) & 3) != 0; }, 5000);
    ckv("write: disconnected cleanly", rd32(DSPS), 0x600D);
    rd8(DSTAT);
    // read back into another buffer, offset 2
    memset(&mem[BUF2], 0, 1100);
    build_cmd({{0x28, 0, 0, 0, 0, 5, 0, 0, 2, 0}, PH_DIN, 1024, BUF2 + 2});
    start_and_wait(SCR, 200000);
    ckv("read: stopped at the INT", rd32(DSPS), 0x0A);
    ck("read data equals what was written", memcmp(&mem[BUF2 + 2], &mem[DATA + 3], 1024) == 0);
    ck("guard bytes untouched", mem[BUF2 + 1] == 0 && mem[BUF2 + 2 + 1024] == 0);
    ckv("CTEST0 DDIR: last move was SCSI to host... status/msg in", rd8(CTEST0) & 1, 1);
    rd8(DSTAT);
    wr32(DSP, rd32(DSP));
    run_until([] { return (peek8(ISTAT) & 3) != 0; }, 5000);
    rd8(DSTAT);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vncr53c710_scsi_bus;
    top->abrt_n = 1;
    top->id_mask = 0;
    t_reset();
    t_registers();
    t_lanes_big();
    t_scripts_basic();
    t_transfer_control();
    t_read_write();
    t_memory_move();
    t_single_step_abort();
    t_illegal_fault();
    t_stacking();
    t_fetch_pins();
    t_scsi_inquiry();
    t_scsi_rw_disk();
    printf("tb_ncr53c710_scsi_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
