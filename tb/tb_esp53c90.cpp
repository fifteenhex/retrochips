// tb_esp53c90.cpp - the ESP core built as the NCR 53C90, on its own pins
// (esp53c90_bus.sv: CS/, RD/, WR/, A3-A0, DB7-0 shared by the registers
// and the DMA port, DACK/, DREQ, INT/, RESET, RESETO), with the RTL SCSI
// target and a C++ disk on the bus (tb/esp53c90_tb_top.sv).
//
//     make check-esp53c90          REGSET 0, the 53C90
//     make check-esp53c90a         REGSET 1, the 53C90A/B (tb_esp53c90a.cpp)
//     make check-esp53c96_mode0    REGSET 2, the 53C96 strapped for an
//                                  eight-bit single bus (tb_esp53c96_mode0.cpp)
//
// One source, three parts: every check whose answer differs between them
// says which document gives each answer, so the same test is made from
// both sides. Sources, cited as:
//
//   C90   NCR 53C90 Enhanced SCSI Processor, 1988 NCR Standard Products
//         Data Book pp. 23-75 (page numbers are the book's)
//   C90A  NCR 53C90A, 53C90B Advanced SCSI Controller, 1991
//   C96   NCR 53C94/95/96 data sheet, February 1990
//
// What is played: a processor (the CS/ strobes) and a DMA controller (the
// DACK/ strobes, one byte each, as the Sun-3/80's and SPARCstation's DMA
// gate arrays do it for Linux sun3x_esp.c and sun_esp.c): reset and the
// register set; Linux esp_scsi.c's revision probe (config 2 and 3
// written and read back); the reset chip command; the interrupt bit;
// select with ATN3 and reset ATN; the RESETO watchdog; and whole commands
// -- INQUIRY, READ(10), WRITE(10) -- moved one byte per DACK/ cycle.
//
// Expected values come from the data sheets (pages cited where used) and
// from the SCSI commands themselves; none was taken from a run of the RTL.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vesp53c90_tb_top.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#ifndef ESP_REGSET
#define ESP_REGSET 0
#endif
static const int REGSET = ESP_REGSET;
static const char *const PART =
    REGSET == 0 ? "53C90" : REGSET == 1 ? "53C90A" : "53C96 mode 0";

typedef Vesp53c90_tb_top Top;
static Top *top;
static int fails, checks;
static uint64_t ncyc, nclk;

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
       TMO = 5, SEQ = 6, FFLAGS = 7, CFG1 = 8, CCF = 9, CFG2 = 11, CFG3 = 12 };
enum { PH_DOUT = 0, PH_DIN = 1, PH_CMD = 2, PH_STAT = 3, PH_MOUT = 6, PH_MIN = 7 };
// line_n bit order: DB7..0, DBP, BSY, SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST
enum { L_RST = 0, L_ATN = 6, L_BSY = 8 };

// ---- the disk behind the target ---------------------------------------

static const int BLK = 512, NBLK = 16;
static uint8_t disk[NBLK * BLK];
static const int MY_ID = 7;

struct Host {
    bool acked = false;
    int dir = 0;
    uint32_t len = 0;
    uint8_t status = 0;
    std::vector<uint8_t> din, dout;
    size_t dpos = 0;
    uint32_t wr_lba = 0;
    int ncmds = 0;
    uint8_t last_cdb[16];
    int last_lun = -1;
    size_t limit = (size_t)-1;  // DATA IN bytes the host has let go of
    bool do_hold = false;       // take no DATA OUT bytes
} host;

static void host_command() {
    uint8_t cdb[16];
    for (int i = 0; i < 16; i++)
        cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
    memcpy(host.last_cdb, cdb, 16);
    host.last_lun = top->cmd_lun;
    host.ncmds++;
    host.din.clear(); host.dout.clear(); host.dpos = 0;
    host.dir = 0; host.len = 0; host.status = 0;
    uint32_t lba, n;
    switch (cdb[0]) {
    case 0x00: break;                                   // TEST UNIT READY
    case 0x12: {                                        // INQUIRY
        uint8_t inq[36] = {0x00, 0x00, 0x02, 0x02, 31, 0, 0, 0};
        memcpy(inq + 8, "RETROCHP", 8);
        memcpy(inq + 16, "ESP53C90 DISK   ", 16);
        memcpy(inq + 32, "0090", 4);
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
        host.status = 2;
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
    top->di_valid = host.dpos < host.din.size() && host.dpos < host.limit;
    top->di_byte = top->di_valid ? host.din[host.dpos] : 0;
    f_di = top->di_valid && top->di_ready;
    top->do_ready = !host.do_hold;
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

// the first n bytes the target sent, if it sent that many
static bool din_is(const uint8_t *buf, size_t n) {
    return host.din.size() >= n && memcmp(buf, host.din.data(), n) == 0;
}

// ---- clocking -----------------------------------------------------------
//
// The core clock is taken as 80 MHz and the 53C90's CLK as 20 MHz, the
// Sun-3/80's (Linux sun3x_esp.c: cfreq 20000000): four core clocks per
// CLK. Clock conversion factor 4 is C90A p. 21's for 15.01-20 MHz.

static const int DIV = 4;
static int phase_ctr;
// a DMA rule checked on every clock: DREQ is never asked for by the core
// when the chip is not running a DMA command (counted by the scenarios)
static void clk1() {
    top->clk_en = (phase_ctr == 0);
    host_pre();
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    top->eval();
    if (phase_ctr == 0) nclk++;
    phase_ctr = (phase_ctr + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// A processor access: CS/ and RD/ or WR/ low for STROBE core clocks
// (100 ns at 80 MHz; C90A pp. 36-37 ask for less), the address steady
// through it (it is set up before CS/, p. 36). A write's data is only
// promised for a set-up time before WR/ rises (p. 36), so it is garbage
// for the first half of the strobe here, and valid for the second.
static const int STROBE = 8, GAP = 4;
static uint8_t rd(int r) {
    top->a = r; top->cs_n = 0; top->rd_n = 0;
    run(STROBE);
    uint8_t v = top->d_out;
    bool oe = top->d_oe;
    top->cs_n = 1; top->rd_n = 1;
    top->eval();
    bool oe_after = top->d_oe;
    run(GAP);
    if (!oe || oe_after) { printf("  FAIL DB7-0 not driven only during RD/ (reg %x)\n", r); fails++; }
    return v;
}
static void wr(int r, uint8_t v) {
    top->a = r; top->d_in = (uint8_t)~v; top->cs_n = 0; top->wr_n = 0;
    run(STROBE / 2);
    top->d_in = v;
    run(STROBE - STROBE / 2);
    top->wr_n = 1; top->cs_n = 1;
    run(GAP);
}

static bool wait_int(long limit = 4000000) {
    for (long i = 0; i < limit; i++) {
        if (top->int_pull) return true;
        clk1();
    }
    return false;
}

// A DMA controller: one byte per DACK/ cycle (C90A p. 4: "DACK/ must
// toggle true then false for every byte"). The DMA's own strobes, DACK/
// with RD/ (out of the chip) or WR/ (into it), as long as the processor's.
static int dma_moves;
static uint8_t dma_read() {
    top->dack_n = 0; top->rd_n = 0;
    run(STROBE);
    uint8_t v = top->d_out;
    top->dack_n = 1; top->rd_n = 1;
    run(GAP);
    dma_moves++;
    return v;
}
static void dma_write(uint8_t b) {
    top->d_in = (uint8_t)~b; top->dack_n = 0; top->wr_n = 0;
    run(STROBE / 2);
    top->d_in = b;
    run(STROBE - STROBE / 2);
    top->dack_n = 1; top->wr_n = 1;
    run(GAP);
    dma_moves++;
}
// Move bytes while DREQ asks, until INT or the count is done. Returns how
// many moved.
static unsigned dma_out(const uint8_t *buf, unsigned n, long limit = 4000000) {
    unsigned i = 0;
    for (long w = 0; i < n && w < limit; w++) {
        if (top->drq) dma_write(buf[i++]);
        else if (top->int_pull) break;
        else clk1();
    }
    return i;
}
static unsigned dma_in(uint8_t *buf, unsigned n, long limit = 4000000) {
    unsigned i = 0;
    for (long w = 0; i < n && w < limit; w++) {
        if (top->drq) buf[i++] = dma_read();
        else if (top->int_pull) break;
        else clk1();
    }
    return i;
}

static void hw_reset() {
    top->reset = 1; top->cs_n = 1; top->rd_n = 1; top->wr_n = 1;
    top->dack_n = 1; top->ext_pull = 0; top->id_mask = 0x01; top->tgt_tick = 1;
    host = Host();
    run(16);
    top->reset = 0;
    run(16);
}

// Linux esp_reset_esp: reset chip, then a NOP (C90 p. 44: "the new
// command must be a NOP"), then the configuration.
static void chip_init(int cfg1 = 0x10 | MY_ID) {
    wr(CMD, 0x02); wr(CMD, 0x80);
    wr(CFG1, cfg1); wr(CCF, 4); wr(TMO, 0x99); wr(7, 0x00);
    rd(INTR);
}

// ---- 1. reset, RESETO and the register set ------------------------------

static void t_reset() {
    printf("%s: reset and RESETO\n", PART);
    top->reset = 1; top->cs_n = 1; top->rd_n = 1; top->wr_n = 1; top->dack_n = 1;
    top->ext_pull = 0; top->id_mask = 0x01; top->tgt_tick = 1;
    run(8);
    // C90 p. 37: RESETO "is the OR of RESET and the SCSI reset interrupt
    // timeout"; C90A p. 4: "always asserted when the RESET input is true".
    // The 53C94/96 has no RESETO (C96 table 2 and figure 4).
    ckv("RESETO follows RESET while it is high", top->reseto, REGSET < 2);
    run(8);
    top->reset = 0;
    run(16);
    ckv("RESETO low once RESET is released", top->reseto, 0);
    ckv("INT/ released by reset (C90 p. 37)", top->int_pull, 0);
    // bus free: every phase line released, so the phase bits read 000
    ckv("status after reset: 00 (bus free, nothing latched)", rd(STAT), 0x00);
    ckv("FIFO flags after reset: empty (C90 p. 37 'initialize FIFO to empty')", rd(FFLAGS), 0x00);
    ckv("config 1 bits 7..3 cleared by hard reset (C90 p. 37)", rd(CFG1) & 0xf8, 0x00);
    ckv("IGS low: not an initiator after reset (C90 p. 37 sequencer mode bits)", top->igs, 0);
    ckv("TGS low", top->tgs, 0);
}

// Linux drivers/scsi/esp_scsi.c esp_get_revision(): write config 2 with
// SCSI-2 and register parity ($0A), read it back without bits 7..5; if it
// differs the chip is an ESP100 (the 53C90). Otherwise write config 3
// with 5 and read it: if that differs, an ESP100A (the 53C90A/B);
// otherwise one of the FAS family. Read as what software sees, not as a
// document: the documents are cited per check.
static void t_regset() {
    printf("%s: configuration 2 and 3 (what Linux probes)\n", PART);
    wr(CFG2, 0x0a);
    unsigned c2 = rd(CFG2);
    // C90 p. 29: the register map stops at A; C90A p. 22: config 2 "did not
    // exist in the original C90"; any pattern written to its active bits
    // reads back (C90A p. 22, C96 p. 25)
    ckv("config 2 = $0A reads back (C90: no register at B, reads 0)", c2, REGSET == 0 ? 0x00 : 0x0a);
    wr(CFG2, 0xff);
    // C90A figure 11 (p. 22): bits 7..5 reserved, 4..0 defined; C96
    // figure 14 (p. 25): all eight defined
    ckv("config 2 = $FF: the bits the part has", rd(CFG2), REGSET == 0 ? 0x00 : REGSET == 1 ? 0x1f : 0xff);
    wr(CFG2, 0x00);
    wr(CFG3, 0x05);
    unsigned c3 = rd(CFG3);
    // C96 p. 26: config 3 "did not exist in the original C90"; the 53C90A
    // sheet has no register C (table 6, p. 11)
    ckv("config 3 = 5 reads back only on a 53C94/96", c3, REGSET == 2 ? 0x05 : 0x00);
    wr(CFG3, 0x00);
    int rev = ((c2 & ~0xe0u) != 0x0a) ? 0 : (c3 != 5) ? 1 : 2;
    ckv("Linux's probe names the part (0 ESP100, 1 ESP100A, 2 a FAS)", rev, REGSET);
}

// C90 p. 44: "The Reset Chip command will remain in the top of the Command
// Register (locking the ESP and its registers in a reset state) until a
// new command is loaded. The new command must be a NOP." The 53C90A and
// 53C96 sheets say only that the NOP is "required ... after hardware
// reset or software reset chip" (C90A p. 25, C96 p. 28).
// My bus ID: C90 p. 37 "not initialized by a chip reset"; C90A p. 21
// "cleared by a hardware reset or software reset command"; C96 p. 24 "not
// changed by any reset".
static void t_reset_chip() {
    printf("%s: the reset chip command\n", PART);
    wr(CFG1, 0x17);
    ckv("config 1 = $17", rd(CFG1), 0x17);
    wr(CMD, 0x02);
    ckv("after reset chip: bits 7..3 cleared, the bus ID as the part keeps it",
        rd(CFG1), REGSET == 1 ? 0x00 : 0x07);
    wr(CFG1, 0x47);
    ckv("a register written before the NOP (C90: held in reset)",
        rd(CFG1), REGSET == 0 ? 0x07 : 0x47);
    wr(CFG2, 0x08);
    ckv("config 2 likewise (it exists from the 53C90A)", rd(CFG2), REGSET == 0 ? 0x00 : 0x08);
    wr(CFG2, 0x00);
    wr(CMD, 0x00);
    ckv("no interrupt from the NOP (C90 p. 30)", top->int_pull, 0);
    wr(CFG1, 0x47);
    ckv("after the NOP config 1 takes $47", rd(CFG1), 0x47);
    ckv("the command register holds the NOP (C90 p. 29: last executed)", rd(CMD), 0x00);
    // the command written after reset chip runs: a DMA NOP loads the
    // counter (C90A p. 11: "A DMA NOP 80h will load the counter")
    wr(TCL, 0x34); wr(TCM, 0x12);
    wr(CMD, 0x02); wr(CMD, 0x80);
    ckv("reset chip then DMA NOP: the counter is loaded, low", rd(TCL), 0x34);
    ckv("... high", rd(TCM), 0x12);
    ckv("... terminal count clear (C90 p. 31)", rd(STAT) & 0x10, 0x00);
}

// C90A p. 13 (status bit 7): "This bit is set whenever the ASC drives the
// INT output true ... This bit is reserved by NCR in the 53C90." C90 p. 31
// lists bit 7 as Reserved. An initiator command while disconnected is an
// illegal command (C90 p. 42, C90A p. 12).
static void t_int_bit() {
    printf("%s: the interrupt bit of the status register\n", PART);
    wr(CMD, 0x11);
    ck("illegal command: INT/ asserted", wait_int(1000));
    ckv("status: bit 7 is INT from the 53C90A, reserved (0 here) on the 53C90",
        rd(STAT), REGSET == 0 ? 0x00 : 0x80);
    ckv("interrupt: illegal command (C90 p. 32 bit 6)", rd(INTR), 0x40);
    ckv("INT/ released by the interrupt read", top->int_pull, 0);
    ckv("status bit 7 clear again", rd(STAT), 0x00);
}

// ---- 2. a whole command through the eight-bit DMA port -----------------

struct Res { unsigned sel_intr, sel_seq, sel_ff, xfer_intr, status, msg, disc; unsigned res; };

// Linux esp_scsi.c's shape for a command: the IDENTIFY message and the
// CDB by DMA select with ATN ($C2), the data by DMA transfer information
// ($90), then initiator command complete ($11), message accepted ($12).
static Res command(const uint8_t *cdb, int cdblen, uint8_t *buf, unsigned len, bool to_mem) {
    Res R{};
    uint8_t blk[16];
    blk[0] = 0xc0;                    // IDENTIFY, LUN 0
    memcpy(blk + 1, cdb, cdblen);
    unsigned n = 1 + cdblen;
    wr(DEST, 0);
    wr(CMD, 0x01);
    wr(TCL, n & 0xff); wr(TCM, n >> 8);
    wr(CMD, 0xc2);
    dma_moves = 0;
    unsigned got = dma_out(blk, n);
    char w[96];
    snprintf(w, sizeof w, "select: %u bytes moved by DMA, one per DACK/ cycle", n);
    ckv(w, got == n && dma_moves == (int)n, 1);
    ck("select: INT/", wait_int());
    rd(STAT);
    R.sel_seq = rd(SEQ) & 7;
    R.sel_ff = rd(FFLAGS);
    R.sel_intr = rd(INTR);
    if (len) {
        wr(TCL, len & 0xff); wr(TCM, len >> 8);
        wr(CMD, 0x90);
        unsigned moved = to_mem ? dma_in(buf, len) : dma_out(buf, len);
        snprintf(w, sizeof w, "data: %u bytes by DMA", len);
        ckv(w, moved, len);
        ck("data: INT/", wait_int());
        unsigned st = rd(STAT);
        R.xfer_intr = rd(INTR);
        ckv("data: STATUS phase follows (C90 p. 31 bits 2..0)", st & 7, PH_STAT);
        R.res = rd(TCL) | rd(TCM) << 8;
    }
    wr(CMD, 0x11);
    ck("command complete: INT/", wait_int());
    rd(STAT);
    unsigned ff = rd(FFLAGS) & 0x1f;
    R.status = rd(FIFO);
    R.msg = rd(FIFO);
    unsigned ci = rd(INTR);
    ckv("command complete: two bytes in the FIFO", ff, 2);
    ckv("command complete: function complete (C90 p. 32 bit 3)", ci, 0x08);
    wr(CMD, 0x12);
    ck("message accepted: INT/", wait_int());
    rd(STAT);
    R.disc = rd(INTR);
    return R;
}

static void t_inquiry() {
    printf("%s: INQUIRY by eight-bit DMA\n", PART);
    hw_reset();
    chip_init();
    uint8_t cdb[6] = {0x12, 0, 0, 0, 36, 0};
    uint8_t buf[36];
    memset(buf, 0, sizeof buf);
    Res R = command(cdb, 6, buf, 36, true);
    // C90 p. 46 (select with ATN, initiator): step 4, bus service and
    // function complete, on a complete selection
    ckv("select: interrupt $18 (bus service, function complete)", R.sel_intr, 0x18);
    ckv("select: sequence step 4", R.sel_seq, 4);
    // C90 p. 33: the FIFO flags' upper three bits are reserved; C90A
    // figure 8 (p. 20): they duplicate the sequence step
    ckv("FIFO flags: the step in bits 7..5 only from the 53C90A",
        R.sel_ff, REGSET == 0 ? 0x00 : 0x80);
    ckv("data: bus service at the phase change (C90 p. 42)", R.xfer_intr, 0x10);
    ckv("data: counter at zero", R.res, 0);
    ck("INQUIRY data arrived intact", din_is(buf, 36));
    ckv("status GOOD", R.status, 0x00);
    ckv("message COMMAND COMPLETE", R.msg, 0x00);
    ckv("message accepted: disconnect (C90 p. 32 bit 5)", R.disc, 0x20);
    ckv("the target saw INQUIRY", host.last_cdb[0], 0x12);
}

// DREQ's threshold with an eight-bit DMA bus is one byte (C90A p. 4:
// "as long as the FIFO has at least one byte to send to memory, or has
// room to receive at least one byte"; C96 p. 10: "For 8-bit DMA
// operation, the normal threshold is one byte"). A sixteen-bit 53C96 asks
// at two (C96 p. 10). Watched on DATA IN with a target whose host lets
// one byte go and then holds the rest: the FIFO holds exactly one byte,
// in mid-transfer, and DREQ must ask for it.
static void t_threshold() {
    printf("%s: DREQ at one byte\n", PART);
    hw_reset();
    chip_init();
    uint8_t blk[7] = {0xc0, 0x12, 0, 0, 0, 36, 0};
    dma_moves = 0;
    wr(DEST, 0); wr(CMD, 0x01);
    wr(TCL, 7); wr(TCM, 0);
    wr(CMD, 0xc2);
    dma_out(blk, 7);
    wait_int();
    rd(STAT); rd(INTR);
    host.limit = 1;
    wr(TCL, 36); wr(TCM, 0);
    wr(CMD, 0x90);
    run(4000);
    ckv("DATA IN, one byte come: the FIFO holds it", rd(FFLAGS) & 0x1f, 1);
    ckv("DATA IN, one byte come: DREQ", top->drq, 1);
    ckv("DATA IN, one byte come: no interrupt", top->int_pull, 0);
    // then eight more while the DMA controller waits: nine in the FIFO,
    // and each DACK/ cycle must take exactly one of them
    host.limit = 9;
    run(4000);
    ckv("nine bytes waiting in the FIFO", rd(FFLAGS) & 0x1f, 9);
    uint8_t buf[36];
    unsigned n = 0;
    for (; n < 9 && top->drq; n++) {
        buf[n] = dma_read();
        if (n == 3) ckv("after four DACK/ cycles, five bytes left", rd(FFLAGS) & 0x1f, 5);
    }
    ckv("nine DACK/ cycles while DREQ asked", n, 9);
    ckv("the FIFO empty after them", rd(FFLAGS) & 0x1f, 0);
    ck("the nine bytes, in order", din_is(buf, 9));
    host.limit = (size_t)-1;
    n += dma_in(buf + 9, 36 - 9);
    ckv("36 bytes", n, 36);
    wait_int();
    rd(STAT); rd(INTR);
    ckv("the transfer moved one byte per DACK/", (unsigned)dma_moves, 7 + 36);
    // an odd count drains to the last byte: no residual byte is kept back
    // (C96 p. 26: save residual byte "has no effect in 8-bit DMA mode")
    ck("INQUIRY data intact", din_is(buf, 36));
    wr(CMD, 0x11); wait_int(); rd(STAT); rd(INTR);
    wr(CMD, 0x12); wait_int(); rd(STAT); rd(INTR);
}

static void t_read_write() {
    printf("%s: READ(10) and WRITE(10) by eight-bit DMA\n", PART);
    hw_reset();
    chip_init();
    for (int i = 0; i < NBLK * BLK; i++) disk[i] = (uint8_t)(i * 7 + (i >> 9));
    uint8_t rcdb[10] = {0x28, 0, 0, 0, 0, 3, 0, 0, 2, 0};
    static uint8_t buf[2 * BLK];
    memset(buf, 0, sizeof buf);
    Res R = command(rcdb, 10, buf, 2 * BLK, true);
    ckv("READ(10): selection complete", R.sel_intr, 0x18);
    ck("READ(10): blocks 3-4 arrived", memcmp(buf, disk + 3 * BLK, 2 * BLK) == 0);
    ckv("READ(10): GOOD", R.status, 0);
    ckv("READ(10): disconnect", R.disc, 0x20);
    for (int i = 0; i < BLK; i++) buf[i] = (uint8_t)(0xa5 ^ i);
    uint8_t wcdb[10] = {0x2a, 0, 0, 0, 0, 9, 0, 0, 1, 0};
    R = command(wcdb, 10, buf, BLK, false);
    ckv("WRITE(10): GOOD", R.status, 0);
    ck("WRITE(10): block 9 on the disk", memcmp(disk + 9 * BLK, buf, BLK) == 0);
    ckv("WRITE(10): counter at zero", R.res, 0);
}

// A target that ends DATA IN early: the counter holds the bytes not
// received (C90 p. 29 bit 7: decremented "as bytes are received"), and
// every byte that did arrive still reaches memory.
static void t_short() {
    printf("%s: a short DATA IN\n", PART);
    hw_reset();
    chip_init();
    uint8_t cdb[6] = {0x12, 0, 0, 0, 35, 0};
    uint8_t blk[7] = {0xc0, 0x12, 0, 0, 0, 35, 0};
    wr(DEST, 0); wr(CMD, 0x01);
    wr(TCL, 7); wr(TCM, 0); wr(CMD, 0xc2);
    dma_out(blk, 7);
    wait_int(); rd(STAT); rd(INTR);
    wr(TCL, 40); wr(TCM, 0);
    wr(CMD, 0x90);
    uint8_t buf[40];
    unsigned n = 0;
    for (long w = 0; w < 4000000 && n < sizeof buf; w++) {
        if (top->drq) buf[n++] = dma_read();
        else if (top->int_pull) break;
        else clk1();
    }
    ckv("35 bytes reached memory (an odd count, all of it)", n, 35);
    unsigned st = rd(STAT);
    ckv("STATUS phase", st & 7, PH_STAT);
    ckv("bus service", rd(INTR), 0x10);
    ckv("residual in the counter: 40 - 35", rd(TCL), 5);
    ckv("FIFO empty", rd(FFLAGS) & 0x1f, 0);
    ck("data intact", din_is(buf, 35));
    (void)cdb;
    wr(CMD, 0x11); wait_int(); rd(STAT); rd(INTR);
    wr(CMD, 0x12); wait_int(); rd(STAT); rd(INTR);
}

// DATA OUT into a target that has stopped taking bytes: DREQ asks while
// the FIFO has "room to receive at least one byte" (C90A p. 4), so the
// controller fills it, all sixteen (C90 p. 29: "16-byte deep"), plus the
// byte already on the bus waiting for the target's REQ to end.
static void t_fill() {
    printf("%s: DREQ until the FIFO is full\n", PART);
    hw_reset();
    chip_init();
    uint8_t blk[11] = {0xc0, 0x2a, 0, 0, 0, 0, 2, 0, 0, 1, 0};   // LBA 2, 1 block
    wr(DEST, 0); wr(CMD, 0x01);
    wr(TCL, 11); wr(TCM, 0); wr(CMD, 0xc2);
    dma_out(blk, 11);
    wait_int(); rd(STAT); rd(INTR);
    host.do_hold = true;
    wr(TCL, 0); wr(TCM, 2);            // 512
    wr(CMD, 0x90);
    static uint8_t buf[BLK];
    for (int i = 0; i < BLK; i++) buf[i] = (uint8_t)(i ^ 0x3c);
    unsigned n = 0;
    for (long w = 0; w < 40000; w++) {
        if (top->drq && n < BLK) dma_write(buf[n++]);
        else clk1();
    }
    ckv("DREQ stopped with the FIFO full: 16 bytes in it", rd(FFLAGS) & 0x1f, 16);
    ckv("16 in the FIFO and 1 on the bus: 17 taken", n, 17);
    ckv("the counter: 512 - 17", rd(TCL) | rd(TCM) << 8, 512 - 17);
    host.do_hold = false;
    n += dma_out(buf + n, BLK - n);
    ckv("then the rest", n, BLK);
    ck("INT/", wait_int());
    rd(STAT); rd(INTR);
    ck("the block on the disk", memcmp(disk + 2 * BLK, buf, BLK) == 0);
    wr(CMD, 0x11); wait_int(); rd(STAT); rd(INTR);
    wr(CMD, 0x12); wait_int(); rd(STAT); rd(INTR);
}

// ---- 3. the commands a part lacks ---------------------------------------

// Select with ATN3 ($46): "Added select with ATN3 command" (C90A p. 7,
// differences from 53C90); not in the 53C90's command table (C90 p. 30),
// where it is an unsupported code: an illegal command interrupt (C90
// p. 31, p. 44). Three message bytes: IDENTIFY and two NOPs, which the
// target takes; then TEST UNIT READY.
static void t_atn3() {
    printf("%s: select with ATN3\n", PART);
    hw_reset();
    chip_init();
    uint8_t m[9] = {0xc0, 0x08, 0x08, 0x00, 0, 0, 0, 0, 0};
    wr(DEST, 0); wr(CMD, 0x01);
    for (int i = 0; i < 9; i++) wr(FIFO, m[i]);
    int before = host.ncmds;
    wr(CMD, 0x46);
    ck("INT/", wait_int());
    unsigned seq = rd(SEQ) & 7;
    unsigned in = rd(INTR);
    if (REGSET == 0) {
        ckv("53C90: illegal command", in, 0x40);
        ckv("53C90: no selection (the target saw no command)", host.ncmds, before);
        ckv("53C90: the nine bytes still in the FIFO", rd(FFLAGS) & 0x1f, 9);
    } else {
        // C90A table 10 (p. 17), C96 table 11: step 4 on completion
        ckv("selection complete: $18", in, 0x18);
        ckv("sequence step 4", seq, 4);
        ckv("the target saw TEST UNIT READY", host.ncmds == before + 1 && host.last_cdb[0] == 0, 1);
        wr(CMD, 0x11); wait_int(); rd(STAT); rd(INTR);
        wr(CMD, 0x12); wait_int(); rd(STAT);
        ckv("disconnect", rd(INTR), 0x20);
    }
}

// Reset ATN ($1B) is in the 53C94/96's initiator commands (C96 table 22,
// p. 32) and in neither 53C90 table (C90 p. 30, C90A table 19 p. 24): on
// those it is an unused code. Asked with ATN up and the chip an initiator:
// after select with ATN and stop ($43), which leaves ATN asserted (C90
// p. 40).
static void t_reset_atn() {
    printf("%s: reset ATN\n", PART);
    hw_reset();
    chip_init();
    wr(DEST, 0); wr(CMD, 0x01);
    wr(FIFO, 0xc0);
    wr(CMD, 0x43);
    ck("select with ATN and stop: INT/", wait_int());
    rd(STAT);
    ckv("step 1 (C90 p. 46)", rd(SEQ) & 7, 1);
    ckv("$18", rd(INTR), 0x18);
    ckv("ATN still asserted", (top->line_n >> L_ATN) & 1, 0);
    ckv("IGS: the chip is an initiator (C90 p. 26)", top->igs, 1);
    wr(CMD, 0x1b);
    run(64);
    if (REGSET == 2) {
        ckv("53C96: no interrupt (C96 table 22: reset ATN, no interrupt)", top->int_pull, 0);
        ckv("53C96: ATN released", (top->line_n >> L_ATN) & 1, 1);
    } else {
        ckv("53C90/A: illegal command interrupt", top->int_pull, 1);
        ckv("53C90/A: interrupt register $40", rd(INTR), 0x40);
        ckv("53C90/A: ATN still asserted", (top->line_n >> L_ATN) & 1, 0);
    }
    // leave the bus: reset it
    wr(CFG1, 0x40 | MY_ID);
    wr(CMD, 0x03);
    run(2000);
}

// ---- 4. the RESETO watchdog ---------------------------------------------
//
// C90 p. 32: "If the interrupt is not serviced in T1 ms, the chip will
// assert RESETO for T2 us", T1 = 2 (clock period) [(CCF x 3841) - 1],
// T2 = 2 (clock period) [65 x CCF]; p. 38: "It then loops back to wait
// another 1.7 ms". C90A p. 9: the same, t1 = 2 (CLK period)(3841 CCF - 1),
// t2 = 130 (CLK period)(CCF). The 53C94/96 has no RESETO.
// Here CCF = 4: T1 = 2 x (15364 - 1) = 30726 CLKs (1.54 ms at 20 MHz),
// T2 = 520 CLKs (26 us). Counted in CLKs from the one that raised INT/.
static void t_watchdog() {
    printf("%s: the SCSI reset watchdog on RESETO\n", PART);
    hw_reset();
    chip_init(MY_ID);                  // reset reporting on (config 1 bit 6 clear)
    const uint64_t T1 = 2 * (3841 * 4 - 1), T2 = 130 * 4;
    // only the SCSI reset interrupt is watched (C90 p. 32, C90A p. 9): an
    // illegal command left unserviced for longer than T1 is not
    wr(CMD, 0x11);
    wait_int(1000);
    bool fired = false;
    for (long i = 0; i < (long)((T1 + 200) * DIV); i++) { clk1(); fired |= top->reseto; }
    ckv("an unserviced illegal-command interrupt: no RESETO", fired, 0);
    ckv("(it was illegal command)", rd(INTR), 0x40);
    // INT/ rises while RST is still held: note the CLK it rose on
    uint64_t t_int = 0;
    top->ext_pull = 1u << L_RST;
    for (int i = 0; i < 2000 && !t_int; i++) {
        clk1();
        if (i == 40) top->ext_pull = 0;
        if (top->int_pull) t_int = nclk;
    }
    top->ext_pull = 0;
    ck("SCSI reset: INT/", t_int != 0);
    uint64_t t_on = 0, t_off = 0, t_on2 = 0;
    for (long i = 0; i < (long)(3 * T1 * DIV) && !t_on2; i++) {
        bool was = top->reseto;
        clk1();
        if (!was && top->reseto) { if (!t_on) t_on = nclk; else t_on2 = nclk; }
        if (was && !top->reseto && !t_off) t_off = nclk;
    }
    if (REGSET == 2) {
        ckv("53C96: RESETO never asserted", t_on, 0);
    } else {
        ckv("RESETO after T1 = 30726 CLKs of an unserviced interrupt", t_on - t_int, T1);
        ckv("RESETO held for T2 = 520 CLKs", t_off - t_on, T2);
        ckv("and again T1 later (C90 p. 38: 'loops back')", t_on2 - t_off, T1);
    }
    ckv("INT/ still asserted", top->int_pull, 1);
    ckv("interrupt: SCSI reset detected (C90 p. 32 bit 7)", rd(INTR), 0x80);
    run((int)(2 * T1 * DIV));
    ckv("serviced: RESETO stays low", top->reseto, 0);
    // with reset reporting disabled (config 1 bit 6) there is no
    // interrupt (C90 p. 34) and so nothing to time out
    wr(CFG1, 0x40 | MY_ID);
    top->ext_pull = 1u << L_RST;
    run(40);
    top->ext_pull = 0;
    bool any = false;
    for (long i = 0; i < (long)((T1 + 100) * DIV); i++) { clk1(); any |= top->reseto || top->int_pull; }
    ckv("reset reporting disabled: no INT/, no RESETO", any, 0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Top;
    printf("tb_esp53c90: the ESP built as the %s (REGSET %d, eight-bit DMA)\n", PART, REGSET);
    t_reset();
    t_regset();
    t_reset_chip();
    t_int_bit();
    t_inquiry();
    t_threshold();
    t_read_write();
    t_short();
    t_fill();
    t_atn3();
    t_reset_atn();
    t_watchdog();
    top->final();
    delete top;
    const char *name = REGSET == 0 ? "tb_esp53c90" : REGSET == 1 ? "tb_esp53c90a" : "tb_esp53c96_mode0";
    printf("%s: %d checks, %d failed\n", name, checks, fails);
    return fails ? 1 : 0;
}
