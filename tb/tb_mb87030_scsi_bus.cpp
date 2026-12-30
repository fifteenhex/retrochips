// tb_mb87030_scsi_bus.cpp - the MB87030 SPC and the RTL SCSI target
// (rtl/scsi/scsi_target.sv) on one bus, with a C++ disk behind the
// target's host port, driven the way the HP 340 boot ROM and NetBSD's
// hp300 standalone driver (sys/arch/hp300/stand/common/scsi.c) drive it.
//
//     make check-mb87030_scsi_bus
//
// The sequences: the boot ROM's register test (BDID read back as one
// bit, every SCTL/SCMD/TC value stored while Reset & Disable is set, SSTS
// 0x05 when idle, INTS cleared by ones), its bus free wait (PCTL bit 7),
// its selection with no supervisory time ended by resetting INTS bit 2,
// its manual DATA IN (TEMP, Set ACK/REQ, Reset ACK/REQ); NetBSD's
// scsiicmd(): Select, Transfer in program mode per phase, the service
// required interrupt, MESSAGE IN with ACK left on and Reset ACK/REQ, the
// disconnect interrupt. Plus a DMA mode read, Set ATN at selection with
// IDENTIFY, a timed-out selection (TsL = (N x 256 + 15) x 2 CLKs), RST in
// and out, and the /RST pin.
//
// Expected values come from the MB87030 User's Manual (chapter 4), the
// SCSI-1 phases, and the disk's contents; none was taken from a run of
// the RTL.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmb87030_scsi_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <cstdlib>

static Vmb87030_scsi_bus *top;
static int fails, checks;
static uint64_t ncyc;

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

enum { BDID = 0, SCTL, SCMD, TMOD, INTS, PSNS, SSTS, SERR, PCTL, MBC, DREG, TEMP,
       TCH, TCM, TCL, EXBF };
enum { I_SEL = 0x80, I_DISC = 0x20, I_DONE = 0x10, I_SRV = 0x08, I_TMO = 0x04, I_RST = 0x01 };
enum { S_INIT = 0x80, S_BUSY = 0x20, S_XFR = 0x10, S_RST = 0x08, S_TC0 = 0x04,
       S_FULL = 0x02, S_EMPTY = 0x01 };
enum { P_DOUT = 0, P_DIN = 1, P_CMD = 2, P_STAT = 3, P_MOUT = 6, P_MIN = 7 };
static const int MY_ID = 7, DISK_ID = 3;

// ---- the disk behind the target ---------------------------------------

static const int BLK = 512, NBLK = 16;
static uint8_t disk[NBLK * BLK];

struct Host {
    bool acked = false;
    int dir = 0;
    uint32_t len = 0;
    uint8_t status = 0;
    std::vector<uint8_t> din, dout;
    size_t dpos = 0;
    uint32_t wr_lba = 0;
    int ncmds = 0, last_lun = -1, last_len = 0;
    uint8_t last_cdb[16];
} host;

static void host_command() {
    uint8_t cdb[16];
    for (int i = 0; i < 16; i++)
        cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
    memcpy(host.last_cdb, cdb, 16);
    host.last_len = top->cmd_len;
    host.last_lun = top->cmd_lun;
    host.ncmds++;
    host.din.clear(); host.dout.clear(); host.dpos = 0;
    host.dir = 0; host.len = 0; host.status = 0;
    uint32_t lba, n;
    switch (cdb[0]) {
    case 0x00: break;
    case 0x12: {
        uint8_t inq[36] = {0x00, 0x00, 0x02, 0x02, 31};
        memcpy(inq + 8, "RETROCHP", 8);
        memcpy(inq + 16, "MB87030 DISK    ", 16);
        n = cdb[4] < 36 ? cdb[4] : 36;
        host.din.assign(inq, inq + n);
        host.dir = 1; host.len = n;
        break;
    }
    case 0x28:
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
        host.din.assign(disk + lba * BLK, disk + (lba + n) * BLK);
        host.dir = 1; host.len = n * BLK;
        break;
    case 0x2a:
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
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
    if (top->cmd_ack) host_command();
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
    f_do = top->do_valid;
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

// ---- clocking: 8 core clocks per CLK ----------------------------------

static const int DIV = 8;
static int tgt_div = 1;             // the target runs one clock in this many
static int pc;
static uint64_t nclk;               // CLK periods
static void clk1() {
    top->clk_en = (pc == 0);
    if (pc == 0) nclk++;
    top->tgt_tick = (ncyc % tgt_div) == 0;
    host_pre();
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    top->rd = 0; top->wr = 0; top->dack = 0;
    top->eval();
    pc = (pc + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static uint8_t rr(int a) {
    top->rd = 1; top->wr = 0; top->a = a;
    top->eval();
    uint8_t r = top->dout;
    clk1();
    run(3);
    return r;
}
static void wr(int a, uint8_t v) {
    top->wr = 1; top->rd = 0; top->a = a; top->din = v;
    clk1();
    run(3);
}
static void set_tc(uint32_t n) { wr(TCH, n >> 16); wr(TCM, n >> 8); wr(TCL, n); }
static uint32_t get_tc() { return rr(TCH) << 16 | rr(TCM) << 8 | rr(TCL); }
static unsigned line(int bit) { return !((top->line_n >> bit) & 1); }   // asserted = 1
enum { L_RST = 0, L_MSG, L_IO, L_CD, L_ACK, L_REQ, L_ATN, L_SEL, L_BSY };

static uint8_t wait_ints(int max = 400000) {
    for (int i = 0; i < max; i++) {
        uint8_t v = rr(INTS);
        if (v) return v;
    }
    return 0;
}

// ---- the sequences -------------------------------------------------------

// NetBSD scsireset(): disable and control reset, the registers cleared,
// the ID from HCONF (7 here), then enabled with interrupts
static void bsd_reset() {
    wr(SCTL, 0x80 | 0x40);
    wr(SCMD, 0); wr(TMOD, 0); wr(PCTL, 0); wr(TEMP, 0);
    set_tc(0);
    wr(INTS, 0);
    wr(BDID, MY_ID);
    wr(SCTL, 0x80 | 0x10 | 0x04 | 0x02 | 0x01);
    wr(SCTL, 0x10 | 0x04 | 0x02 | 0x01);
    wr(INTS, 0xff);
}

static bool bsd_select(int id) {
    if (rr(SSTS) & (S_INIT | S_BUSY)) return false;
    if (rr(INTS) & I_DISC) wr(INTS, I_DISC);
    wr(PCTL, 0);
    wr(TEMP, (1 << id) | (1 << MY_ID));
    set_tc((2 << 16) | (113 << 8) | 3);        // NetBSD's 250 ms
    wr(SCMD, 0x20);
    uint8_t v = wait_ints();
    if (getenv("DBG")) printf("select: ints %02x ssts %02x psns %02x lines %05x\n", v, rr(SSTS), rr(PSNS), (unsigned)top->line_n);
    wr(INTS, v);
    return v == I_DONE && (rr(SSTS) & S_INIT);
}
// ixfer_start + ixfer_out/in, then the wait for the next interrupt
static void xfer_start(uint32_t n, int ph) {
    set_tc(n); wr(PCTL, ph); wr(TMOD, 0); wr(SCMD, 0x80 | 0x04);
}
static int xfer_out(const uint8_t *b, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        int g = 0;
        while (rr(SSTS) & S_FULL) if (rr(INTS) || ++g > 100000) return n - i;
        wr(DREG, b[i]);
    }
    return 0;
}
static uint32_t xfer_in(uint8_t *b, uint32_t n) {
    uint32_t got = 0;
    while (got < n) {
        int g = 0;
        while (rr(SSTS) & S_EMPTY) {
            if (rr(INTS) || ++g > 100000) {
                while (!(rr(SSTS) & S_EMPTY)) b[got++] = rr(DREG);
                return got;
            }
        }
        b[got++] = rr(DREG);
    }
    return got;
}
// scsiicmd(): returns the status byte, -1 on a sequence fault
static int bsd_cmd(int id, const std::vector<uint8_t> &cdb, uint8_t *buf, uint32_t len,
                   int xph, uint8_t *msg_out = nullptr, uint32_t *moved = nullptr) {
    if (!bsd_select(id)) return -2;
    int ph = P_CMD, stat = -1;
    uint8_t msg = 0xff;
    for (int guard = 0; guard < 16; guard++) {
        switch (ph) {
        case P_CMD:
            xfer_start(cdb.size(), P_CMD);
            if (xfer_out(cdb.data(), cdb.size())) return -1;
            ph = xph;
            break;
        case P_DIN: {
            xfer_start(len, P_DIN);
            uint32_t g = xfer_in(buf, len);
            if (moved) *moved = g;
            ph = P_STAT;
            break;
        }
        case P_DOUT:
            xfer_start(len, P_DOUT);
            if (xfer_out(buf, len)) return -1;
            ph = P_STAT;
            break;
        case P_STAT: {
            uint8_t s = 0xff;
            xfer_start(1, P_STAT);
            if (xfer_in(&s, 1) == 1) stat = s;
            ph = P_MIN;
            break;
        }
        case P_MIN:
            xfer_start(1, P_MIN);
            xfer_in(&msg, 1);
            if (msg_out) *msg_out = msg;
            ck("ACK left on after the last MESSAGE IN byte", line(L_ACK));
            wr(SCMD, 0xc0);                     // Reset ACK/REQ
            ph = 4;
            break;
        case 4:
            return stat;
        default:
            return -1;
        }
        uint8_t v = wait_ints();
        if (getenv("DBG")) printf("cmd: ph %d ints %02x ssts %02x psns %02x tc %06x\n", ph, v, rr(SSTS), rr(PSNS), get_tc());
        wr(INTS, v);
        if (v & I_SRV) ph = rr(PSNS) & 7;
        else if (v & I_DISC) return stat;
        else if (!(v & I_DONE)) return -1;
    }
    return -1;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    uint8_t sb = 0xff;
    top = new Vmb87030_scsi_bus;
    for (int i = 0; i < NBLK * BLK; i++) disk[i] = (uint8_t)(i * 7 + (i >> 9) * 13);
    top->id_mask = 1 << DISK_ID;
    top->ext_pull = 0;
    top->rst = 1; run(16); top->rst = 0; run(16);

    printf("registers (the boot ROM's register test)\n");
    ckv("SCTL after power on: Reset & Disable", rr(SCTL), 0x80);
    bool onehot = true;
    for (int i = 0; i < 8; i++) { wr(BDID, i); if (rr(BDID) != (1u << i)) onehot = false; }
    ck("BDID reads back as the one bit of the ID written", onehot);
    bool st = true;
    for (int v = 0x80; v < 0x100; v++) { wr(SCTL, v); if (rr(SCTL) != v) st = false; }
    ck("SCTL stores every value with Reset & Disable set", st);
    wr(SCTL, 0x80);
    st = true;
    for (int v = 0; v < 0x100; v += 3) { wr(SCMD, v); if (rr(SCMD) != (v & 7)) st = false; }
    ck("SCMD stores its transfer modifier (bits 2..0) while disabled", st);
    ckv("...and carries nothing out: SSTS idle (TC zero, empty)", rr(SSTS), S_TC0 | S_EMPTY);
    for (int v = 0; v < 0x100; v++) wr(PCTL, v);
    wr(PCTL, 0xff);
    ckv("PCTL keeps bit 7 and the phase", rr(PCTL), 0x87);
    wr(PCTL, 0);
    set_tc(0x5a3cc3);
    ckv("TCH:TCM:TCL", get_tc(), 0x5a3cc3);
    set_tc(1);
    ckv("SSTS: TC not zero", rr(SSTS), S_EMPTY);
    set_tc(0);
    wr(TEMP, 0xa5);
    ckv("TEMP stores (not connected)", rr(TEMP), 0xa5);
    wr(INTS, 0xff);
    ckv("INTS clear", rr(INTS), 0);
    ckv("SERR clear", rr(SERR), 0);

    printf("bus free interrupt (PCTL bit 7)\n");
    wr(BDID, MY_ID);
    wr(SCTL, 0x01);
    wr(PCTL, 0x80);
    run(64);
    ckv("INTS: disconnected (bus free)", rr(INTS), I_DISC);
    ck("INTR with SCTL bit 0", top->intr);
    wr(INTS, I_DISC);
    ckv("cleared by writing the bit", rr(INTS), 0);
    ck("INTR goes", !top->intr);
    run(64);
    ckv("not again while the bus stays free", rr(INTS), 0);
    wr(PCTL, 0);

    printf("selection with no supervisory time (the boot ROM's)\n");
    wr(SCTL, 0x00);
    wr(TEMP, 0x82);                             // ID 1: nobody
    set_tc(4);                                  // TCH:TCM 0, TCL 4
    wr(SCMD, 0x20);
    run(4000);
    ckv("no time-out with N = 0", rr(INTS), 0);
    ck("SSTS busy", rr(SSTS) & S_BUSY);
    ck("SEL on the bus", line(L_SEL));
    ckv("TEMP on the data lines", (~top->line_n >> 10) & 0xff, 0x82);
    wr(INTS, I_TMO);                            // the ROM's termination
    run(64);
    ck("terminated: SEL gone", !line(L_SEL));
    ckv("SSTS idle again", rr(SSTS) & (S_BUSY | S_INIT), 0);

    printf("selection time-out (N = 1: TsL = 542 CLKs)\n");
    set_tc(0x000104);
    uint64_t t0 = nclk;
    wr(SCMD, 0x20);
    uint8_t v = wait_ints();
    uint64_t dt = nclk - t0;
    ckv("INTS: time-out", v, I_TMO);
    if (getenv("DBG")) printf("select to time-out: %llu CLKs\n", (unsigned long long)dt);
    ck("after TWAIT (TCL + 6 = 10 CLKs) and TsL (542 CLKs)", dt >= 542 + 10 && dt <= 542 + 10 + 8);
    ckv("TC reads 0 after the time-out", get_tc(), 0);
    ck("SEL still held until reset", line(L_SEL));
    wr(INTS, I_TMO);
    run(64);
    ck("released after INTS bit 2", !line(L_SEL) && !(rr(SSTS) & S_BUSY));

    printf("NetBSD: TEST UNIT READY, READ, WRITE\n");
    bsd_reset();
    uint8_t msg = 0xff;
    int s = bsd_cmd(DISK_ID, {0, 0, 0, 0, 0, 0}, nullptr, 0, P_STAT, &msg);
    ckv("TEST UNIT READY: status GOOD", s, 0);
    ckv("COMMAND COMPLETE message", msg, 0);
    ckv("the target saw it", host.last_cdb[0], 0x00);
    ck("bus free after", !line(L_BSY) && !line(L_ACK));
    ckv("SSTS not connected", rr(SSTS) & S_INIT, 0);

    uint8_t buf[4 * BLK];
    memset(buf, 0, sizeof buf);
    s = bsd_cmd(DISK_ID, {0x28, 0, 0, 0, 0, 2, 0, 0, 2, 0}, buf, 2 * BLK, P_DIN, &msg);
    ckv("READ(10) of 2 blocks: GOOD", s, 0);
    ck("the data is blocks 2 and 3", !memcmp(buf, disk + 2 * BLK, 2 * BLK));

    // a transfer asking for more than the target sends: service required
    uint32_t moved = 0;
    memset(buf, 0, sizeof buf);
    s = bsd_cmd(DISK_ID, {0x28, 0, 0, 0, 0, 5, 0, 0, 1, 0}, buf, 3 * BLK, P_DIN, &msg, &moved);
    ckv("READ(10) with a longer count: GOOD", s, 0);
    ckv("one block moved, the phase change caught", moved, BLK);
    ck("the data is block 5", !memcmp(buf, disk + 5 * BLK, BLK));

    uint8_t wbuf[BLK];
    for (int i = 0; i < BLK; i++) wbuf[i] = (uint8_t)(0xc3 ^ i);
    s = bsd_cmd(DISK_ID, {0x2a, 0, 0, 0, 0, 9, 0, 0, 1, 0}, wbuf, BLK, P_DOUT, &msg);
    ckv("WRITE(10) of 1 block: GOOD", s, 0);
    ck("the disk has it at block 9", !memcmp(disk + 9 * BLK, wbuf, BLK));

    s = bsd_cmd(DISK_ID, {0x06, 0, 0, 0, 0, 0}, nullptr, 0, P_STAT, &msg);
    ckv("an unknown command: CHECK CONDITION", s, 2);

    printf("selection with ATN: IDENTIFY sets the LUN\n");
    wr(SCMD, 0x60);                             // Set ATN
    ck("ATN on", line(L_ATN));
    ck("selected", bsd_select(DISK_ID));
    for (int i = 0; i < 2000 && !line(L_REQ); i++) clk1();
    ckv("MESSAGE OUT phase", rr(PSNS) & 7, P_MOUT);
    xfer_start(1, P_MOUT);
    wr(SCMD, 0x40);                             // Reset ATN before the last byte
    uint8_t ident = 0x81;
    xfer_out(&ident, 1);
    v = wait_ints(); wr(INTS, v);
    ckv("IDENTIFY sent: command complete", v, I_DONE);
    if (getenv("DBG")) { run(200); printf("after IDENTIFY: ssts %02x psns %02x tc %06x\n", rr(SSTS), rr(PSNS), get_tc()); }
    xfer_start(6, P_CMD);
    uint8_t inq[6] = {0x12, 0, 0, 0, 5, 0};
    xfer_out(inq, 6);
    v = wait_ints(); wr(INTS, v);
    ckv("the target took LUN 1 from IDENTIFY", host.last_lun, 1);
    // DATA IN by hand, as the boot ROM does it: Set ACK/REQ, REQ goes,
    // TEMP read, Reset ACK/REQ
    {
        uint8_t got[5] = {0};
        for (int b = 0; b < 5; b++) {
            for (int i = 0; i < 2000 && !line(L_REQ); i++) clk1();
            wr(SCMD, 0xe0);
            for (int i = 0; i < 2000 && line(L_REQ); i++) clk1();
            run(64);
            top->ext_pull = 0xFFull << 10;     // the data lines no longer the byte (a target that let go)
            run(8);
            got[b] = rr(TEMP);
            top->ext_pull = 0;
            if (getenv("DBG")) printf("manual byte %d: %02x psns %02x lines %05x\n", b, got[b], rr(PSNS), (unsigned)top->line_n);
            wr(SCMD, 0xc0);
        }
        ckv("TEMP keeps each byte after REQ goes: INQUIRY byte 2", got[2], 0x02);
        ckv("... byte 4", got[4], 31);
    }
    // status and message in, by hand (the boot ROM's manual transfer)
    for (int i = 0; i < 2000 && !line(L_REQ); i++) clk1();
    ckv("STATUS phase", rr(PSNS) & 7, P_STAT);
    ckv("TEMP shows the status byte", rr(TEMP), 0);
    wr(SCMD, 0xe0);                             // Set ACK/REQ
    for (int i = 0; i < 2000 && line(L_REQ); i++) clk1();
    ck("REQ drops on ACK", !line(L_REQ));
    wr(SCMD, 0xc0);                             // Reset ACK/REQ
    for (int i = 0; i < 2000 && !line(L_REQ); i++) clk1();
    ckv("MESSAGE IN phase", rr(PSNS) & 7, P_MIN);
    ckv("TEMP shows COMMAND COMPLETE", rr(TEMP), 0);
    wr(PCTL, 0x80);
    wr(SCMD, 0xe0);
    for (int i = 0; i < 2000 && line(L_REQ); i++) clk1();
    wr(SCMD, 0xc0);
    v = wait_ints(); wr(INTS, v);
    ckv("disconnected", v, I_DISC);
    wr(PCTL, 0);

    printf("program mode: the transfer lasts until the buffer is read\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    xfer_start(10, P_CMD);
    uint8_t rd8[10] = {0x28, 0, 0, 0, 0, 4, 0, 0, 1, 0};
    xfer_out(rd8, 10);
    v = wait_ints(); wr(INTS, v);
    xfer_start(8, P_DIN);
    for (int i = 0; i < 4000 && !(rr(SSTS) & S_FULL); i++) clk1();
    run(400);
    ckv("eight bytes in, TC zero: still busy and transferring",
        rr(SSTS), S_INIT | S_BUSY | S_XFR | S_TC0 | S_FULL);
    ckv("no interrupt yet", rr(INTS), 0);
    uint8_t eight[8];
    for (int i = 0; i < 8; i++) eight[i] = rr(DREG);
    ck("the bytes are block 4's first eight", !memcmp(eight, disk + 4 * BLK, 8));
    v = wait_ints(); wr(INTS, v);
    ckv("command complete once read", v, I_DONE);
    // the rest of the block, then status and message
    {
        static uint8_t rest[BLK];
        xfer_start(BLK - 8, P_DIN); xfer_in(rest, BLK - 8);
        v = wait_ints(); wr(INTS, v);
        xfer_start(1, P_STAT); xfer_in(&sb, 1); v = wait_ints(); wr(INTS, v);
        xfer_start(1, P_MIN); xfer_in(&msg, 1); v = wait_ints(); wr(INTS, v);
        wr(SCMD, 0xc0);
        v = wait_ints(); wr(INTS, v);
        ckv("and the command ends: disconnected", v, I_DISC);
    }

    printf("DMA mode: READ(10) of a block over DREQ/DACK\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    xfer_start(10, P_CMD);
    uint8_t rd10[10] = {0x28, 0, 0, 0, 0, 7, 0, 0, 1, 0};
    xfer_out(rd10, 10);
    v = wait_ints(); wr(INTS, v);
    set_tc(BLK); wr(PCTL, P_DIN); wr(SCMD, 0x80);   // Transfer, DMA
    std::vector<uint8_t> got;
    for (int i = 0; i < 400000 && got.size() < (size_t)BLK; i++) {
        if (top->dreq) {
            top->dack = 1; top->eval();
            got.push_back(top->dack_dout);
            clk1();
        } else clk1();
    }
    ck("512 bytes by DMA", got.size() == (size_t)BLK);
    ck("block 7", got.size() == (size_t)BLK && !memcmp(got.data(), disk + 7 * BLK, BLK));
    v = wait_ints(); wr(INTS, v);
    ckv("transfer complete", v, I_DONE);
    sb = 0xff;
    xfer_start(1, P_STAT); xfer_in(&sb, 1);
    v = wait_ints(); wr(INTS, v);
    xfer_start(1, P_MIN); xfer_in(&msg, 1);
    v = wait_ints(); wr(INTS, v);
    wr(SCMD, 0xc0);
    v = wait_ints(); wr(INTS, v);
    ckv("status GOOD, then disconnected", (sb << 8) | v, I_DISC);

    printf("DMA mode: WRITE(10) of a block over DREQ/DACK (the card's DMA out)\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    xfer_start(10, P_CMD);
    uint8_t wr10[10] = {0x2a, 0, 0, 0, 0, 11, 0, 0, 1, 0};
    xfer_out(wr10, 10);
    v = wait_ints(); wr(INTS, v);
    set_tc(BLK); wr(PCTL, P_DOUT); wr(SCMD, 0x80);   // Transfer, DMA
    {
        static uint8_t pat[BLK];
        for (int i = 0; i < BLK; i++) pat[i] = (uint8_t)(0x5a ^ (i * 3));
        static uint8_t b10[BLK], b12[BLK];
        memcpy(b10, disk + 10 * BLK, BLK); memcpy(b12, disk + 12 * BLK, BLK);
        size_t sent = 0;
        for (int i = 0; i < 400000 && sent < (size_t)BLK; i++) {
            if (top->dreq) {
                top->dack = 1; top->dack_din = pat[sent++]; top->eval();
                clk1();
            } else {
                // a DACK with no DREQ (the buffer full) must take nothing
                if (sent > 10 && (i % 5) == 0) { top->dack = 1; top->dack_din = 0xEE; top->eval(); }
                clk1();
            }
        }
        ck("512 bytes by DMA", sent == (size_t)BLK);
        v = wait_ints(); wr(INTS, v);
        ckv("transfer complete", v, I_DONE);
        sb = 0xff;
        xfer_start(1, P_STAT); xfer_in(&sb, 1);
        v = wait_ints(); wr(INTS, v);
        xfer_start(1, P_MIN); xfer_in(&msg, 1);
        v = wait_ints(); wr(INTS, v);
        wr(SCMD, 0xc0);
        v = wait_ints(); wr(INTS, v);
        ckv("status GOOD, then disconnected", (sb << 8) | v, I_DISC);
        ck("the disk has the block at 11, in order", !memcmp(disk + 11 * BLK, pat, BLK));
        ck("... and blocks 10 and 12 are as they were", !memcmp(disk + 10 * BLK, b10, BLK) && !memcmp(disk + 12 * BLK, b12, BLK));
    }

    printf("DMA mode: a count above the data; service required, and the buffer drains over DMA\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    xfer_start(10, P_CMD);
    uint8_t rd13[10] = {0x28, 0, 0, 0, 0, 13, 0, 0, 1, 0};
    xfer_out(rd13, 10);
    v = wait_ints(); wr(INTS, v);
    set_tc(BLK + 64); wr(PCTL, P_DIN); wr(SCMD, 0x80);   // Transfer, DMA: 64 more than there is
    {
        std::vector<uint8_t> got2;
        long srv_at = -1;
        for (int i = 0; i < 800000 && got2.size() < (size_t)BLK; i++) {
            if ((i % 60) == 0 && top->dreq) {                 // a slow DMA: the buffer is full when the phase changes
                top->dack = 1; top->eval();
                got2.push_back(top->dack_dout);
            }
            clk1();
            if (srv_at < 0 && top->intr) srv_at = (long)got2.size();
        }
        ck("service required came before the DMA had all the bytes", srv_at > 0 && srv_at < BLK);
        ck("512 bytes by DMA, all of them", got2.size() == (size_t)BLK);
        ck("block 13", got2.size() == (size_t)BLK && !memcmp(got2.data(), disk + 13 * BLK, BLK));
        run(200);
        v = rr(INTS);
        ckv("service required", v & 0x18, 0x08);
        ckv("the buffer is empty and the transfer is over", rr(SSTS) & (S_XFR | S_EMPTY), S_EMPTY);
        ckv("TC counts the 512 bytes taken from the bus", get_tc(), 64);
        wr(INTS, v);
        // PCTL to the phase the target wants, status and message by hand as before
        xfer_start(1, P_STAT); xfer_in(&sb, 1);
        v = wait_ints(); wr(INTS, v);
        xfer_start(1, P_MIN); xfer_in(&msg, 1);
        v = wait_ints(); wr(INTS, v);
        wr(SCMD, 0xc0);
        v = wait_ints(); wr(INTS, v);
        ckv("and the command ends: disconnected", v, I_DISC);
    }

    printf("DMA mode: a WRITE with a count above the data; service required, the prefetched bytes stay\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    xfer_start(10, P_CMD);
    uint8_t wr14[10] = {0x2a, 0, 0, 0, 0, 14, 0, 0, 1, 0};
    xfer_out(wr14, 10);
    v = wait_ints(); wr(INTS, v);
    set_tc(BLK + 64); wr(PCTL, P_DOUT); wr(SCMD, 0x80);   // Transfer, DMA: 64 more than the target takes
    tgt_div = 24;                                         // a slow target: the buffer is full when its phase changes
    {
        static uint8_t pat2[BLK + 64];
        for (int i = 0; i < BLK + 64; i++) pat2[i] = (uint8_t)(0xa5 ^ (i * 5));
        size_t sent = 0;
        bool srv = false;
        for (int i = 0; i < 800000 && !srv; i++) {
            if (top->dreq && sent < sizeof pat2) {
                top->dack = 1; top->dack_din = pat2[sent++]; top->eval();
            }
            clk1();
            if (top->intr) srv = true;
        }
        tgt_div = 1;
        ck("service required", srv);
        run(200);
        v = rr(INTS);
        ckv("... it is bit 3", v & 0x18, 0x08);
        ck("the DMA was asked for bytes the target did not take (the prefetch)", sent > (size_t)BLK);
        ckv("the transfer has stopped", rr(SSTS) & S_XFR, 0);
        ck("the prefetched bytes are still in the buffer", !(rr(SSTS) & S_EMPTY));
        ck("and the SPC asks for no more", !top->dreq);
        ck("the disk has block 14, the first 512 bytes", !memcmp(disk + 14 * BLK, pat2, BLK));
        wr(SCTL, 0x10 | 0x04 | 0x02 | 0x40);    // control reset: the buffer is emptied
        wr(SCTL, 0x10 | 0x04 | 0x02 | 0x01);
        wr(INTS, v);
        xfer_start(1, P_STAT); xfer_in(&sb, 1);
        v = wait_ints(); wr(INTS, v);
        xfer_start(1, P_MIN); xfer_in(&msg, 1);
        v = wait_ints(); wr(INTS, v);
        wr(SCMD, 0xc0);
        v = wait_ints(); wr(INTS, v);
        ckv("and the command ends: disconnected", v, I_DISC);
    }

    printf("SCMD reads back the transfer modifier only (the manual's Table 3.2.2): HP-UX reads it, changes a bit and writes it\n");
    wr(INTS, 0xff);
    ck("selected", bsd_select(DISK_ID));
    wr(SCMD, 0x84);
    ckv("a read of SCMD after a Transfer: program mode (bit 2) and nothing of the command code", rr(SCMD), 0x04);
    wr(SCMD, 0xe9);
    ckv("... Term. Mode (bit 0) too, not RST Out or Intercept Xfer", rr(SCMD), 0x01);
    wr(SCMD, 0xc0);
    run(40);
    wr(INTS, 0xff);

    printf("RST out and in\n");
    wr(SCMD, 0x10);
    run(32);
    ck("RST out on the bus", line(L_RST));
    ckv("SSTS shows RST", rr(SSTS) & S_RST, S_RST);
    ckv("own RST is not a reset condition", rr(INTS) & I_RST, 0);
    wr(SCMD, 0x00);
    run(32);
    ck("RST released", !line(L_RST));
    wr(SCTL, 0x10 | 0x04 | 0x02);               // interrupts masked
    top->ext_pull = 1;                          // somebody else's RST
    run(32);
    top->ext_pull = 0;
    run(32);
    ckv("reset condition", rr(INTS) & I_RST, I_RST);
    ck("INTR even with SCTL bit 0 clear", top->intr);
    wr(INTS, I_RST);

    printf("the /RST pin\n");
    wr(BDID, 5);
    top->hrst = 1; run(8); top->hrst = 0; run(8);
    ckv("SCTL Reset & Disable", rr(SCTL), 0x80);
    ckv("BDID kept", rr(BDID), 0x20);
    ckv("INTS clear", rr(INTS), 0);

    printf("%d checks, %d failed (%llu clocks)\n", checks, fails, (unsigned long long)ncyc);
    delete top;
    return fails ? 1 : 0;
}
