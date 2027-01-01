// tb_wd33c93_scsi_bus.cpp - the WD33C93A and the RTL SCSI target
// (rtl/scsi/scsi_target.sv) on one bus, with a C++ disk behind the
// target's host port, driven the way Linux's drivers/scsi/wd33c93.c
// drives the chip.
//
//     make check-wd33c93_scsi_bus
//
// The sequences are Linux's (read there, not copied): reset_wd33c93()'s
// Own ID with EAF and RAF, Reset, the Queue Tag probe; wd33c93_execute()'s
// Select-with-ATN-and-Transfer with the CDB size in Own ID, DPD for a
// read, ER in Source ID, the count, single-byte DMA (A3000, A2091,
// MVME147) or burst (SGI); and the manual path -- Select with ATN, then
// Transfer Info per phase as the service-required interrupts ask, the
// message in byte by byte with Negate ACK.
//
// Expected values come from the data sheet (status codes pp.17-20,
// Command Phase p.30, Reset p.24) and from the SCSI commands themselves
// (the disk's contents); none was taken from a run of the RTL.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd33c93_scsi_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vwd33c93_scsi_bus *top;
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

enum { OWN = 0x00, CTRL = 0x01, TMO = 0x02, CDB1 = 0x03, TLUN = 0x0F, CPH = 0x10,
       SYNC = 0x11, TCH = 0x12, DEST = 0x15, SRC = 0x16, STAT = 0x17, CMD = 0x18,
       DATA = 0x19, QTAG = 0x1A };
enum { A_INT = 0x80, A_LCI = 0x40, A_BSY = 0x20, A_DBR = 0x01, A_CIP = 0x10 };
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
        memcpy(inq + 16, "WD33C93 DISK    ", 16);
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

// ---- clocking: 4 core clocks per CLK ----------------------------------

static const int DIV = 4;
static int pc;
static void clk1() {
    top->clk_en = (pc == 0);
    top->tgt_tick = 1;
    host_pre();
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    top->cs = 0; top->dack = 0;
    top->eval();
    pc = (pc + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// the host's own speed: clocks of idle bus after every register access (0:
// back to back; the sweep below sets it to place the service request
// against a driver's accesses)
static int gap = 0;
static uint8_t acc(int a0, int rw, uint8_t v) {
    top->cs = 1; top->rw = rw; top->a0 = a0; top->din = v; top->dp_in = 1;
    top->eval();
    uint8_t r = top->dout;
    clk1();
    run(DIV);
    if (gap) run(gap);
    return r;
}
static uint8_t aux() { return acc(0, 1, 0); }
static uint8_t rr(uint8_t r) { acc(0, 0, r); return acc(1, 1, 0); }
static void wr(uint8_t r, uint8_t v) { acc(0, 0, r); acc(1, 0, v); }
static void set_tc(uint32_t n) {
    acc(0, 0, TCH); acc(1, 0, n >> 16); acc(1, 0, n >> 8); acc(1, 0, n);
}
static uint32_t get_tc() {
    acc(0, 0, TCH);
    uint32_t v = acc(1, 1, 0) << 16;
    v |= acc(1, 1, 0) << 8;
    return v | acc(1, 1, 0);
}
static bool wait_int(int max = 2000000) {
    for (int i = 0; i < max; i++) { if (top->irq) return true; clk1(); }
    return false;
}

// ---- Linux's sequences -----------------------------------------------

// reset_wd33c93(): Own ID with EAF | RAF | id | FS, Control, Sync, Reset;
// the status says A (01) or the original (00); a Queue Tag that reads
// back says B
static void linux_reset() {
    wr(OWN, 0x08 | 0x20 | MY_ID | 0x40);        // EAF RAF, FS_12_15 (A3000)
    wr(CTRL, 0x04 | 0x08);
    wr(SYNC, 0x20);
    wr(CMD, 0x00);
    wait_int();
}

static int sat_lun = 0;
// one select-and-transfer; dma: 0 polled, 1 single-byte, 2 burst
static uint8_t linux_sat(const std::vector<uint8_t> &cdb, uint8_t *buf, uint32_t n,
                         bool rd, int dma) {
    wr(DEST, DISK_ID | (rd ? 0x40 : 0x00));      // DPD for a read
    wr(SRC, 0x80);                               // ER
    wr(TLUN, sat_lun);
    wr(SYNC, 0x20);
    acc(0, 0, CDB1);
    for (uint8_t b : cdb) acc(1, 0, b);
    wr(OWN, cdb.size());                         // the CDB size (p.10)
    set_tc(n);
    wr(CTRL, 0x04 | 0x08 | (dma == 1 ? 0x80 : dma == 2 ? 0x20 : 0x00));
    wr(CMD, 0x08);
    uint32_t k = 0;
    int max_burst = 0, run_ = 0, past = 0;
    for (int i = 0; i < 4000000 && !top->irq; i++) {
        if (dma) {
            // a DMA controller does not know the count: DRQ after the
            // last byte out would be answered with one byte too many
            if (top->drq && k >= n && !rd) past++;
            if (top->drq && k < n) {
                top->dack = 1; top->dack_rw = rd;
                top->dack_din = rd ? 0 : buf[k];
                top->eval();
                if (rd) buf[k] = top->dack_dout;
                k++;
                if (++run_ > max_burst) max_burst = run_;
            } else if (!top->drq) run_ = 0;
            clk1();
        } else {
            uint8_t a = aux();
            if (a & A_DBR) {
                if (rd) buf[k++] = rr(DATA);
                else wr(DATA, buf[k++]);
            }
        }
    }
    char w[100];
    snprintf(w, sizeof w, "  %u of %u bytes moved (%s)", k, n,
             dma == 1 ? "single-byte DMA" : dma == 2 ? "burst" : "polled");
    ckv(w, k, n);
    if (dma == 1) ck("  single-byte DMA: one byte per DRQ (p.12)", n == 0 || max_burst == 1);
    if (dma && !rd) ckv("  out: no DRQ once the count is in the chip", past, 0);
    // burst out: DRQ stays while there is room, so the 12-byte FIFO fills
    // in one run (p.12 DM 001, p.24 6.2.21)
    if (dma == 2 && n > 16 && !rd)
        ck("  burst out: at least twelve bytes in one run of DRQ (p.12, p.24)", max_burst >= 12);
    return rr(STAT);
}

// ---- the race of d8275ffe283 against the service request ----------------
//
// U-Boot's SPL d8275ffe283 (scsi_wd33c93.c) after a Select without ATN:
//   wait_int reads the status (11), the three Transfer Count writes, then
//   do_cmd(): a read of the status "to clear any left over interrupt", one
//   pass of aux status + Command Phase, and the write of Transfer Info.
// The service request (88) decides what that sequence does, by when it
// lands against those accesses:
//   SWALLOWED  before the clearing read: the read takes it, the command goes
//   HANG       between the clearing read and the command write: the command
//              is ignored, aux reads C0, and the driver waits for a DBR that
//              never comes (the MVME147)
//   MISSED     after the command write: the chip has taken it (and drops the
//              request, doc "Unverified facts": unverified on a real chip)
// a872fcdd9ed waits for INT after the select and reads the request first.
// The chip, the target and their wire are the same in every trial; what
// moves is the host, `gap` clocks of idle bus after every access, which puts
// the 88 earlier or later among its accesses just as a slower target would.

static void full_reset() {
    top->rst = 1; top->mr = 0;
    run(16);
    top->rst = 0;
    run(8);
    host.acked = false;
}

// reset, Own ID without EAF, Select without ATN; returns after the status
// read that takes the Select's 11
static void select_wo_atn() {
    full_reset();
    run(400);
    for (int i = 0; i < 1000 && (aux() & A_INT); i++) { rr(STAT); run(400); }   // whatever the reset left
    wr(OWN, MY_ID);
    wr(CMD, 0x00);
    wait_int();
    rr(STAT);
    run(400);
    for (int i = 0; i < 1000 && (aux() & A_INT); i++) { rr(STAT); run(400); }
    wr(CTRL, 0x00);
    wr(TMO, 0x1F);
    wr(DEST, DISK_ID);
    wr(CMD, 0x07);
    for (int i = 0; i < 100000 && !(aux() & A_INT); i++) {}   // wait_int's poll
    (void)rr(STAT);                              // 11
}

enum { R_MISSED, R_HANG, R_SWALLOWED };      // in the order a slowing host meets them
static const char *rname[] = { "missed", "HANG", "swallowed" };
static int hangs, hangs_bad;
static int d8275_trial(int g) {
    select_wo_atn();
    gap = g;
    wr(0x14, 6); wr(0x13, 0); wr(0x12, 0);       // the Transfer Count
    uint8_t cv = rr(STAT);                       // "clear any left over interrupt"
    uint8_t a = aux(); (void)a;
    rr(CPH);
    wr(CMD, 0x20);
    uint8_t after = aux();
    int r = cv == 0x88 ? R_SWALLOWED : (after & A_LCI) ? R_HANG : R_MISSED;
    // what the outcome means: a taken command asks for its CDB (DBR); an
    // ignored one never will
    bool dbr = false;
    for (int i = 0; i < 400 && !dbr; i++) { if (aux() & A_DBR) dbr = true; }
    gap = 0;
    if (r == R_HANG) { hangs++; if ((after & (A_INT | A_LCI)) != (A_INT | A_LCI) || dbr) hangs_bad++; }
    else if (!dbr) { printf("  FAIL g=%d %s: no DBR\n", g, rname[r]); fails++; checks++; }
    return r;
}

// a872fcdd9ed: after the select's status, wait for INT and read it (88),
// then the same accesses
static bool a872_trial(int g) {
    select_wo_atn();
    gap = g;
    for (int i = 0; i < 100000 && !(aux() & A_INT); i++) {}
    bool ok = rr(STAT) == 0x88;
    wr(0x14, 6); wr(0x13, 0); wr(0x12, 0);
    rr(STAT);
    aux(); rr(CPH);
    wr(CMD, 0x20);
    ok = ok && !(aux() & A_LCI);
    bool dbr = false;
    for (int i = 0; i < 400 && !dbr; i++) { if (aux() & A_DBR) dbr = true; }
    gap = 0;
    return ok && dbr;
}

static void t_race_sweep() {
    printf("d8275ffe283's sequence against the service request, by host speed\n");
    // when the request lands: clocks after the status read that took the 11
    select_wo_atn();
    int t88 = 0;
    while (!top->irq && t88 < 100000) { clk1(); t88++; }
    printf("  the service request lands %d clocks (%.2f us at 77 MHz) after the select's status is read\n",
           t88, t88 / 77.0);
#ifdef SLOW_REQ
    // the host reads the status a few clocks after INT, long before this
    // target's REQ: the request is SR_DLY after the REQ, 385 ticks later
    // than in the bench with a quick target (2017 clocks)
    ck("  the target's REQ latency is in it (SEL_REQ_DLY = 385 ticks)", t88 > 2396 && t88 < 2406);
#else
    ck("  with no REQ latency the request is SR_DLY after the status read (500 Tcyc of 4 clocks)", t88 > 1900 && t88 < 2200);
#endif
    int first[3] = {-1, -1, -1}, last[3] = {-1, -1, -1}, prev = -1, order = 0, bad872 = 0;
    printf("  host access every (clocks | us)  d8275            a872\n");
    int step = 1;
    for (int g = 0; g <= 2 * t88 / 4 + 40; g += step) {
        int r = d8275_trial(g);
        bool ok = a872_trial(g);
        if (!ok) bad872++;
        if (first[r] < 0) first[r] = g;
        last[r] = g;
        if (r < prev) order++;
        if (r != prev || !ok || g % (t88 / 6 + 1) < step)
            printf("  %5d | %6.2f               %-10s        %s\n", g + 5, (g + 5) / 77.0, rname[r], ok ? "ok" : "FAIL");
        prev = r;
        step = g < 30 ? 1 : t88 / 48 + 1;
    }
    // the three outcomes, in that order with the host slowing down
    ck("  a fast host misses the window: the command is taken before the request", first[R_MISSED] == 0);
    ck("  a host of the right speed hangs (aux C0)", first[R_HANG] > 0);
    ck("  a slow host has the request swallowed by the clearing read", first[R_SWALLOWED] > first[R_HANG]);
    ckv("  the outcomes run missed, hang, swallowed with no return", order, 0);
    ckv("  every hang is aux C0 with no DBR, ever", hangs_bad, 0);
    ckv("  a872fcdd9ed's sequence works at every speed", bad872, 0);
    if (first[R_HANG] >= 0)
        printf("  hang window: host accesses every %d..%d clocks (%.2f..%.2f us)\n",
               first[R_HANG] + 5, last[R_HANG] + 5, (first[R_HANG] + 5) / 77.0, (last[R_HANG] + 5) / 77.0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vwd33c93_scsi_bus;
    top->id_mask = 1 << DISK_ID;
    top->ext_pull = 0;
    top->rst = 1; top->mr = 0;
    run(16);
    top->rst = 0;
    run(8);
    for (int i = 0; i < NBLK * BLK; i++) disk[i] = (uint8_t)(i * 7 + (i >> 9));

    printf("reset and the chip probe (Linux reset_wd33c93)\n");
    rr(STAT);
    linux_reset();
    ckv("Reset with EAF: 01, an A or a B (p.19)", rr(STAT), 0x01);
    ckv("CDB1 after Reset on an A: zeroed (p.24; RAF is a B feature)", rr(CDB1), 0x00);
    wr(QTAG, 0xA5);
    ckv("Queue Tag reads FF: an A, not a B (p.8 note 2)", rr(QTAG), 0xFF);
    wr(TMO, 0x20);

    printf("INQUIRY by select-and-transfer, single-byte DMA (A3000, A2091, MVME147)\n");
    uint8_t inq[36];
    uint8_t s = linux_sat({0x12, 0, 0, 0, 36, 0}, inq, 36, true, 1);
    ckv("16 after the target lets the bus go, EDI set (p.30)", s, 0x16);
    ck("the INQUIRY data", !memcmp(inq + 8, "RETROCHP", 8));
    ckv("status GOOD in Target LUN (p.30)", rr(TLUN), 0x00);
    ckv("command phase 60 (p.30)", rr(CPH), 0x60);
    ckv("the target saw a six-byte CDB", host.last_len, 6);
    ckv("... for LUN 0 from the IDENTIFY", host.last_lun, 0);

    printf("WRITE(10) of one block, single-byte DMA (A3000)\n");
    {
        std::vector<uint8_t> w1(BLK);
        for (int i = 0; i < BLK; i++) w1[i] = (uint8_t)(0xC3 ^ i);
        s = linux_sat({0x2a, 0, 0, 0, 0, 6, 0, 0, 1, 0}, w1.data(), BLK, false, 1);
        ckv("write: 16", s, 0x16);
        ck("block 6 on the disk", !memcmp(disk + 6 * BLK, w1.data(), BLK));
        ck("nothing left in the FIFO: DBR clear (p.7)", !(aux() & A_DBR));
    }

    printf("WRITE(10) and READ(10) of two blocks, burst (SGI)\n");
    std::vector<uint8_t> wbuf(2 * BLK), rbuf(2 * BLK);
    for (int i = 0; i < 2 * BLK; i++) wbuf[i] = (uint8_t)(0x5A ^ i ^ (i >> 8));
    s = linux_sat({0x2a, 0, 0, 0, 0, 4, 0, 0, 2, 0}, wbuf.data(), 2 * BLK, false, 2);
    ckv("write: 16", s, 0x16);
    ckv("the target saw a ten-byte CDB (group 1, p.24)", host.last_len, 10);
    ck("blocks 4 and 5 on the disk", !memcmp(disk + 4 * BLK, wbuf.data(), 2 * BLK));
    s = linux_sat({0x28, 0, 0, 0, 0, 4, 0, 0, 2, 0}, rbuf.data(), 2 * BLK, true, 2);
    ckv("read: 16", s, 0x16);
    ck("read back what was written", rbuf == wbuf);
    ckv("count zero (p.14)", get_tc(), 0);

    uint8_t none0[1];
    printf("READ(10) by polled I/O\n");
    s = linux_sat({0x28, 0, 0, 0, 0, 1, 0, 0, 1, 0}, rbuf.data(), BLK, true, 0);
    ckv("read: 16", s, 0x16);
    ck("block 1", !memcmp(rbuf.data(), disk + BLK, BLK));

    printf("LUN 2 by the IDENTIFY (p.29: 1 r 0 0 0 LUN)\n");
    sat_lun = 2;
    s = linux_sat({0x00, 0, 0, 0, 0, 0}, none0, 0, true, 1);
    ckv("TEST UNIT READY: 16", s, 0x16);
    ckv("the target took LUN 2 from the IDENTIFY", host.last_lun, 2);
    sat_lun = 0;

    printf("an unknown command: CHECK CONDITION\n");
    uint8_t none[1];
    s = linux_sat({0xC1, 0, 0, 0, 0, 0}, none, 0, true, 1);
    ckv("completes 16", s, 0x16);
    ckv("CHECK CONDITION in Target LUN (p.30)", rr(TLUN), 0x02);

    printf("the manual path: Select with ATN, Transfer Info per phase\n");
    wr(DEST, DISK_ID);
    wr(CTRL, 0x04 | 0x08);
    wr(CMD, 0x06);
    wait_int();
    ckv("select: 11 (p.18)", rr(STAT), 0x11);
    wait_int();
    ckv("MESSAGE OUT asked: 8E (p.20)", rr(STAT), 0x8E);
    // IDENTIFY then a synchronous request, which this target rejects
    uint8_t mout[6] = {0x80, 0x01, 0x03, 0x01, 0x19, 0x08};
    set_tc(6);
    wr(CMD, 0x20);
    int k = 0;
    while (k < 6) { uint8_t a = aux(); if (a & A_INT) break; if (a & A_DBR) wr(DATA, mout[k++]); }
    wait_int();
    ckv("six message bytes", k, 6);
    ckv("then MESSAGE IN (the target's reject): 1F (p.18)", rr(STAT), 0x1F);
    wr(CMD, 0x80 | 0x20);
    uint8_t m = 0;
    for (;;) { uint8_t a = aux(); if (a & A_DBR) m = rr(DATA); if (a & A_INT) break; }
    ckv("message in: paused 20 (p.18)", rr(STAT), 0x20);
    ckv("... MESSAGE REJECT", m, 0x07);
    wr(CMD, 0x03);
    wait_int();
    ckv("Negate ACK, then the target asks for the command: 8A", rr(STAT), 0x8A);
    uint8_t tur[6] = {0, 0, 0, 0, 0, 0};
    set_tc(6);
    wr(CMD, 0x20);
    k = 0;
    while (k < 6) { uint8_t a = aux(); if (a & A_INT) break; if (a & A_DBR) wr(DATA, tur[k++]); }
    wait_int();
    ckv("TEST UNIT READY sent, STATUS asked: 1B", rr(STAT), 0x1B);
    ckv("the target got it", host.last_cdb[0], 0x00);
    wr(CMD, 0x80 | 0x20);
    for (;;) { uint8_t a = aux(); if (a & A_DBR) m = rr(DATA); if (a & A_INT) break; }
    ckv("status byte, MESSAGE IN asked: 1F", rr(STAT), 0x1F);
    ckv("... GOOD", m, 0x00);
    wr(CMD, 0x80 | 0x20);
    for (;;) { uint8_t a = aux(); if (a & A_DBR) m = rr(DATA); if (a & A_INT) break; }
    ckv("COMMAND COMPLETE: paused 20", rr(STAT), 0x20);
    ckv("... byte 00", m, 0x00);
    wr(CMD, 0x03);
    wait_int();
    ckv("Negate ACK, bus free: 85 (p.20)", rr(STAT), 0x85);

    printf("U-Boot's path: Select without ATN, Transfer Info with a count, a short INQUIRY\n");
    // drivers/scsi/scsi_wd33c93.c: a normal-mode chip (Own ID 7, no EAF),
    // polled I/O, Transfer Info for the CDB (DBR), then for the data with
    // the count of the whole buffer (INQUIRY asks for 255 and a disk sends
    // 36), then single-byte Transfer Info for the status and the message,
    // Negate ACK. INT is checked before DBR, as that driver does.
    wr(OWN, MY_ID);
    wr(CMD, 0x00);
    wait_int();
    ckv("Reset without EAF: 00 (p.19)", rr(STAT), 0x00);
    wr(CTRL, 0x00);
    wr(TMO, 0x1F);
    wr(DEST, DISK_ID);
    // d8275ffe283's sequence: Transfer Info straight after the select's
    // status. On the real chip the service request is already pending and
    // the command is ignored (LCI): U-Boot's SPL hung there.
    wr(CMD, 0x07);
    wait_int();
    run(2000);                                   // the target's REQ is due
    ckv("select without ATN: 11", rr(STAT), 0x11);
    run(3000);                                   // and SR_DLY after this read the request
    set_tc(6);
    wr(CMD, 0x20);
    ckv("the old sequence's Transfer Info is ignored: INT + LCI (C0)", aux() & (A_INT | A_LCI), A_INT | A_LCI);
    ckv("... the request that was pending: 88", rr(STAT), 0x88);
    ck("... and nothing is transferring", !(aux() & (A_BSY | A_CIP)));
    // a872fcdd9ed's sequence: it took that service request (88) before
    // writing Transfer Info, which now goes through
    uint8_t cdb6[6] = {0x12, 0, 0, 0, 255, 0};
    set_tc(6);
    wr(CMD, 0x20);
    k = 0;
    while (k < 6) { uint8_t a = aux(); if (a & A_INT) break; if (a & A_DBR) wr(DATA, cdb6[k++]); }
    wait_int();
    ckv("six CDB bytes", k, 6);
    ckv("then DATA IN asked: 19", rr(STAT), 0x19);
    ckv("the target got an INQUIRY for 255", host.last_cdb[4], 255);
    uint8_t ib[255];
    set_tc(255);
    wr(CMD, 0x20);
    k = 0;
    for (;;) {
        uint8_t a = aux();
        if (a & A_INT) break;
        if (a & A_DBR) { ib[k++] = rr(DATA); run(300); }   // a 25 MHz 68030 is slower than the target
    }
    ckv("INT came only after the last byte was read: 36 bytes", k, 36);
    ck("the INQUIRY data", !memcmp(ib + 8, "RETROCHP", 8));
    ckv("the target went to STATUS before the count ran out: unexpected phase 4B (p.19)", rr(STAT), 0x4B);
    ckv("the count holds what was not transferred (p.14)", get_tc(), 255 - 36);
    wr(CMD, 0x80 | 0x20);
    for (;;) { uint8_t a = aux(); if (a & A_DBR) m = rr(DATA); if (a & A_INT) break; }
    ckv("still connected: single-byte Transfer Info takes the status, MESSAGE IN asked: 1F", rr(STAT), 0x1F);
    ckv("... GOOD", m, 0x00);
    // the message in, with a host slower than the chip (a 25 MHz 68030): the
    // paused interrupt is up with the byte still in Data (modelled, no
    // document: doc/wd33c93.md "Interrupts"), and the driver must take the
    // byte before it looks at INT
    wr(CMD, 0x80 | 0x20);
    run(300);
    uint8_t am = aux();
    ckv("COMMAND COMPLETE: INT and DBR in one poll", am & (A_INT | A_DBR), A_INT | A_DBR);
    m = rr(DATA);
    ckv("... the byte is still in Data: 00", m, 0x00);
    ckv("... paused 20", rr(STAT), 0x20);
    wr(CMD, 0x03);
    wait_int();
    ckv("Negate ACK, bus free: 85", rr(STAT), 0x85);

    printf("nobody at ID 5\n");
    wr(DEST, 5); wr(TMO, 1);
    wr(CMD, 0x08);
    wait_int(4000000);
    ckv("select-and-transfer times out: 42 (p.19)", rr(STAT), 0x42);
    ck("the bus is free afterwards", (top->line_n & 0x3ff00) == 0x3ff00);

    printf("RST from the board while connected\n");
    wr(DEST, DISK_ID); wr(TMO, 0x20);
    wr(CMD, 0x06);
    wait_int(); rr(STAT);
    wait_int(); rr(STAT);                        // 8E
    top->ext_pull = 1;                           // RST
    run(400);
    top->ext_pull = 0;
    ck("the target dropped off the bus on RST", !top->busy);
    ck("the chip sees bus free: 85 (p.20; it has no RST pin)", wait_int());
    ckv("... 85", rr(STAT), 0x85);

    t_race_sweep();

    printf("tb_wd33c93_scsi_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
