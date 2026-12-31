// tb_esp_scsi_bus.cpp - the 53C96 and the SCSI target together on one
// bus, with a C++ disk behind the target's host port, driven through the
// chip's CPU port and the pseudo-DMA port the way the software does it.
//
//     make check-esp_scsi_bus
//
// Two drivers are played:
//
//   * Linux (drivers/scsi/esp_scsi.c + mac_esp.c): select with ATN by
//     DMA, the IDENTIFY message and the CDB written through the
//     pseudo-DMA port in 16-bit moves with a final byte move for an odd
//     count; DATA IN/OUT by a DMA transfer information command and the
//     pseudo-DMA loop (wait for DRQ, move words, then for a read wait for
//     the FIFO to empty and read the residual from the transfer counter);
//     then initiator command complete and message accepted.
//   * the Quadra ROM (qtrace/esp-seq.txt): select without ATN by DMA
//     with a count of one, five CDB bytes through the FIFO register and
//     the last by pseudo-DMA.
//
// Expected values come from the NCR data sheet (interrupt and sequence
// step tables 8-11, pages 18-19; status register, page 15) and from the
// SCSI commands themselves (the disk's contents); none was taken from a
// run of the RTL.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#ifdef ESP_DACK
#include "Vesp53c96_scsi_bus.h"
typedef Vesp53c96_scsi_bus Top;
#else
#include "Vesp_scsi_bus.h"
typedef Vesp_scsi_bus Top;
#endif
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Top *top;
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

enum { TCL = 0, TCM = 1, FIFO = 2, CMD = 3, STAT = 4, DEST = 4, INTR = 5,
       TMO = 5, SEQ = 6, FFLAGS = 7, CFG1 = 8, CCF = 9, CFG2 = 11, CFG3 = 12 };
enum { PH_DOUT = 0, PH_DIN = 1, PH_CMD = 2, PH_STAT = 3, PH_MOUT = 6, PH_MIN = 7 };

// ---- the disk behind the target ---------------------------------------

static const int BLK = 512, NBLK = 64;
static uint8_t disk[NBLK * BLK];
static const int MY_ID = 7;

struct Host {
    bool acked = false, rsp_sent = false;
    int dir = 0;
    uint32_t len = 0;
    uint8_t status = 0;
    std::vector<uint8_t> din;   // bytes to send in DATA IN
    size_t dpos = 0;
    std::vector<uint8_t> dout;  // bytes received in DATA OUT
    uint32_t wr_lba = 0;
    int ncmds = 0;
    uint8_t last_cdb[16];
    int last_len = 0, last_lun = -1, last_id = -1;
    bool stall = false;         // hold do_ready / di_valid low on odd clocks
    bool not_ready = false;     // a CD-ROM with no disc: CHECK CONDITION but INQUIRY
} host;

static void host_command() {
    uint8_t cdb[16];
    for (int i = 0; i < 16; i++)
        cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
    memcpy(host.last_cdb, cdb, 16);
    host.last_len = top->cmd_len;
    host.last_lun = top->cmd_lun;
    host.last_id = top->cmd_id;
    host.ncmds++;
    host.din.clear(); host.dout.clear(); host.dpos = 0;
    host.dir = 0; host.len = 0; host.status = 0;
    uint32_t lba, n;
    if (host.not_ready && cdb[0] != 0x12) { host.status = 2; return; }
    switch (cdb[0]) {
    case 0x00: break;                                   // TEST UNIT READY
    case 0x12: {                                        // INQUIRY
        uint8_t inq[36] = {0x00, 0x00, 0x02, 0x02, 31, 0, 0, 0};
        memcpy(inq + 8, "MACCHIPS", 8);
        memcpy(inq + 16, "FPGA DISK       ", 16);
        memcpy(inq + 32, "0001", 4);
        n = cdb[4] < 36 ? cdb[4] : 36;
        host.din.assign(inq, inq + n);
        host.dir = 1; host.len = n;
        break;
    }
    case 0x25: {                                        // READ CAPACITY(10)
        uint8_t c[8] = {0, 0, 0, NBLK - 1, 0, 0, BLK >> 8, BLK & 0xff};
        host.din.assign(c, c + 8);
        host.dir = 1; host.len = 8;
        break;
    }
    case 0x08: case 0x28:                               // READ(6), READ(10)
        if (cdb[0] == 0x08) {
            lba = ((cdb[1] & 0x1f) << 16) | (cdb[2] << 8) | cdb[3];
            n = cdb[4] ? cdb[4] : 256;
        } else {
            lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
            n = (cdb[7] << 8) | cdb[8];
        }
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

// Set the host's inputs from the target's (registered) outputs, before
// the edge; account for the handshakes that the edge completes, after.
static bool f_cmd, f_rsp, f_di, f_do;
static void host_pre() {
    bool hold = host.stall && (ncyc & 1);
    top->cmd_ack = top->cmd_valid && !host.acked;
    if (top->cmd_ack && !host.acked) host_command();
    f_cmd = top->cmd_ack;
    top->rsp_valid = top->rsp_ready;
    top->rsp_dir = host.dir;
    top->rsp_len = host.len;
    top->rsp_status = host.status;
    f_rsp = top->rsp_valid && top->rsp_ready;
    top->di_valid = !hold && host.dpos < host.din.size();
    top->di_byte = top->di_valid ? host.din[host.dpos] : 0;
    f_di = top->di_valid && top->di_ready;
    top->do_ready = !hold;
    f_do = top->do_valid && top->do_ready;
}
static void host_post(uint8_t do_byte) {
    if (f_cmd) host.acked = true;
    if (f_rsp) host.acked = false;
    if (f_di) host.dpos++;
    if (f_do) {
        host.dout.push_back(do_byte);
        if (host.dout.size() == host.len) {
            memcpy(disk + host.wr_lba * BLK, host.dout.data(), host.len);
        }
    }
}

// ---- clocking -----------------------------------------------------------

static int DIV = 5;     // core clocks per 53C96 CLK (77 MHz / 16.5 MHz is 4.7)
static int phase_ctr;

// A bus monitor, timing in core clocks taken as 77 MHz (13 ns): the SCSI
// standard's bus settle delay (400 ns, 31 clocks) between the phase lines
// changing and REQ (and its absence between the bytes of one phase: REQ
// comes within 31 clocks of the previous ACK going away), and the 55 ns
// data set-up before REQ (target sending,
// data sheet p. 55 tTAXDR) and before ACK (initiator sending, p. 54
// tLAXDA), 5 clocks.
static uint32_t prev_line = 0x3ffff;
static uint64_t t_phase, t_data, t_ackfall, t_lastreq;
static int v_settle, v_tsetup, v_isetup, n_req, v_midsettle, n_mid;
static void monitor() {
    uint32_t l = top->line_n;
    if ((l ^ prev_line) & 0xe) t_phase = ncyc;
    if ((l ^ prev_line) & 0x3fc00) t_data = ncyc;
    bool req = !((l >> 5) & 1), req0 = !((prev_line >> 5) & 1);
    bool ack = !((l >> 4) & 1), ack0 = !((prev_line >> 4) & 1);
    bool io = !((l >> 2) & 1);
    if (!ack && ack0) t_ackfall = ncyc;
    if (req && !req0) {
        n_req++;
        if (ncyc - t_phase < 31) v_settle++;
        if (io && ncyc - t_data < 5) v_tsetup++;
        // a byte of a data phase after the first: the lines have not moved
        // since the last REQ, so there is nothing to settle; REQ follows the
        // end of the last handshake by the data set-up, not by 400 ns
        if ((l & 0xa) == 0xa && t_lastreq && t_phase < t_lastreq && t_ackfall > t_lastreq) {
            n_mid++;
            if (ncyc - t_ackfall >= 31) v_midsettle++;
        }
        t_lastreq = ncyc;
    }
    if (ack && !ack0 && !io && ncyc - t_data < 5) v_isetup++;
    prev_line = l;
}

static void clk1() {
    top->clk_en = (phase_ctr == 0);
    host_pre();
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    top->cs = 0;
    top->eval();
    monitor();
    phase_ctr = (phase_ctr + 1) % DIV;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static uint8_t rd(int r) {
    top->cs = 1; top->rw = 1; top->rs = r; top->eval();
    uint8_t v = top->dout;
    clk1();
    return v;
}
static void wr(int r, uint8_t v) {
    top->cs = 1; top->rw = 0; top->rs = r; top->din = v;
    clk1();
}
// a CPU access takes a few clocks on the real bus; leave a gap
static uint8_t rdg(int r) { uint8_t v = rd(r); run(3); return v; }
static void wrg(int r, uint8_t v) { wr(r, v); run(3); }

static bool wait_int(int limit = 4000000) {
    for (int i = 0; i < limit; i++) {
        if (top->irq) return true;
        clk1();
    }
    return false;
}

enum { SZ_LONG = 0, SZ_BYTE = 1, SZ_WORD = 2 };

#ifdef ESP_DACK
// tb_esp_scsi_bus_dack.cpp: the bus built with PDMA = 0, and the same
// access made by a DMA controller on the chip's own port instead of by
// the window -- held until the chip takes a /DACK cycle (dack_ok), one
// per 16-bit half (a byte access is one byte), and ended with a bus
// error when the chip has stopped (its interrupt up and no DREQ).
// Returns 0 done, 1 bus error, 2 hung.
// Two rules of the port are checked on every clock of every transfer:
// a transfer is never offered on a CLK clock (the sequencer is moving
// the FIFO then), and DREQ is never ready for the direction the chip is
// not moving data in.
static int n_ok_on_clk, n_wrong_dir;
static int pdma(bool read, int siz, uint32_t wdata, uint32_t *rdata, int limit = 2000000) {
    static uint32_t out = 0xffffffff;
    int n = (siz == SZ_BYTE) ? 1 : 2;
    int halves = (siz == SZ_LONG) ? 2 : 1;
    int half = 0;
    for (int i = 0; i < limit; i++) {
        top->clk_en = (phase_ctr == 0);
        top->dack_rw = read;
        top->dack_n = n;
        top->dack_din = half ? (wdata & 0xffff) : (wdata >> 16);
        top->dack_rw = !read;
        top->eval();
        if (top->dack_ready) n_wrong_dir++;
        top->dack_rw = read;
        top->eval();
        bool go = top->dack_ok;
        if (go && top->clk_en) n_ok_on_clk++;
        bool stopped = !top->dack_ready && top->irq && !top->drq;
        uint16_t d = top->dack_dout;
        top->dack = go;
        clk1();
        top->dack = 0;
        if (go) {
            if (read) {
                if (n == 1)     out = (out & 0x00ffffff) | (uint32_t)(d >> 8) << 24;
                else if (!half) out = (out & 0x0000ffff) | (uint32_t)d << 16;
                else            out = (out & 0xffff0000) | d;
            }
            if (++half == halves) {
                if (rdata) *rdata = out;
                clk1();
                return 0;
            }
        } else if (stopped) {
            clk1();
            return 1;
        }
    }
    return 2;
}
#else
// One pseudo-DMA access. Returns 0 done, 1 bus error, 2 hung.
static int pdma(bool read, int siz, uint32_t wdata, uint32_t *rdata, int limit = 2000000) {
    top->preq = 1; top->prw = read; top->psiz = siz; top->pdin = wdata;
    for (int i = 0; i < limit; i++) {
        clk1();
        if (top->pack) {
            if (rdata) *rdata = top->pdout;
            top->preq = 0; clk1();
            return 0;
        }
        if (top->perr) { top->preq = 0; clk1(); return 1; }
    }
    top->preq = 0;
    return 2;
}
#endif

static void reset() {
    top->rst = 1; top->preq = 0; top->cs = 0; top->ext_pull = 0;
    top->id_mask = 0;
    host = Host();
    run(10);
    top->rst = 0;
    run(10);
}

// the ROM's own initialisation (esp-seq.txt lines 1-14)
// (Linux leaves config 3's save-residual-byte bit clear: cfg3 = 0.)
// Linux sets config 1 to parity checking and its ID (esp_scsi.c); the
// ROM to reset reporting off and its ID.
static int cfg1_init = 0x10 | MY_ID;
static void chip_init(int ccf, int tmo, int cfg3 = 0x00) {
    wrg(CMD, 0x02); wrg(CMD, 0x00); wrg(CMD, 0x01);
    wrg(CFG1, cfg1_init); wrg(CFG2, 0x00); wrg(CFG3, cfg3);
    wrg(CCF, ccf); wrg(TMO, tmo); wrg(7, 0x00);
    rdg(INTR);
}

// ---- Linux-style command -----------------------------------------------

struct Result {
    bool ok;
    uint8_t sel_intr, sel_seq, sel_stat;
    uint8_t xfer_intr, xfer_stat;
    uint8_t status, msg;
    uint8_t disc_intr;
    unsigned residual;
    int berr;
};

// The Quadra ROM's blind write ($4080_4FA0): bytes until the source is
// long aligned, then longs, then a word and a byte for the tail -- every
// access to the one pseudo-DMA address, no DREQ test (the port's own
// handshake paces it). `mac_skew` is the source's address mod 4.
static int mac_skew = -1;
// As smol68k's 53C96 trace recorded the ROM's SCSI Manager on the card
// (smol68k docs/mac.md, rtl13), the lead bytes that align the source go
// into the FIFO through its REGISTER, before the DMA command, and the
// transfer counter is loaded with what is left: so the count the DMA
// command starts with is odd whenever one or three bytes lead. linux_cmd
// calls mac_blind_lead() first.
static unsigned mac_lead(unsigned count) {
    unsigned lead = mac_skew ? (4 - mac_skew) & 3 : 0;
    return count <= 3 ? 0 : lead;
}
static int mac_blind_write(const uint8_t *buf, unsigned count) {
    unsigned a = 0, berrs = 0;
    for (; a + 4 <= count; a += 4)
        if (pdma(false, SZ_LONG, (buf[a] << 24) | (buf[a + 1] << 16) | (buf[a + 2] << 8) | buf[a + 3], nullptr))
            berrs++;
    if (a + 2 <= count) {
        if (pdma(false, SZ_WORD, (buf[a] << 24) | (buf[a + 1] << 16), nullptr)) berrs++;
        a += 2;
    }
    if (a < count && pdma(false, SZ_BYTE, buf[a] << 24, nullptr)) berrs++;
    return (int)berrs;
}

// Linux mac_esp_send_pdma_cmd: write = data to memory (a SCSI read).
static int pdma_loop(bool to_mem, uint8_t *buf, unsigned count, unsigned *res) {
    if (!to_mem && mac_skew >= 0 && count > 13) {
        *res = 0;
        return mac_blind_write(buf, count);
    }
    unsigned addr = 0, esp_count = count;
    int berrs = 0;
    do {
        // mac_esp_wait_for_dreq
        int w = 0;
        while (!top->drq && !top->irq && w < 4000000) { clk1(); w++; }
        if (!top->drq) break;
        unsigned n = esp_count;
        unsigned words = n / 2, start = addr;
        bool err = false;
        for (unsigned i = 0; i < words && !err; i++) {
            uint32_t d = 0;
            int r = to_mem ? pdma(true, SZ_WORD, 0, &d)
                           : pdma(false, SZ_WORD, (buf[addr] << 24) | (buf[addr + 1] << 16), nullptr);
            if (r) { err = true; berrs++; break; }
            if (to_mem) { buf[addr] = d >> 24; buf[addr + 1] = d >> 16; }
            addr += 2;
            run(2);
        }
        if (!err && (n & 1)) {
            uint32_t d = 0;
            int r = to_mem ? pdma(true, SZ_BYTE, 0, &d)
                           : pdma(false, SZ_BYTE, buf[addr] << 24, nullptr);
            if (r) berrs++;
            else { if (to_mem) buf[addr] = d >> 24; addr++; }
        }
        if (!to_mem) {
            esp_count -= addr - start;
        } else {
            // mac_esp_wait_for_empty_fifo, then the residual from TC
            int w2 = 0;
            while ((rd(FFLAGS) & 0x1f) && !(rd(STAT) & 0x80) && w2 < 100000) w2++;
            unsigned rem = rd(TCL) | rd(TCM) << 8;
            addr = start + esp_count - rem;
            esp_count = rem;
        }
    } while (esp_count);
    *res = esp_count;
    return berrs;
}

static Result linux_cmd(int id, int lun, const uint8_t *cdb, int cdblen,
                        uint8_t *buf, unsigned len, bool to_mem) {
    Result R{};
    // esp_scsi: the message and the CDB from the command block, by DMA
    uint8_t blk[16];
    blk[0] = 0xc0 | lun;              // IDENTIFY, disconnect allowed
    memcpy(blk + 1, cdb, cdblen);
    int n = 1 + cdblen;
    wrg(DEST, id);
    wrg(CMD, 0x01);
    wrg(TCL, n); wrg(TCM, 0);
    wrg(CMD, 0xc2);                   // DMA select with ATN
    unsigned res;
    R.berr = pdma_loop(false, blk, n, &res);
    if (!wait_int()) { R.ok = false; return R; }
    R.sel_stat = rdg(STAT);
    R.sel_seq = rdg(SEQ) & 7;
    R.sel_intr = rdg(INTR);
    if (R.sel_intr & 0x20) { R.ok = true; return R; }
    int ph = R.sel_stat & 7;
    if (len && (ph == PH_DIN || ph == PH_DOUT)) {
        if (to_mem) wrg(CMD, 0x01);
        unsigned lead = (!to_mem && mac_skew >= 0 && len > 16) ? mac_lead(len) : 0;
        for (unsigned i = 0; i < lead; i++) wrg(FIFO, buf[i]);
        wrg(TCL, (len - lead) & 0xff); wrg(TCM, (len - lead) >> 8);
        wrg(CMD, 0x90);               // DMA transfer information
        R.berr += pdma_loop(to_mem, buf + lead, len - lead, &R.residual);
        if (!wait_int()) { R.ok = false; return R; }
        R.xfer_stat = rdg(STAT);
        R.xfer_intr = rdg(INTR);
    }
    wrg(CMD, 0x11);                   // initiator command complete
    if (!wait_int()) { R.ok = false; return R; }
    rdg(STAT);
    int ff = rdg(FFLAGS) & 0x1f;
    rdg(INTR);
    R.status = ff >= 1 ? rdg(FIFO) : 0xee;
    R.msg = ff >= 2 ? rdg(FIFO) : 0xee;
    wrg(CMD, 0x12);                   // message accepted
    if (!wait_int()) { R.ok = false; return R; }
    rdg(STAT);
    R.disc_intr = rdg(INTR);
    R.ok = true;
    return R;
}

// ---------------------------------------------------------------------

static void test_inquiry() {
    printf("INQUIRY, Linux style\n");
    reset();
    top->id_mask = 1 << 0;
    chip_init(2, 0x10);
    uint8_t cdb[6] = {0x12, 0, 0, 0, 36, 0};
    uint8_t buf[64];
    memset(buf, 0xaa, sizeof buf);
    Result R = linux_cmd(0, 0, cdb, 6, buf, 36, true);
    ck("command ran to the end", R.ok);
    ckv("selection: bus service + function complete (table 9)", R.sel_intr, 0x18);
    ckv("selection: sequence step 4, complete (table 9)", R.sel_seq, 4);
    ckv("after selection the target is in DATA IN", R.sel_stat & 7, PH_DIN);
    ckv("the target got 6 CDB bytes", host.last_len, 6);
    ckv("the target got the IDENTIFY LUN", host.last_lun, 0);
    ckv("the target's opcode", host.last_cdb[0], 0x12);
    ckv("the target's allocation length", host.last_cdb[4], 36);
    ckv("data: bus service at the phase change (p. 33)", R.xfer_intr, 0x10);
    ckv("data: terminal count set (p. 16)", (R.xfer_stat >> 4) & 1, 1);
    ckv("data: STATUS phase follows", R.xfer_stat & 7, PH_STAT);
    ckv("no residual", R.residual, 0);
    ck("vendor field arrived", !memcmp(buf + 8, "MACCHIPS", 8));
    ck("product field arrived", !memcmp(buf + 16, "FPGA DISK       ", 16));
    ckv("version byte (ANSI 2)", buf[2], 2);
    ckv("status GOOD", R.status, 0x00);
    ckv("message COMMAND COMPLETE", R.msg, 0x00);
    ckv("disconnect after message accepted", R.disc_intr, 0x20);
    ckv("no pseudo-DMA bus errors", R.berr, 0);
    ck("target off the bus", !top->busy);
    ck("BSY released", (top->line_n >> 8) & 1);

    // the LUN: IDENTIFY's when there is one, else CDB byte 1 (SCSI-1)
    uint8_t tur[6] = {0x00, 0x40, 0, 0, 0, 0};
    R = linux_cmd(0, 5, tur, 6, nullptr, 0, true);
    ckv("LUN 5 from IDENTIFY $C5, not the CDB's 2", host.last_lun, 5);
    wrg(DEST, 0); wrg(CMD, 0x01);
    for (int i = 0; i < 6; i++) wrg(FIFO, tur[i]);
    wrg(CMD, 0x41);                   // no ATN, so no IDENTIFY
    ck("interrupt", wait_int());
    rdg(INTR);
    ckv("LUN 2 from CDB byte 1 bits 7..5", host.last_lun, 2);
    wrg(CMD, 0x11); wait_int(); rdg(INTR); rdg(FIFO); rdg(FIFO);
    wrg(CMD, 0x12); wait_int(); rdg(INTR);
}

static void test_read_write() {
    printf("READ(10) and WRITE(10), Linux style\n");
    reset();
    top->id_mask = 1 << 3;
    chip_init(2, 0x10);
    for (int i = 0; i < NBLK * BLK; i++) disk[i] = (i * 7 + (i >> 9)) & 0xff;

    // READ(10) of blocks 5..6
    uint8_t rcdb[10] = {0x28, 0, 0, 0, 0, 5, 0, 0, 2, 0};
    std::vector<uint8_t> rb(2 * BLK, 0);
    Result R = linux_cmd(3, 0, rcdb, 10, rb.data(), 2 * BLK, true);
    ck("READ(10) ran", R.ok);
    ckv("READ(10): selection complete", R.sel_intr, 0x18);
    ckv("READ(10): 10-byte CDB taken (group 1)", host.last_len, 10);
    ckv("READ(10): target saw transfer length 2", host.last_cdb[8], 2);
    ck("READ(10): 1024 bytes equal blocks 5 and 6",
       !memcmp(rb.data(), disk + 5 * BLK, 2 * BLK));
    ckv("READ(10): residual 0", R.residual, 0);
    ckv("READ(10): GOOD", R.status, 0);
    ckv("READ(10): disconnect", R.disc_intr, 0x20);
    ckv("READ(10): no parity error on the target's bytes", (R.xfer_stat | R.sel_stat) & 0x20, 0);

    // WRITE(10) of block 9 with a new pattern
    std::vector<uint8_t> wb(BLK);
    for (int i = 0; i < BLK; i++) wb[i] = (0x5a ^ i ^ (i >> 3)) & 0xff;
    uint8_t wcdb[10] = {0x2a, 0, 0, 0, 0, 9, 0, 0, 1, 0};
    R = linux_cmd(3, 0, wcdb, 10, wb.data(), BLK, false);
    ck("WRITE(10) ran", R.ok);
    ckv("WRITE(10): DATA OUT after selection", R.sel_stat & 7, PH_DOUT);
    ckv("WRITE(10): bus service at STATUS", R.xfer_intr, 0x10);
    ck("WRITE(10): the disk holds the 512 bytes",
       !memcmp(disk + 9 * BLK, wb.data(), BLK));
    ckv("WRITE(10): GOOD", R.status, 0);

    // and again with the host taking each byte only every other clock
    host.stall = true;
    std::vector<uint8_t> wb2(BLK);
    for (int i = 0; i < BLK; i++) wb2[i] = (i * 13 + 1) & 0xff;
    uint8_t wcdb2[10] = {0x2a, 0, 0, 0, 0, 10, 0, 0, 1, 0};
    R = linux_cmd(3, 0, wcdb2, 10, wb2.data(), BLK, false);
    host.stall = false;
    ck("WRITE(10) with a slow host: block 10 holds the 512 bytes",
       !memcmp(disk + 10 * BLK, wb2.data(), BLK));

    // read it back with the target stalling the host side every other clock
    host.stall = true;
    uint8_t r1[10] = {0x28, 0, 0, 0, 0, 9, 0, 0, 1, 0};
    std::vector<uint8_t> rb2(BLK, 0);
    R = linux_cmd(3, 0, r1, 10, rb2.data(), BLK, true);
    host.stall = false;
    ck("read back equals what was written", !memcmp(rb2.data(), wb.data(), BLK));

    // the ROM's blind write: six blocks, longs, from each source alignment,
    // with config 3 as Linux leaves it (0) and as the ROM sets it ($04,
    // save residual byte: esp-seq.txt)
    for (int t = 0; t < 8; t++) {
        int skew = t & 3, c3 = (t & 4) ? 0x04 : 0x00;
        wrg(CFG3, c3);
        std::vector<uint8_t> mb(6 * BLK);
        for (int i = 0; i < 6 * BLK; i++) mb[i] = (i * 7 + skew * 31 + (i >> 9)) & 0xff;
        uint8_t mcdb[10] = {0x2a, 0, 0, 0, 0, 20, 0, 0, 6, 0};
        mac_skew = skew;
        R = linux_cmd(3, 0, mcdb, 10, mb.data(), 6 * BLK, false);
        mac_skew = -1;
        char m[96];
        snprintf(m, sizeof m, "ROM blind write, 6 blocks, skew %d, config 3 $%02x: ran", skew, c3);
        ck(m, R.ok);
        snprintf(m, sizeof m, "  skew %d cfg3 $%02x: no bus errors", skew, c3);
        ckv(m, R.berr, 0);
        snprintf(m, sizeof m, "  skew %d cfg3 $%02x: the disk holds the 3072 bytes", skew, c3);
        ck(m, !memcmp(disk + 20 * BLK, mb.data(), 6 * BLK));
    }
    wrg(CFG3, 0x00);

    // an odd transfer: INQUIRY for 35 bytes ends with a byte move
    uint8_t icdb[6] = {0x12, 0, 0, 0, 35, 0};
    uint8_t ib[40];
    memset(ib, 0, sizeof ib);
    R = linux_cmd(3, 0, icdb, 6, ib, 35, true);
    ckv("odd INQUIRY: residual 0", R.residual, 0);
    ckv("odd INQUIRY: last byte by byte move", ib[34], '0');
    ckv("odd INQUIRY: GOOD", R.status, 0);

    // a command the disk refuses: CHECK CONDITION, no data phase
    uint8_t bad[6] = {0x1b, 0, 0, 0, 1, 0};
    R = linux_cmd(3, 0, bad, 6, nullptr, 0, true);
    ckv("refused command: STATUS straight after selection", R.sel_stat & 7, PH_STAT);
    ckv("refused command: CHECK CONDITION", R.status, 0x02);
}

static void test_timeout() {
    printf("selection time-out on an absent ID\n");
    reset();
    top->id_mask = 1 << 0;
    chip_init(2, 1);
    Result R;
    uint8_t cdb[6] = {0x00, 0, 0, 0, 0, 0};
    uint64_t t0 = ncyc;
    R = linux_cmd(4, 0, cdb, 6, nullptr, 0, true);
    uint64_t clks = (ncyc - t0) / DIV;
    ck("command returned", R.ok);
    ckv("disconnect interrupt (table 9 row 1)", R.sel_intr, 0x20);
    ckv("sequence step 0", R.sel_seq, 0);
    ckv("bus free: phase 000", R.sel_stat & 7, 0);
    ckv("the target was not asked", host.ncmds, 0);
    // RV * 8192 * CCF clocks to the time-out (p. 17)
    ck("not before 1 * 8192 * 2 CLKs", clks >= 8192 * 2);
    ck("not after the abort time and arbitration (2000 + 100 CLKs more)", clks <= 8192 * 2 + 2100 + 400);
    ck("bus left free", ((top->line_n >> 7) & 3) == 3);
}

// The ROM's probe of a present ID, esp-seq.txt lines 79-137. In QEMU the
// device there was a CD-ROM with no disc, which answers READ(6) with
// CHECK CONDITION; the disk is told to do the same.
static void test_rom_probe() {
    printf("ROM probe of a present ID\n");
    reset();
    top->id_mask = 1 << 2;
    host.not_ready = true;
    cfg1_init = 0x40 | MY_ID;
    chip_init(5, 0x01, 0x04);
    cfg1_init = 0x10 | MY_ID;
    wrg(CMD, 0x03);                         // reset SCSI bus
    run(300 * 5 * DIV);
    ckv("no interrupt for the bus reset (config 1 bit 6)", top->irq, 0);
    wrg(DEST, 2);
    wrg(CMD, 0x01);
    wrg(TCM, 0); wrg(TCL, 1);
    wrg(CMD, 0xc1);                         // DMA select without ATN, count 1
    int w = 0;
    while (((rd(STAT) & 7) != PH_CMD) && w < 200000) { w++; run(2); }
    uint8_t s = rdg(STAT);
    ckv("status: COMMAND phase, no interrupt yet", s, 0x02);
    ckv("config 1 reads back", rdg(CFG1), 0x47);
    wrg(CFG1, 0xc0 | MY_ID);
    uint8_t c5[5] = {0x08, 0x00, 0x00, 0x00, 0x01};
    for (int i = 0; i < 5; i++) wrg(FIFO, c5[i]);
    run(2000);
    ckv("the five bytes have gone to the target", rdg(FFLAGS) & 0x1f, 0);
    ckv("still COMMAND, no interrupt", rdg(STAT), 0x02);
    ck("DRQ for the sixth byte", top->drq);
    int r = pdma(false, SZ_BYTE, 0x00u << 24, nullptr);
    ckv("the pseudo-DMA byte completed", r, 0);
    ck("DRQ gone: the count is used up", !top->drq);
    ck("interrupt", wait_int());
    ckv("status 0x93: INT, TC, STATUS phase", rdg(STAT), 0x93);
    ckv("config 1 still slow cable", rdg(CFG1), 0xc7);
    wrg(CFG1, 0x40 | MY_ID);
    ckv("status 0x93 again", rdg(STAT), 0x93);
    ckv("FIFO flags: sequence step 4 in bits 7..5, FIFO empty (p. 23)", rdg(FFLAGS), 0x80);
    ckv("interrupt 0x18", rdg(INTR), 0x18);
    ckv("target got READ(6)", host.last_cdb[0], 0x08);
    ckv("target got transfer length 1", host.last_cdb[4], 1);
    ckv("target got six bytes, the last by pseudo-DMA", host.last_len, 6);
    wrg(CMD, 0x01); wrg(CMD, 0x01);
    ckv("status 0x13 (no INT, TC, STATUS)", rdg(STAT), 0x13);
    wrg(CMD, 0x01);
    ckv("status 0x13 again", rdg(STAT), 0x13);
    wrg(CMD, 0x01);
    wrg(CMD, 0x11);
    ck("interrupt", wait_int());
    ckv("status 0x97 (INT, TC, MESSAGE IN)", rdg(STAT), 0x97);
    ckv("two bytes in the FIFO, step cleared by the interrupt read", rdg(FFLAGS), 0x02);
    ckv("function complete", rdg(INTR), 0x08);
    ckv("status byte CHECK CONDITION", rdg(FIFO), 0x02);
    ckv("message COMMAND COMPLETE", rdg(FIFO), 0x00);
    ck("ACK still asserted on the bus (p. 33)", !((top->line_n >> 4) & 1));
    wrg(CMD, 0x12);
    ck("interrupt", wait_int());
    ckv("bus free: status 0x90 (phase lines released)", rdg(STAT), 0x90);
    ckv("FIFO empty", rdg(FFLAGS), 0x00);
    ckv("disconnect", rdg(INTR), 0x20);
    host.not_ready = false;
}

// PIO: Linux's esp_send_pio_cmd path and the ROM's FIFO-register use.
static void test_pio() {
    printf("non-DMA: select with ATN from the FIFO, byte-at-a-time DATA IN\n");
    reset();
    top->id_mask = 1 << 1;
    chip_init(2, 0x10);
    wrg(DEST, 1); wrg(CMD, 0x01);
    uint8_t b[7] = {0x80, 0x12, 0x00, 0x00, 0x00, 4, 0x00};
    for (int i = 0; i < 7; i++) wrg(FIFO, b[i]);
    wrg(CMD, 0x42);
    ck("interrupt", wait_int());
    ckv("DATA IN", rdg(STAT) & 7, PH_DIN);
    ckv("step 4", rdg(SEQ) & 7, 4);
    ckv("bus service + function complete", rdg(INTR), 0x18);
    uint8_t got[4];
    for (int i = 0; i < 4; i++) {
        wrg(CMD, 0x10);
        ck("interrupt per byte (p. 33)", wait_int());
        int st = rdg(STAT);
        ckv("one byte in the FIFO", rdg(FFLAGS) & 0x1f, 1);
        ckv("bus service", rdg(INTR), 0x10);
        got[i] = rdg(FIFO);
        if (i == 3) ckv("STATUS after the last byte", st & 7, PH_STAT);
    }
    ckv("INQUIRY byte 2", got[2], 2);
    ckv("INQUIRY byte 3", got[3], 2);
    wrg(CMD, 0x11);
    wait_int();
    rdg(STAT); rdg(INTR);
    ckv("GOOD", rdg(FIFO), 0);
    rdg(FIFO);
    wrg(CMD, 0x12);
    wait_int();
    ckv("disconnect", rdg(INTR), 0x20);
}

// select with ATN and stop, then an extended message the target does not
// take: it answers MESSAGE REJECT and the command still runs.
static void test_selatns_reject() {
    printf("select with ATN and stop, SDTR answered with MESSAGE REJECT\n");
    reset();
    top->id_mask = 1 << 5;
    chip_init(2, 0x10);
    wrg(DEST, 5); wrg(CMD, 0x01);
    wrg(FIFO, 0xc0);
    wrg(CMD, 0x43);
    ck("interrupt", wait_int());
    ckv("still MESSAGE OUT", rdg(STAT) & 7, PH_MOUT);
    ckv("step 1 (table 11)", rdg(SEQ) & 7, 1);
    ckv("bus service + function complete", rdg(INTR), 0x18);
    ck("ATN still asserted", !((top->line_n >> 6) & 1));
    uint8_t sdtr[5] = {0x01, 0x03, 0x01, 50, 8};
    for (int i = 0; i < 5; i++) wrg(FIFO, sdtr[i]);
    wrg(CMD, 0x10);
    ck("interrupt", wait_int());
    ckv("MESSAGE IN", rdg(STAT) & 7, PH_MIN);
    ckv("bus service", rdg(INTR), 0x10);
    ck("ATN released before the last byte (p. 33)", (top->line_n >> 6) & 1);
    wrg(CMD, 0x10);
    ck("interrupt", wait_int());
    rdg(STAT);
    ckv("function complete on the message byte", rdg(INTR), 0x08);
    ckv("MESSAGE REJECT", rdg(FIFO), 0x07);
    wrg(CMD, 0x12);
    ck("interrupt", wait_int());
    ckv("COMMAND phase", rdg(STAT) & 7, PH_CMD);
    ckv("bus service", rdg(INTR), 0x10);
    uint8_t tur[6] = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 6; i++) wrg(FIFO, tur[i]);
    wrg(CMD, 0x10);
    ck("interrupt", wait_int());
    ckv("STATUS", rdg(STAT) & 7, PH_STAT);
    rdg(INTR);
    ckv("the target took TEST UNIT READY", host.last_cdb[0], 0x00);
    ckv("LUN from IDENTIFY", host.last_lun, 0);
    ckv("which ID", host.last_id, 5);
    wrg(CMD, 0x11); wait_int(); rdg(INTR);
    ckv("GOOD", rdg(FIFO), 0);
    rdg(FIFO);
    wrg(CMD, 0x12); wait_int();
    ckv("disconnect", rdg(INTR), 0x20);
}

static void test_bus_reset_target() {
    printf("SCSI reset in the middle of a command\n");
    reset();
    top->id_mask = 1 << 0;
    wrg(CMD, 0x02); wrg(CFG1, MY_ID); wrg(CCF, 2); wrg(TMO, 0x10);
    wrg(DEST, 0); wrg(CMD, 0x01);
    wrg(FIFO, 0x80);
    wrg(CMD, 0x43);
    wait_int();
    rdg(INTR);
    ck("target connected", top->busy);
    top->ext_pull = 1;                      // someone asserts RST
    run(100);
    top->ext_pull = 0;
    run(100);
    ck("target off the bus", !top->busy);
    ck("chip interrupts", top->irq);
    ckv("SCSI reset detected (config 1 bit 6 clear)", rdg(INTR), 0x80);
    ck("BSY free", (top->line_n >> 8) & 1);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Top;
    top->tgt_tick = 1;
    test_inquiry();
    test_read_write();
    test_timeout();
    test_rom_probe();
    test_pio();
    test_selatns_reject();
    test_bus_reset_target();
    printf("bus timing over every test (%d REQs)\n", n_req);
    ckv("bus settle (400 ns) before every REQ", v_settle, 0);
    ck("data phases of more than one byte were seen", n_mid > 100);
    ckv("no bus settle between the bytes of one data phase", v_midsettle, 0);
    ckv("target data set up 55 ns before REQ (p. 55)", v_tsetup, 0);
    ckv("initiator data set up 55 ns before ACK (p. 54)", v_isetup, 0);
    top->final();
    delete top;
#ifdef ESP_DACK
    ckv("DMA port: no transfer offered on a CLK clock", n_ok_on_clk, 0);
    ckv("DMA port: DREQ never ready the other way", n_wrong_dir, 0);
    printf("tb_esp_scsi_bus_dack: %d checks, %d failed\n", checks, fails);
#else
    printf("tb_esp_scsi_bus: %d checks, %d failed\n", checks, fails);
#endif
    return fails ? 1 : 0;
}
