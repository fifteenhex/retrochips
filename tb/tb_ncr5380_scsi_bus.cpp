// tb_ncr5380_scsi_bus.cpp - the 5380 and the SCSI target together on one
// bus, with a C++ disk behind the target's host port, driven the way
// Linux's NCR5380.c drives the chip.
//
//     make check-ncr5380_scsi_bus
//
// The driver played (drivers/scsi/NCR5380.c, read, not copied):
//   * NCR5380_select: TCR 0, the ID in the ODR, ARBITRATE; wait for AIP;
//     check LA and higher IDs; ASSERT SEL|BSY; the target's ID added,
//     ASSERT DATA|ATN|SEL|BSY, ARBITRATE off, BSY released; wait for the
//     target's BSY; SEL and the data bus released, ATN kept;
//   * NCR5380_transfer_pio for MESSAGE OUT (IDENTIFY), COMMAND, STATUS
//     and MESSAGE IN: wait REQ, phase into TCR, ODR and ASSERT DATA (ATN
//     dropped before the last message byte's ACK), ASSERT ACK, wait REQ
//     false, ACK off;
//   * NCR5380_transfer_dma for DATA IN and DATA OUT, as a DMA controller
//     on the chip's own port (the Atari TT's, the Sun-3's): DMA MODE with
//     MONITOR BUSY and ENABLE EOP INTERRUPT, Start DMA Initiator Receive
//     or Start DMA Send, one /DACK cycle per DRQ, /EOP on the last.
//
// Expected values come from SP-1051 (register bits pp. 10-17, the DMA
// handshakes pp. 28-30, the EOP and phase mismatch interrupts pp. 20 and
// 22) and from the SCSI commands themselves (the disk's contents).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vncr5380_scsi_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vncr5380_scsi_bus *top;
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

// ---- the disk behind the target --------------------------------------------

static const int BLK = 512, NBLK = 16;
static uint8_t disk[NBLK * BLK];
static const int MY_ID = 7, TGT = 3;

struct Host {
    bool acked = false;
    int dir = 0;
    uint32_t len = 0;
    uint8_t status = 0;
    std::vector<uint8_t> din, dout;
    size_t dpos = 0;
    uint32_t wr_lba = 0;
    int ncmds = 0, last_lun = -1, last_id = -1;
} host;

static void host_command() {
    uint8_t cdb[16];
    for (int i = 0; i < 16; i++)
        cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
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
        memcpy(inq + 16, "NCR5380 DISK    ", 16);
        memcpy(inq + 32, "0001", 4);
        n = cdb[4] < 36 ? cdb[4] : 36;
        host.din.assign(inq, inq + n);
        host.dir = 1; host.len = n;
        break;
    }
    case 0x28:                                          // READ(10)
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
        host.din.assign(disk + lba * BLK, disk + (lba + n) * BLK);
        host.dir = 1; host.len = n * BLK;
        break;
    case 0x2a:                                          // WRITE(10)
        lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
        n = (cdb[7] << 8) | cdb[8];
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
    f_do = top->do_valid && top->do_ready;
}
static void host_post(uint8_t dob) {
    if (f_cmd) host.acked = true;
    if (f_rsp) host.acked = false;
    if (f_di) host.dpos++;
    if (f_do) {
        host.dout.push_back(dob);
        if (host.dout.size() == host.len)
            memcpy(disk + host.wr_lba * BLK, host.dout.data(), host.len);
    }
}

// ---- clocking and the chip's ports -------------------------------------------

static void clk1() {
    host_pre();
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    host_post(dob);
    top->cs = 0; top->dma_rd = 0; top->dma_wr = 0;
    top->eval();
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

enum { R_CSD = 0, R_ODR = 0, R_ICR = 1, R_MR = 2, R_TCR = 3, R_CSBS = 4, R_SER = 4,
       R_BSR = 5, R_SDS = 5, R_IDR = 6, R_STR = 6, R_RPI = 7, R_SIR = 7 };
enum { ICR_RST = 0x80, ICR_AIP = 0x40, ICR_LA = 0x20, ICR_ACK = 0x10, ICR_BSY = 0x08,
       ICR_SEL = 0x04, ICR_ATN = 0x02, ICR_DATA = 0x01 };
enum { MR_EOPINT = 0x08, MR_MONBSY = 0x04, MR_DMA = 0x02, MR_ARB = 0x01 };
enum { SR_RST = 0x80, SR_BSY = 0x40, SR_REQ = 0x20, SR_MSG = 0x10, SR_CD = 0x08,
       SR_IO = 0x04, SR_SEL = 0x02 };
enum { BA_END = 0x80, BA_DRQ = 0x40, BA_PERR = 0x20, BA_IRQ = 0x10, BA_PM = 0x08,
       BA_BERR = 0x04, BA_ACK = 0x01 };
enum { PH_DOUT = 0, PH_DIN = SR_IO, PH_CMD = SR_CD, PH_STAT = SR_CD | SR_IO,
       PH_MOUT = SR_MSG | SR_CD, PH_MIN = SR_MSG | SR_CD | SR_IO };

// a processor access takes a few clocks on any real bus: leave a gap
static uint8_t rd(int a) {
    top->cs = 1; top->rd = 1; top->a = a; top->eval();
    uint8_t v = top->dout;
    clk1(); run(2);
    return v;
}
static void wr(int a, uint8_t v) {
    top->cs = 1; top->rd = 0; top->a = a; top->din = v;
    clk1(); run(2);
}
static bool poll(int a, uint8_t mask, uint8_t want, int limit = 20000) {
    for (int i = 0; i < limit; i++)
        if ((rd(a) & mask) == want) return true;
    return false;
}
static uint8_t tcr_of(uint8_t sr) { return (sr & PH_MIN) >> 2; }

// ---- the driver ----------------------------------------------------------------

static bool select_target(int id) {
    wr(R_TCR, 0);
    wr(R_ODR, 1 << MY_ID);
    wr(R_MR, MR_ARB);
    if (!poll(R_ICR, ICR_AIP, ICR_AIP)) return false;
    run(230);                                           // 2.4 us arbitration delay
    if (rd(R_ICR) & ICR_LA) return false;
    if (rd(R_CSD) & (0xff << (MY_ID + 1)) & 0xff) return false;
    wr(R_ICR, ICR_SEL | ICR_BSY);
    run(160);                                           // bus clear + settle, 1.2 us
    wr(R_ODR, (1 << MY_ID) | (1 << id));
    wr(R_ICR, ICR_BSY | ICR_DATA | ICR_ATN | ICR_SEL);
    wr(R_MR, 0);
    wr(R_SER, 0);
    run(80);
    wr(R_ICR, ICR_DATA | ICR_ATN | ICR_SEL);
    if (!poll(R_CSBS, SR_BSY, SR_BSY)) { wr(R_ICR, 0); return false; }
    run(80);
    wr(R_ICR, ICR_ATN);
    return true;
}

// one PIO transfer; returns the bytes not moved
static int pio(uint8_t phase, uint8_t *buf, int len) {
    while (len) {
        if (!poll(R_CSBS, SR_REQ, SR_REQ)) return len;
        uint8_t sr = rd(R_CSBS);
        if ((sr & PH_MIN) != phase) return len;
        wr(R_TCR, tcr_of(sr));
        uint8_t atn = (phase == PH_MOUT && len > 1) ? ICR_ATN : 0;
        if (!(phase & SR_IO)) {
            wr(R_ODR, *buf);
            wr(R_ICR, ICR_DATA | atn);
            wr(R_ICR, ICR_DATA | atn | ICR_ACK);
        } else {
            *buf = rd(R_CSD);
            wr(R_ICR, ICR_ACK);
        }
        if (!poll(R_CSBS, SR_REQ, 0)) return len;
        wr(R_ICR, atn);
        buf++; len--;
    }
    return 0;
}

// a DMA controller on the chip's port: a /DACK cycle per DRQ, /EOP with
// the last when `eop`; returns bytes moved
static int dma_move(bool in, uint8_t *buf, int len, bool eop, int limit = 400000) {
    int n = 0;
    for (int i = 0; i < limit && n < len; i++) {
        if (!top->drq) { clk1(); continue; }
        top->dack = 1; top->eop = eop && n == len - 1;
        top->dma_din = in ? 0 : buf[n];
        run(2);
        if (in) buf[n] = top->dma_dout;
        if (in) top->dma_rd = 1; else top->dma_wr = 1;
        clk1();
        top->dack = 0; top->eop = 0; clk1();
        n++;
    }
    return n;
}

static bool wait_irq(int limit = 400000) {
    for (int i = 0; i < limit; i++) {
        if (top->irq) return true;
        clk1();
    }
    return false;
}

// a whole command: select, IDENTIFY, CDB, data by DMA, status, message.
// eop: end the DMA with /EOP; otherwise let a phase mismatch end it.
static int command(const uint8_t *cdb, int clen, uint8_t *data, int dlen, bool in,
                   bool eop, uint8_t *status, uint8_t *basr_end = nullptr) {
    if (!select_target(TGT)) return -1;
    uint8_t ident = 0x80;
    if (pio(PH_MOUT, &ident, 1)) return -2;
    uint8_t c[16];
    memcpy(c, cdb, clen);
    if (pio(PH_CMD, c, clen)) return -3;
    if (dlen) {
        uint8_t ph = in ? PH_DIN : PH_DOUT;
        if (!poll(R_CSBS, SR_REQ, SR_REQ)) return -4;
        if ((rd(R_CSBS) & PH_MIN) != ph) return -5;
        wr(R_TCR, tcr_of(ph));
        wr(R_MR, MR_DMA | MR_MONBSY | MR_EOPINT);
        if (in) {
            wr(R_ICR, 0);
            wr(R_SIR, 0);
        } else {
            wr(R_ICR, ICR_DATA);
            wr(R_SDS, 0);
        }
        int moved = dma_move(in, data, dlen, eop);
        if (moved != dlen) return -6;
        if (in) {
            if (!wait_irq()) return -7;      // EOP, or the phase mismatch at STATUS
        } else {
            // the last byte's ACK stays until DMA MODE goes (p. 25 10.5.2):
            // wait for the target to take it (REQ false with ACK true),
            // after the previous byte's ACK has had time to go (T10)
            run(40);
            for (int i = 0; i < 2000; i++) {
                if ((rd(R_BSR) & BA_ACK) && !(rd(R_CSBS) & SR_REQ)) break;
            }
        }
        if (basr_end) *basr_end = rd(R_BSR);
        wr(R_MR, 0);
        wr(R_ICR, 0);
        rd(R_RPI);
    }
    if (pio(PH_STAT, status, 1)) return -9;
    uint8_t msg = 0xff;
    if (pio(PH_MIN, &msg, 1)) return -10;
    if (msg != 0x00) return -11;
    if (!poll(R_CSBS, SR_BSY, 0)) return -12;
    return 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vncr5380_scsi_bus;
    top->tick = 1; top->tgt_tick = 1;
    top->id_mask = 1 << TGT;
    top->ext_pull = 0;
    top->rst = 1; run(5); top->rst = 0; run(5);
    for (int i = 0; i < NBLK * BLK; i++) disk[i] = (uint8_t)(i * 7 + i / 512);

    uint8_t st = 0xff, ba = 0;
    printf("TEST UNIT READY, all by PIO\n");
    uint8_t tur[6] = {0, 0, 0, 0, 0, 0};
    ckv("completes", command(tur, 6, nullptr, 0, true, false, &st), 0);
    ckv("GOOD status", st, 0);
    ckv("target got IDENTIFY's LUN 0 and its own ID", host.last_lun | (host.last_id << 4), TGT << 4);
    ckv("bus free afterwards", rd(R_CSBS), 0x00);

    printf("INQUIRY, DATA IN by DMA ended by /EOP (pp. 20, 30)\n");
    uint8_t inq[6] = {0x12, 0, 0, 0, 36, 0}, ibuf[36] = {0};
    ckv("completes", command(inq, 6, ibuf, 36, true, true, &st, &ba), 0);
    ckv("GOOD status", st, 0);
    ck("vendor and product as the disk sent them",
       !memcmp(ibuf + 8, "RETROCHPNCR5380 DISK    ", 24));
    ck("END OF DMA and the interrupt", (ba & (BA_END | BA_IRQ)) == (BA_END | BA_IRQ));

    printf("READ(10) of two blocks, DATA IN ended by a phase mismatch (p. 22)\n");
    uint8_t r10[10] = {0x28, 0, 0, 0, 0, 5, 0, 0, 2, 0};
    static uint8_t rbuf[2 * BLK];
    ckv("completes", command(r10, 10, rbuf, 2 * BLK, true, false, &st, &ba), 0);
    ckv("GOOD status", st, 0);
    ck("both blocks as on the disk", !memcmp(rbuf, disk + 5 * BLK, 2 * BLK));
    ckv("interrupt, no END OF DMA, phase no longer matching", ba & (BA_END | BA_IRQ | BA_PM),
        BA_IRQ);

    printf("WRITE(10) of one block, DATA OUT by DMA with /EOP (pp. 24-25, 28)\n");
    static uint8_t wbuf[BLK];
    for (int i = 0; i < BLK; i++) wbuf[i] = (uint8_t)(0xa5 ^ i ^ (i >> 3));
    uint8_t w10[10] = {0x2a, 0, 0, 0, 0, 9, 0, 0, 1, 0};
    ckv("completes", command(w10, 10, wbuf, BLK, false, true, &st, &ba), 0);
    ckv("GOOD status", st, 0);
    ck("the block is on the disk", !memcmp(disk + 9 * BLK, wbuf, BLK));
    ck("END OF DMA, and ACK still held for the last byte", (ba & (BA_END | BA_ACK)) == (BA_END | BA_ACK));
    run(50);
    ckv("and read back through the chip", command(r10, 10, rbuf, 2 * BLK, true, false, &st), 0);
    r10[5] = 9; r10[8] = 1;
    command(r10, 10, rbuf, BLK, true, true, &st);
    ck("the written block reads back", !memcmp(rbuf, wbuf, BLK));

    printf("an unsupported command: CHECK CONDITION\n");
    uint8_t bad[6] = {0x1d, 0, 0, 0, 0, 0};
    ckv("completes", command(bad, 6, nullptr, 0, true, false, &st), 0);
    ckv("CHECK CONDITION", st, 2);

    printf("no such target: selection times out\n");
    top->id_mask = 0; run(5);
    wr(R_TCR, 0);
    wr(R_ODR, 1 << MY_ID); wr(R_MR, MR_ARB);
    ck("arbitration still won on an idle bus", poll(R_ICR, ICR_AIP, ICR_AIP));
    wr(R_ICR, ICR_SEL | ICR_BSY);
    wr(R_ODR, (1 << MY_ID) | (1 << 2));
    wr(R_ICR, ICR_BSY | ICR_DATA | ICR_SEL); wr(R_MR, 0); run(80);
    wr(R_ICR, ICR_DATA | ICR_SEL);
    ck("no BSY from anyone", !poll(R_CSBS, SR_BSY, SR_BSY, 3000));
    wr(R_ICR, 0);
    ckv("bus free", rd(R_CSBS), 0x00);
    top->id_mask = 1 << TGT; run(5);

    printf("SCSI bus reset while connected\n");
    ck("select", select_target(TGT));
    ck("target connected", top->busy);
    wr(R_ICR, ICR_RST); run(20); wr(R_ICR, 0); run(20);
    ck("target dropped the command", !top->busy);
    ck("bus reset interrupt", top->irq);
    rd(R_RPI);
    ckv("bus free", rd(R_CSBS), 0x00);
    run(100);
    ckv("and the next command works", command(tur, 6, nullptr, 0, true, false, &st), 0);
    ckv("commands the disk saw", host.ncmds, 8);

    top->final();
    delete top;
    printf("tb_ncr5380_scsi_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
