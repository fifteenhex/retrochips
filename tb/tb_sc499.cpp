// tb_sc499.cpp - the Archive SC-499 board at its host interface, with
// the testbench playing the AT bus (processor, 8237 DMA channel 1) and
// the drive side (a tiny tape with two files and their file marks).
//
//     make check-sc499
//
// Every expected value is written out where it is used, from:
//   [H] Domain Engineering Handbook rev 4, ch. 12 "CARTRIDGE TAPE",
//       book pp. 12-4..12-6 (ports, bits, the status summary table)
//   [S] Apollo 008845 QIC-36 controller specification (DMA sequence,
//       resets, interrupts; read-status flow chart, sheet 43)
//   [G] Archive SC-499 Information Guide (handshake timing, Figs 1-7 to
//       1-10, pp. 19-22; send-command flow chart, p. 39)
//   [P] the DN3500 boot PROM's tape driver (3500_BOOT_12191_7.bin), whose
//       sequences are copied here routine by routine with their addresses
//
// Time: `tick` is the board's 1 us enable, given every TDIV clocks, so a
// delay counted in clocks instead of ticks comes out short and fails.
// The delays are the parameters' defaults: T_ACK = 20, T_RDYOFF = 20,
// T_STAT = 20, T_POC = 100000 (microseconds).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vsc499.h"
#include "verilated.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vsc499 *top;
static int fails, checks;
static uint64_t clks, us;
static const int TDIV = 2;
static const int T_ACK = 20, T_RDYOFF = 20, T_STAT = 20, T_POC = 100000;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %02x want %02x\n", w, got, want); fails++; }
}

// ---- the status register [H 12-6] ------------------------------------------
// 7 irq (0 = asserted), 6 rdy (0 = asserted), 5 exc (0 = asserted),
// 4 done, 3 dir. The flag is "or of rdy and exc, and done if dni is set".
enum { ST_IRQ = 0x80, ST_RDY = 0x40, ST_EXC = 0x20, ST_DON = 0x10, ST_DIR = 0x08 };
// control [H 12-6]
enum { CT_RST = 0x80, CT_REQ = 0x40, CT_IEN = 0x20, CT_DNI = 0x10 };
// drive-side response codes (rtl/sc499/sc499.sv, doc/sc499.md)
enum { RS_OK = 0, RS_BLOCK = 1, RS_FM = 2, RS_EOM = 3, RS_NOD = 4, RS_UDE = 5, RS_ILL = 6 };

// ---- the drive side: a tape of 512-byte blocks ------------------------------
// A file mark is a block of 128 x DE AF FA ED (the .ct convention).
typedef std::array<uint8_t, 512> Block;
static Block fm_block() {
    Block b;
    for (int i = 0; i < 512; i += 4) { b[i] = 0xde; b[i + 1] = 0xaf; b[i + 2] = 0xfa; b[i + 3] = 0xed; }
    return b;
}
static bool is_fm(const Block &b) { return b == fm_block(); }
static Block data_block(int n) {
    Block b;
    for (int i = 0; i < 512; i++) b[i] = (uint8_t)(n * 37 + i * 7 + (i >> 8) + 1);
    return b;
}

struct Drive {
    std::vector<Block> tape;
    size_t pos = 0;
    bool cart = true, wp = true;
    int capacity = 12;            // blocks before the end of media
    bool rfm_with_fm = false;     // answer RFM with FM instead of OK
    int bad_block = -1;           // READ of this position answers UDE
    // command and response
    std::vector<uint8_t> cmds;    // every command the board posted
    int cur = -1;                 // the command being executed
    int pend = -1;                // a response decided, not yet taken
    int delay = 0;                // clocks before the next answer
    int rsp_wait = 200;           // the drive's latency, in clocks
    // data
    bool feeding = false;
    Block feed;
    int fidx = 0;
    int consumed_blocks = 0;
    std::vector<uint8_t> got;     // bytes the board sent to the tape
    int take_every = 1;           // takes a written byte every n clocks
    int feed_every = 1;           // offers a read byte every n clocks
    int feed_cnt = 0;
    int take_cnt = 0;
    int resets = 0;
    bool was_reset = false;
    bool eager = false;           // offers the next READ block as soon as the last is taken
} drv;

static void drive_decide() {
    Drive &d = drv;
    int c = d.cur;
    if ((c & 0xe0) == 0x00) { d.pend = RS_OK; return; }              // select
    if ((c & 0xe0) == 0x20) {                                       // position
        if (c == 0x21 || c == 0x24 || c == 0x26 || c == 0x27) { d.pos = 0; d.pend = RS_OK; }
        else if (c == 0x22) { d.tape.clear(); d.pos = 0; d.pend = RS_OK; }
        else d.pend = RS_ILL;
        return;
    }
    if (c == 0x80) {                                                // read
        if ((int)d.pos == d.bad_block) { d.pos++; d.pend = RS_UDE; return; }
        if (d.pos >= d.tape.size()) { d.pend = RS_NOD; return; }
        if (is_fm(d.tape[d.pos])) { d.pos++; d.pend = RS_FM; return; }
        d.feed = d.tape[d.pos++]; d.fidx = 0; d.feeding = true;
        d.pend = RS_BLOCK;
        return;
    }
    if (c == 0x40) {                                                // write
        if ((int)d.pos >= d.capacity) { d.pend = RS_EOM; return; }
        d.got.clear();
        d.pend = RS_BLOCK;
        return;
    }
    if (c == 0x60) {                                                // write file mark
        d.tape.resize(d.pos);
        d.tape.push_back(fm_block()); d.pos++;
        d.pend = RS_OK;
        return;
    }
    if (c == 0xa0) {                                                // read file mark
        while (d.pos < d.tape.size() && !is_fm(d.tape[d.pos])) d.pos++;
        if (d.pos >= d.tape.size()) { d.pend = RS_NOD; return; }
        d.pos++;
        d.pend = d.rfm_with_fm ? RS_FM : RS_OK;
        return;
    }
    d.pend = RS_ILL;
}

// the drive's inputs to the board, before a clock edge
static void drive_pre() {
    Drive &d = drv;
    top->cart_in = d.cart;
    top->wprot = d.wp;
    top->at_bot = d.cart && d.pos == 0;
    top->cmd_ready = top->cmd_valid && d.delay == 0;
    top->rsp_valid = 0;
    if (top->rsp_ready && d.pend < 0 && d.delay == 0 && d.cur >= 0) {
        // a WRITE block finished: store it before deciding the next step
        if (d.cur == 0x40 && d.got.size() == 512) {
            Block b; memcpy(b.data(), d.got.data(), 512);
            d.tape.resize(d.pos); d.tape.push_back(b); d.pos++;
            d.got.clear();
        }
        drive_decide();
        d.delay = d.rsp_wait;
    }
    if (top->rsp_ready && d.pend >= 0 && d.delay == 0) {
        top->rsp_valid = 1; top->rsp_code = d.pend;
    }
    bool offer = d.feeding && d.fidx < 512 && d.feed_cnt == 0;
    top->di_valid = offer;
    top->di_byte = offer ? d.feed[d.fidx] : 0x5a;
    top->do_ready = d.take_cnt == 0;
}
static void drive_post(bool cmd_taken, uint8_t cmd, bool rsp_taken, bool di_taken,
                       bool do_taken, uint8_t dob) {
    Drive &d = drv;
    if (d.delay > 0) d.delay--;
    if (cmd_taken) {
        d.cmds.push_back(cmd); d.cur = cmd; d.pend = -1;
        d.feeding = false;          // a new command cancels a block not moved
        d.delay = d.rsp_wait;
    }
    if (rsp_taken) d.pend = -1;
    if (d.feed_cnt > 0) d.feed_cnt--;
    if (di_taken) {
        d.feed_cnt = d.feed_every - 1;
        d.fidx++;
        if (d.fidx == 512) {
            d.feeding = false; d.consumed_blocks++;
            // a streaming drive: the next block's first byte at once, its
            // response decided, before the board has asked
            if (d.eager && d.cur == 0x80 && d.pos < d.tape.size() && !is_fm(d.tape[d.pos])) {
                d.feed = d.tape[d.pos++]; d.fidx = 0; d.feeding = true;
                d.pend = RS_BLOCK; d.delay = 0;
            }
        }
    }
    if (do_taken) { d.got.push_back(dob); d.take_cnt = d.take_every - 1; }
    else if (d.take_cnt > 0) d.take_cnt--;
    if (top->drv_reset) {
        if (!d.was_reset) d.resets++;
        d.was_reset = true;
        d.pos = 0; d.cur = -1; d.pend = -1; d.feeding = false;
    } else d.was_reset = false;
}

// ---- the clock -----------------------------------------------------------------
static void clk1() {
    top->tick = (clks % TDIV) == TDIV - 1;
    drive_pre();
    top->clk = 0; top->eval();
    bool cmd_taken = top->cmd_valid && top->cmd_ready;
    uint8_t cmd = top->cmd_byte;
    bool rsp_taken = top->rsp_valid && top->rsp_ready;
    bool di_taken = top->di_valid && top->di_ready;
    bool do_taken = top->do_valid && top->do_ready;
    uint8_t dob = top->do_byte;
    if (top->tick) us++;
    top->clk = 1; top->eval();
    clks++;
    drive_post(cmd_taken, cmd, rsp_taken, di_taken, do_taken, dob);
    top->cs = 0; top->rd = 0; top->wr = 0;
    top->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }
static void run_us(int n) { uint64_t t = us + n; while (us < t) clk1(); }

// ---- AT-bus register cycles: one clock each ------------------------------------
static bool last_oe;
static uint8_t inb(int port) {
    top->cs = 1; top->rd = 1; top->wr = 0; top->a = port; top->dack = 0;
    drive_pre();
    top->eval();
    uint8_t v = top->dout;
    last_oe = top->dout_oe;
    clk1();
    return v;
}
static void outb(int port, uint8_t v) {
    top->cs = 1; top->rd = 0; top->wr = 1; top->a = port; top->din = v; top->dack = 0;
    clk1();
}
static uint8_t status() { return inb(1); }

// ---- the 8237's channel 1, single transfer mode -----------------------------------
// One /DACK cycle per byte: /DACK, then /IOR (or /IOW) for a clock, then
// /DACK released. T/C goes with the last byte the channel was programmed
// for. Returns the bytes moved; stops waiting for DRQ after max_clks.
static bool dma_tc_seen;
static int dma(bool to_mem, uint8_t *buf, int n, bool tc_last = true, int max_clks = 200000) {
    int moved = 0, waited = 0;
    dma_tc_seen = false;
    while (moved < n) {
        if (!top->drq) {
            if (waited++ >= max_clks) break;
            clk1();
            continue;
        }
        top->dack = 1; clk1();
        top->tc = tc_last && moved == n - 1;
        if (to_mem) {
            top->rd = 1; drive_pre(); top->eval();
            buf[moved] = top->dout;
            if (!top->dout_oe) printf("    (dout_oe low on a DMA read)\n");
            last_oe = top->dout_oe;
        } else {
            top->wr = 1; top->din = buf[moved];
        }
        clk1();
        if (top->tc) dma_tc_seen = true;
        top->tc = 0;
        top->dack = 0; clk1();
        moved++;
    }
    return moved;
}

// ---- the DN3500 PROM's tape driver [P] ------------------------------------------------
// The poll loops count 4096 polls (0x39b4, 0x39d4); a poll here costs the
// register cycle plus a gap, about 3 us as on a 25 MHz 68030.
static int prom_err;
static void poll_gap() { run(5); }
static int wait_ready() {          // 0x39b4: until status bit 6 is 0
    for (int i = 0; i <= 4096; i++) {
        if (!(status() & ST_RDY)) return 0;
        poll_gap();
    }
    return 0xff;
}
static int wait_not_ready() {      // 0x39d4: until status bit 6 is 1
    for (int i = 0; i <= 4096; i++) {
        if (status() & ST_RDY) return 0;
        poll_gap();
    }
    return 0xff;
}
// 0x39f4: the status word against the table at 0x3a12, error 0x30 + n
static int decode(uint16_t d2) {
    static const uint16_t tbl[11][2] = {
        {0xefff, 0xc000}, {0xffff, 0xf000}, {0xffff, 0x8800}, {0xefff, 0x8488},
        {0xefff, 0x8400}, {0xefff, 0x8600}, {0xefff, 0x86a0}, {0xefff, 0x8ea0},
        {0xefe9, 0x86a8}, {0xefff, 0x8100}, {0x0ff7, 0x00c0}};
    for (int i = 0; i < 11; i++)
        if ((d2 & tbl[i][0]) == tbl[i][1]) return 0x30 + 10 - i;
    return 0;
}
// 0x387e: READ STATUS. Bytes 2..5 are paced but the PROM reads the
// status port for them (0x3922), not the data port.
static uint16_t prom_read_status() {
    prom_err = 0;
    // not ready: carry on only if EXCEPTION is asserted (bit 5 low)
    if (wait_ready() && (status() & ST_EXC)) { prom_err = 0xff; return 0; }
    outb(0, 0xc0); outb(1, CT_REQ);
    if (wait_ready()) { prom_err = 0xff; return 0; }
    outb(1, 0);
    if (wait_not_ready()) { prom_err = 0xff; return 0; }
    uint16_t d2 = 0;
    if (wait_ready()) { prom_err = 0xff; return 0; }
    d2 = inb(0) << 8;
    outb(1, CT_REQ); run(40);                 // dbf 512 at 0x38d2
    if (wait_not_ready()) { prom_err = 0xff; return 0; }
    outb(1, 0);
    if (wait_ready()) { prom_err = 0xff; return 0; }
    d2 |= inb(0);
    outb(1, CT_REQ); run(40);
    if (wait_not_ready()) { prom_err = 0xff; return 0; }
    outb(1, 0);
    for (int i = 0; i < 4; i++) {
        if (wait_ready()) { prom_err = 0xff; return 0; }
        (void)inb(1);
        outb(1, CT_REQ); run(40);
        if (wait_not_ready()) { prom_err = 0xff; return 0; }
        outb(1, 0);
    }
    return d2;
}
// 0x3982: wait for READY, or for EXCEPTION and then READ STATUS and decode
static uint16_t last_d2;
static int prom_wait_completion(long tries) {
    for (;;) {
        if (!wait_ready()) return 0;
        if (!(status() & ST_EXC)) {
            last_d2 = prom_read_status();
            return prom_err ? prom_err : decode(last_d2);
        }
        if (--tries <= 0) return 0xff;
    }
}
// 0x394a: send a command
static int prom_send(uint8_t cmd) {
    if (wait_ready()) {
        if (status() & ST_EXC) return 0xff;
        last_d2 = prom_read_status();
        return prom_wait_completion(0x50);
    }
    outb(0, cmd); outb(1, CT_REQ);
    if (wait_ready()) return 0xff;
    outb(1, 0);
    return wait_not_ready();
}
// 0x3796..0x3820: one 512-byte block by DMA channel 1 (mode 0x45, count 0x1ff)
static int prom_block(uint8_t *buf, bool to_mem = true) {
    outb(2, 0);                                // DMA go
    int n = dma(to_mem, buf, 512);
    if (n != 512) return 0xff;
    for (int i = 0; i < 4096 && !(status() & ST_DON); i++) poll_gap();
    if (!(status() & ST_DON)) return 0xff;
    if (!dma_tc_seen) return 0x36;             // 8237 status bit 1
    return prom_wait_completion(64);
}

// ---- the documented READ STATUS (S sheet 43): all six bytes from port 0 --------------
static bool doc_read_status(uint8_t out[6]) {
    if (wait_ready() && (status() & ST_EXC)) return false;
    outb(0, 0xc0); outb(1, CT_REQ);
    if (wait_ready()) return false;
    outb(1, 0);
    if (wait_not_ready()) return false;
    for (int i = 0; i < 6; i++) {
        if (wait_ready()) return false;
        out[i] = inb(0);
        outb(1, CT_REQ);
        run_us(20);                            // "20 usec" before looking
        if (wait_not_ready()) return false;
        outb(1, 0);
    }
    return true;
}

static void power_on() {
    top->rst = 1; run(4); top->rst = 0; run(2);
}
static void wait_poc() { run_us(T_POC + 2); }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vsc499;
    char w[160];
    uint8_t buf[512], sb[6];

    // tape: file 0 = three blocks, file mark; file 1 = two blocks, file mark
    for (int i = 0; i < 3; i++) drv.tape.push_back(data_block(i));
    drv.tape.push_back(fm_block());
    for (int i = 0; i < 2; i++) drv.tape.push_back(data_block(10 + i));
    drv.tape.push_back(fm_block());

    // ==== power-on reset [S 22-23: RESET DRV as RSTDMA, and the POC] ====
    printf("power-on reset\n");
    top->rst = 1; run(2);
    ck("drive reset while RESET DRV is high", top->drv_reset);
    top->rst = 0; run(3);
    ck("drive reset ends with RESET DRV", !top->drv_reset);
    // during the POC: not ready, no exception, done set by the reset (S 22),
    // so the flag (rdy|exc|done&dni) is clear: 1111 0000
    ckv("status during the POC", status(), 0xf7);
    ck("port 1 read drives the bus", last_oe);
    (void)inb(0);
    ck("port 0 read drives the bus", last_oe);
    (void)inb(2);
    ck("port 2 read does not drive the bus", !last_oe);
    (void)inb(3);
    ck("port 3 read does not drive the bus", !last_oe);
    ck("IRQ tri-stated with IEN clear (S 22)", !top->irq_oe);
    ck("no DRQ after reset", !top->drq);
    run_us(T_POC - 5);
    ckv("still in the POC before T_POC", status(), 0xf7);
    run_us(8);
    // EXC asserted at the end of the POC (S 11, G 11); the flag follows it
    ckv("exception after the POC", status(), 0x57);
    ck("no command posted by a reset", drv.cmds.empty());

    // ==== the PROM's reset (0x3562..0x3580) ====
    printf("the PROM's reset sequence\n");
    outb(1, CT_RST);
    run(2);
    ck("RSTSAC resets the drive", top->drv_reset);
    ckv("RSTSAC: no exception, not ready", status(), 0xf7);
    run_us(30);                                 // more than 25 us (S 23)
    outb(1, 0);
    run(3);
    ck("drive reset released with RSTSAC", !top->drv_reset);
    ckv("POC after RSTSAC", status(), 0xf7);
    wait_poc();
    ckv("exception after RSTSAC", status(), 0x57);

    // 0x3582: READ STATUS; the PROM tests bit 0 (POR) then bit 3 (BOM)
    printf("READ STATUS, the PROM's way\n");
    uint16_t d2 = prom_read_status();
    ckv("PROM read status completes", prom_err, 0);
    // wp (0x10) and bit 7; POR (0x01), BOM (0x08) and bit 7 [H 12-4, 12-5]
    ckv("status byte 0: write protected", d2 >> 8, 0x90);
    ckv("status byte 1: POR and BOM", d2 & 0xff, 0x89);
    ckv("no error code for a POR status", decode(d2), 0);
    // after the sixth byte: ready for a command, done, no exception: 0011 0000
    ckv("status after READ STATUS", status(), 0x37);
    ck("READ STATUS is not posted to the drive", drv.cmds.empty());

    // ==== the handshake, step by step [G 19 Fig 1-7, G 22 Fig 1-10, S sheet 43] ====
    printf("READ STATUS handshake timing\n");
    outb(0, 0xc0);
    ckv("writing the command does not start it", status(), 0x37);
    outb(1, CT_REQ);
    // READY goes within 1 us of REQUEST (G 19 T3->T4)
    ck("REQUEST takes READY away", status() & ST_RDY);
    run_us(T_ACK - 3);
    ck("READY not back before T_ACK", status() & ST_RDY);
    run_us(5);
    ck("READY back after T_ACK", !(status() & ST_RDY));
    outb(1, 0);
    run_us(T_RDYOFF - 3);
    ck("READY held after REQUEST drops (G 19 T6->T8 > 20 us)", !(status() & ST_RDY));
    run_us(5);
    ck("READY dropped after T_RDYOFF", status() & ST_RDY);
    ck("direction from the controller during status (H 12-6)", status() & ST_DIR);
    run_us(T_STAT + 2);
    uint8_t s = status();
    ck("status byte 0 presented with READY", !(s & ST_RDY));
    ckv("byte 0 again: POR cleared, wp", inb(0), 0x90);
    outb(1, CT_REQ);
    ck("REQUEST takes the byte's READY away (G 22 T4->T5 < 1 us)", status() & ST_RDY);
    run_us(40);
    ck("READY stays away while REQUEST is held", status() & ST_RDY);
    outb(1, 0);
    run_us(T_STAT - 3);
    ck("next byte not before 20 us (G 22 T7->T9)", status() & ST_RDY);
    run_us(5);
    ck("next byte presented", !(status() & ST_RDY));
    ckv("byte 1: BOM only, POR reported once", inb(0), 0x88);
    outb(1, CT_REQ); run_us(25); outb(1, 0);
    for (int i = 2; i < 6; i++) {
        run_us(T_STAT + 2);
        ck("counter byte presented", !(status() & ST_RDY));
        snprintf(w, sizeof w, "status byte %d (counter, not modelled) is 0", i);
        ckv(w, inb(0), 0x00);
        outb(1, CT_REQ); run_us(25);
        if (i < 5) ck("still sending status", status() & ST_DIR);
        outb(1, 0);
    }
    run(3);
    ckv("ready again after six bytes", status(), 0x37);

    // ==== a command to the drive: BOT (0x21) [H 12-5, S 24] ====
    printf("BOT through the drive side\n");
    drv.pos = 2;
    outb(0, 0x21); outb(1, CT_REQ);
    run_us(T_ACK + 2);
    outb(1, 0);
    run_us(T_RDYOFF - 3);
    ck("command not posted before READY goes", drv.cmds.empty());
    run_us(5);
    ck("command posted after the handshake", drv.cmds.size() == 1 && drv.cmds[0] == 0x21);
    ck("busy while the drive works", (status() & (ST_RDY | ST_EXC)) == (ST_RDY | ST_EXC));
    int e = prom_wait_completion(64);
    ckv("BOT completes", e, 0);
    ckv("ready after BOT", status(), 0x37);
    ck("tape at BOT", drv.pos == 0);

    // ==== reading file 0 the PROM's way (0x3740..0x3820) ====
    printf("READ file 0 by DMA\n");
    drv.cmds.clear();
    e = prom_send(0x80);
    ckv("READ sent", e, 0);
    ck("READ posted", drv.cmds.size() == 1 && drv.cmds[0] == 0x80);
    ck("no DRQ before DMA go", !top->drq);
    ck("READY for the first block", wait_ready() == 0);
    ck("no DRQ while the block waits for DMA go", !top->drq);
    s = status();
    ck("direction from the controller during READ", s & ST_DIR);
    ck("DONE still set before DMA go", s & ST_DON);
    outb(2, 0);
    s = status();
    ck("DMA go clears DONE (S 22)", !(s & ST_DON));
    ck("DMA go takes READY (G 18 T5->T6)", s & ST_RDY);
    run(3);
    ck("DRQ after DMA go", top->drq);
    int n = dma(true, buf, 512);
    ckv("block 0: 512 bytes", n, 512);
    ck("block 0 matches the tape", memcmp(buf, data_block(0).data(), 512) == 0);
    ck("T/C on the last byte", dma_tc_seen);
    ck("DMA read drives the bus", last_oe);
    run(2);
    ck("DONE after the block", status() & ST_DON);
    ck("no DRQ after the block", !top->drq);
    e = prom_wait_completion(64);
    ckv("READY for block 1", e, 0);
    e = prom_block(buf);
    ckv("block 1 by the PROM's loop", e, 0);
    ck("block 1 matches the tape", memcmp(buf, data_block(1).data(), 512) == 0);
    // block 2 is the last of the file: the drive then meets the file mark,
    // and the PROM sees EXCEPTION where it waits for the next READY
    e = prom_block(buf);
    ck("block 2 matches the tape", memcmp(buf, data_block(2).data(), 512) == 0);
    ckv("the file mark reported as error 0x31", e, 0x31);
    ckv("status byte 0: file mark, wp", last_d2 >> 8, 0x91);
    ckv("status byte 1: nothing", last_d2 & 0xff, 0x00);
    ckv("ready after the file mark's status", status(), 0x37);

    // ==== file 1, then the end of the recorded data ====
    printf("READ file 1 from a slow drive, then no data\n");
    drv.feed_every = 6;                     // slower than a /DACK cycle
    e = prom_send(0x80);
    ckv("READ sent again", e, 0);
    ck("READY", wait_ready() == 0);
    // a command REQUEST while a block moves is not a command transfer
    outb(2, 0);
    n = dma(true, buf, 64, false);
    outb(0, 0xc0); outb(1, CT_REQ);
    run_us(T_ACK + 5);
    ck("REQUEST during DMA: no READY", status() & ST_RDY);
    outb(1, 0);
    run_us(T_RDYOFF + 5);
    ck("REQUEST during DMA: still reading", status() & ST_DIR);
    n += dma(true, buf + 64, 448);
    ckv("file 1 block 0: 512 bytes from the slow drive", n, 512);
    ck("each byte as the drive gave it", memcmp(buf, data_block(10).data(), 512) == 0);
    for (int i = 0; i < 4096 && !(status() & ST_DON); i++) poll_gap();
    e = prom_wait_completion(64);
    ckv("file 1 block 0", e, 0);
    drv.feed_every = 1;
    ck("file 1 block 0 matches", memcmp(buf, data_block(10).data(), 512) == 0);
    e = prom_block(buf);
    ckv("file 1 ends at its mark", e, 0x31);
    ck("file 1 block 1 matches", memcmp(buf, data_block(11).data(), 512) == 0);
    e = prom_send(0x80);
    ckv("READ past the last mark", e, 0);
    e = prom_wait_completion(64);
    // "Read error, no data": 100X0110 10100000 [H 12-5]
    ckv("no data reported as 0x34", e, 0x34);
    ckv("byte 0: ude, bnl, wp", last_d2 >> 8, 0x96);
    ckv("byte 1: no data", last_d2 & 0xff, 0xa0);

    // ==== interrupts [H 12-6, S 22, G 12] ====
    printf("interrupts\n");
    ck("IRQ tri-stated while IEN is clear", !top->irq_oe);
    outb(1, CT_IEN);
    ck("IEN drives IRQ", top->irq_oe);
    ck("IRQ asserted: READY", top->irq);
    ckv("status: flag with READY", status(), 0x37);
    outb(0, 0x01); outb(1, CT_IEN | CT_REQ);
    run(2);
    ck("no IRQ once REQUEST takes READY (done & !dni)", !top->irq);
    ckv("flag clear in the status register", status() & ST_IRQ, ST_IRQ);
    outb(1, CT_IEN | CT_DNI | CT_REQ);
    run(2);
    ck("DONE interrupts with DNI", top->irq);
    ckv("flag set by DONE with DNI", status() & ST_IRQ, 0);
    outb(1, CT_IEN | CT_REQ);
    run_us(T_ACK + 2);
    ck("IRQ with READY for the command byte", top->irq);
    outb(1, CT_IEN);
    run_us(T_RDYOFF + 2);
    ck("no IRQ while the drive selects", !top->irq);
    e = prom_wait_completion(64);
    ckv("SELECT (0x01) completes", e, 0);
    // the PROM's control writes are 0x40 and 0: they clear IEN
    (void)prom_read_status();
    ck("IEN cleared by a control write without it", !top->irq_oe);
    // DONE interrupt in a DMA block
    drv.pos = 0;
    e = prom_send(0x80);
    ck("READY for a block", wait_ready() == 0);
    outb(1, CT_IEN | CT_DNI);
    outb(2, 0);
    run(2);
    ck("no IRQ during the block", !top->irq && top->irq_oe);
    n = dma(true, buf, 512);
    run(2);
    ck("IRQ at the block's DONE (DNI set)", top->irq);
    outb(1, CT_IEN);
    ck("DNI clear masks DONE", !top->irq);
    run_us(150);
    ck("IRQ again with READY for the next block", top->irq);

    // ==== DMA reset [S 22: clears control, sets DONE] ====
    printf("DMA reset\n");
    outb(1, CT_IEN | CT_DNI);
    outb(2, 0);
    run(3);
    ck("DONE cleared by DMA go", !(status() & ST_DON));
    n = dma(true, buf, 100, false);
    ckv("100 bytes of block 1", n, 100);
    int before = drv.consumed_blocks;
    outb(3, 0x5a);
    ck("DMA reset clears IEN", !top->irq_oe);
    ck("DMA reset sets DONE", status() & ST_DON);
    ck("DMA reset drops DRQ", !top->drq);
    run(600);
    ck("the rest of the block drained from the drive side", drv.consumed_blocks == before + 1);
    e = prom_wait_completion(64);
    ckv("READY for block 2 after the reset", e, 0);
    e = prom_block(buf);
    ck("block 2 intact after the reset", memcmp(buf, data_block(2).data(), 512) == 0);
    ckv("then the file mark", e, 0x31);

    // ==== T/C ends a block early ====
    printf("T/C before the end of a block\n");
    e = prom_send(0x80);
    ck("READY for file 1 block 0", wait_ready() == 0);
    outb(2, 0);
    before = drv.consumed_blocks;
    n = dma(true, buf, 256);
    ckv("256 bytes moved", n, 256);
    ck("first half matches", memcmp(buf, data_block(10).data(), 256) == 0);
    run(2);
    ck("DONE at T/C", status() & ST_DON);
    ck("no DRQ after T/C", !top->drq);
    run(600);
    ck("the rest drained", drv.consumed_blocks == before + 1);
    e = prom_wait_completion(64);
    ckv("READY for the next block after T/C", e, 0);

    // ==== a command while a block is ready: RFM ends the READ [G 15; G 21 Fig 1-9] ====
    printf("READ FILE MARK during a READ\n");
    s = status();
    ck("block ready, direction in", !(s & ST_RDY) && (s & ST_DIR));
    drv.cmds.clear();
    outb(0, 0xa0); outb(1, CT_REQ);
    s = status();
    ck("REQUEST takes READY", s & ST_RDY);
    ck("REQUEST takes the direction (G 21 Fig 1-9)", !(s & ST_DIR));
    run_us(T_ACK + 2);
    ck("command byte acknowledged", !(status() & ST_RDY));
    outb(1, 0);
    ckv("READY goes after REQUEST", wait_not_ready(), 0);
    e = prom_wait_completion(64);
    ckv("RFM completes", e, 0);
    ck("RFM posted", drv.cmds.size() == 1 && drv.cmds[0] == 0xa0);
    ck("tape after the second mark", drv.pos == 7);

    // ==== DMA go before READY: the block moves without it ====
    printf("DMA reset before the first byte\n");
    drv.pos = 0;
    e = prom_send(0x80);
    ck("READY for block 0", wait_ready() == 0);
    outb(2, 0);
    ck("DMA go takes READY", status() & ST_RDY);
    outb(3, 0);
    run(4);
    ck("DMA reset before a byte: the block is ready again", !(status() & ST_RDY));
    ck("and DONE", status() & ST_DON);
    e = prom_block(buf);
    ck("the whole block after DMA go", memcmp(buf, data_block(0).data(), 512) == 0);
    ckv("READY for block 1", e, 0);
    outb(0, 0xa0); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    ckv("RFM to the end of file 0", wait_not_ready(), 0);
    ckv("RFM done", prom_wait_completion(64), 0);

    printf("DMA go before the block is ready\n");
    drv.pos = 3 + 1;                            // file 1 block 0
    outb(0, 0x80); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    outb(2, 0);
    n = dma(true, buf, 512);
    ckv("whole block without waiting for READY", n, 512);
    ck("block correct", memcmp(buf, data_block(10).data(), 512) == 0);
    run(2);
    ck("DONE", status() & ST_DON);

    // ==== AEGIS's way: one DMA go, the channel programmed for two blocks ====
    // (kernel 0x3c4a5460: DMA go once, 8237 count 0x7fff for 64 blocks; it
    // takes DONE as the end of the whole transfer)
    printf("one DMA go for two blocks, T/C on the last byte\n");
    outb(0, 0xa0); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    ckv("RFM ends file 1", wait_not_ready(), 0);
    ckv("RFM done", prom_wait_completion(64), 0);
    drv.pos = 0;
    e = prom_send(0x80);
    ck("READY for block 0", wait_ready() == 0);
    outb(1, CT_IEN | CT_DNI);
    outb(2, 0);
    drv.eager = true;
    {
        uint8_t two[1024];
        n = dma(true, two, 512, false);
        ckv("block 0 without T/C", n, 512);
        run(2);
        ck("no DONE at the end of a block without T/C", !(status() & ST_DON));
        ck("no interrupt between the blocks", !top->irq);
        n = dma(true, two + 512, 512);
        ckv("block 1 with no second DMA go", n, 512);
        ck("both blocks match the tape", memcmp(two, data_block(0).data(), 512) == 0 &&
                                         memcmp(two + 512, data_block(1).data(), 512) == 0);
        run(2);
        ck("DONE at T/C", status() & ST_DON);
        ck("the DONE interrupt", top->irq);
        ck("no DRQ after T/C", !top->drq);
    }
    drv.eager = false;
    outb(1, 0);
    ckv("READY for block 2", prom_wait_completion(64), 0);
    outb(0, 0xa0); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    ckv("RFM to the end of file 0", wait_not_ready(), 0);
    ckv("RFM done", prom_wait_completion(64), 0);

    // ==== a file mark in the middle of a transfer ====
    // AEGIS (kernel 0x3c4a5664..0x3c4a56ac) takes the 8237's residual R
    // after a READ that ended early and counts (programmed - R - 1)/512
    // blocks, a remainder being "bad tape read" 28001E: the transfer it
    // expects is whole blocks AND ONE BYTE. MAME's sc499 dack_r does the
    // same, reading the mark's block for the byte (unverified (MAME)).
    printf("a file mark met with DMA go up: one more byte, then EXCEPTION\n");
    drv.pos = 4;                                // file 1: blocks 10, 11, then a mark
    e = prom_send(0x80);
    ck("READY for block 10", wait_ready() == 0);
    outb(1, CT_IEN | CT_DNI);
    outb(2, 0);
    drv.eager = true;
    {
        static uint8_t buf[4096];
        memset(buf, 0x11, sizeof buf);
        n = dma(true, buf, 4096, true, 20000);
        ckv("two blocks and one byte (low 8 bits of the count)", n & 0xff, 1025 & 0xff);
        ckv("two blocks and one byte (block count)", n >> 9, 2);
        ck("both blocks match the tape", memcmp(buf, data_block(10).data(), 512) == 0 &&
                                         memcmp(buf + 512, data_block(11).data(), 512) == 0);
        ckv("the extra byte is the mark's first", buf[1024], 0xde);
        ckv("and nothing after it", buf[1025], 0x11);
        ck("no T/C reached", !dma_tc_seen);
        run(2);
        ck("no DONE: the transfer did not end", !(status() & ST_DON));
        ck("EXCEPTION", !(status() & ST_EXC));
        ck("no DRQ after the byte", !top->drq);
    }
    drv.eager = false;
    outb(1, 0);
    e = prom_wait_completion(64);
    ckv("reported as a file mark (0x31)", e, 0x31);
    ck("past the mark", drv.pos == 7);

    // the same with DMA reset instead of the byte: the mark is reported
    printf("a file mark met with DMA go up, then DMA reset\n");
    drv.pos = 4;
    e = prom_send(0x80);
    ck("READY for block 10", wait_ready() == 0);
    outb(2, 0);
    drv.eager = true;
    {
        static uint8_t buf[1024];
        n = dma(true, buf, 1024, false);
        ckv("two blocks", n, 1024);
        int w = 0;
        while (!top->drq && w < 20000) { run(1); w++; }
        ck("DRQ for the mark's byte", top->drq);
        ck("no EXCEPTION before the byte", status() & ST_EXC);
        outb(3, 0);
        run(4);
        ck("no DRQ after DMA reset", !top->drq);
        ck("EXCEPTION after DMA reset", !(status() & ST_EXC));
    }
    drv.eager = false;
    e = prom_wait_completion(64);
    ckv("reported as a file mark (0x31)", e, 0x31);

    // ==== write protected [H 12-5: "Write protected 10010000"] ====
    printf("WRITE on a protected cartridge\n");
    drv.pos = 0;
    e = prom_wait_completion(64);
    drv.cmds.clear();
    outb(0, 0x40); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    run_us(T_RDYOFF + 5);
    ck("WRITE refused: exception", !(status() & ST_EXC));
    ck("not posted to the drive", drv.cmds.empty());
    ck("doc read status", doc_read_status(sb));
    ckv("byte 0 write protected", sb[0], 0x90);
    outb(0, 0x60); outb(1, CT_REQ); run_us(T_ACK + 2); outb(1, 0);
    run_us(T_RDYOFF + 5);
    ck("WRITE FILE MARK refused: exception", !(status() & ST_EXC));
    ck("doc read status", doc_read_status(sb));

    // ==== illegal command [H 12-5: "111 Reserved"; "Illegal command XXXX0000 1100X000"] ====
    printf("reserved command\n");
    e = prom_send(0xe0);
    e = prom_wait_completion(64);
    ckv("illegal command reported as 0x30", e, 0x30);
    ckv("byte 1: illegal, BOM", last_d2 & 0xff, 0xc8);
    ck("not posted", drv.cmds.empty());
    // the drive refuses a position code it does not have
    e = prom_send(0x23);
    e = prom_wait_completion(64);
    ckv("drive's illegal command is 0x30 too", e, 0x30);

    // ==== no cartridge [H 12-5: "No cartridge 110X0000"] ====
    printf("no cartridge\n");
    drv.cart = false; drv.wp = false; drv.cmds.clear();
    e = prom_send(0x80);
    e = prom_wait_completion(64);
    ckv("no cartridge reported as 0x3a", e, 0x3a);
    ckv("byte 0: no cartridge", last_d2 >> 8, 0xc0);
    ck("READ not posted without a cartridge", drv.cmds.empty());
    e = prom_send(0x01);
    e = prom_wait_completion(64);
    ckv("SELECT still posted", e, 0);
    ck("SELECT reached the drive", drv.cmds.size() == 1);
    drv.cart = true;

    // ==== writing: two blocks and a file mark [S 25, sheet 33] ====
    printf("WRITE two blocks and a file mark\n");
    // the drive takes a byte only every fifth clock, slower than a /DACK
    // cycle, so DRQ has to wait for it
    drv.pos = 0; drv.take_every = 5;
    e = prom_send(0x40);
    ckv("WRITE sent", e, 0);
    ck("READY for a block to write", wait_ready() == 0);
    ck("direction to the controller for WRITE", !(status() & ST_DIR));
    Block w0 = data_block(20), w1 = data_block(21);
    memcpy(buf, w0.data(), 512);
    outb(2, 0);
    n = dma(false, buf, 512);
    ckv("block 0 written by DMA", n, 512);
    e = prom_wait_completion(64);
    ckv("READY for the next block", e, 0);
    ck("drive has block 0", drv.tape.size() >= 1 && drv.tape[0] == w0);
    memcpy(buf, w1.data(), 512);
    outb(2, 0);
    n = dma(false, buf, 512);
    e = prom_wait_completion(64);
    ck("drive has block 1", drv.tape.size() >= 2 && drv.tape[1] == w1);
    // the host ends the data with WRITE FILE MARK while READY (G 15)
    drv.cmds.clear();
    e = prom_send(0x60);
    e = prom_wait_completion(64);
    ckv("WFM completes", e, 0);
    ck("WFM posted", drv.cmds.size() == 1 && drv.cmds[0] == 0x60);
    ck("tape: two blocks and a mark", drv.tape.size() == 3 && is_fm(drv.tape[2]));
    drv.take_every = 1;
    ck("doc read status, nothing to report", doc_read_status(sb));
    // nothing set in byte 0, so its bit 7 is clear too [H 12-5]
    ckv("byte 0 with nothing to report", sb[0], 0x00);
    ckv("byte 1 with nothing to report", sb[1], 0x00);

    printf("DMA reset in the middle of a WRITE block\n");
    drv.pos = 3;
    e = prom_send(0x40);
    ck("READY", wait_ready() == 0);
    memcpy(buf, w1.data(), 512);
    outb(2, 0);
    n = dma(false, buf, 200, false);
    outb(3, 0);
    e = prom_wait_completion(64);
    ckv("READY for the next block after the reset", e, 0);
    {
        Block pad = w1;
        for (int i = 200; i < 512; i++) pad[i] = 0;
        ck("the block cut short reached the drive, zero-filled", drv.tape.size() == 4 && drv.tape[3] == pad);
    }
    e = prom_send(0x60);
    ckv("WFM", prom_wait_completion(64), 0);

    // ==== end of media while writing [H 12-5: "End of media 10001000"] ====
    printf("end of media\n");
    drv.capacity = (int)drv.pos + 1;      // room for one more block
    e = prom_send(0x40);
    ck("READY", wait_ready() == 0);
    memcpy(buf, w0.data(), 512); outb(2, 0); dma(false, buf, 512);
    e = prom_wait_completion(64);
    ckv("end of media reported as 0x38", e, 0x38);
    ckv("byte 0: EOM", last_d2 >> 8, 0x88);

    // ==== an unrecoverable data error [H 12-5: "100X0100 00000000"] ====
    printf("unrecoverable data error\n");
    drv.pos = 0; drv.bad_block = 1;
    e = prom_send(0x80);
    e = prom_block(buf);
    ckv("block 0 then the bad block: 0x36", e, 0x36);
    ckv("byte 0: ude", last_d2 >> 8, 0x84);
    drv.bad_block = -1;

    // ==== RFM answered with an exception (as QEMU's model does) ====
    printf("READ FILE MARK answered with FM\n");
    drv.pos = 0; drv.rfm_with_fm = true;
    e = prom_send(0xa0);
    e = prom_wait_completion(64);
    ckv("RFM ending in an exception reports 0x31", e, 0x31);
    drv.rfm_with_fm = false;

    // ==== RSTSAC in the middle of a READ ====
    printf("reset during a READ\n");
    drv.pos = 0;
    e = prom_send(0x80);
    ck("READY", wait_ready() == 0);
    outb(2, 0); dma(true, buf, 10, false);
    int r0 = drv.resets;
    outb(1, CT_RST); run_us(30); outb(1, 0);
    ck("the drive was reset", drv.resets == r0 + 1);
    ck("no DRQ in reset", !top->drq);
    wait_poc();
    // RSTSAC resets the processor and the drive (S 23), not the DMA logic:
    // DONE stays clear from the DMA go of the cut-short block
    ckv("exception after the POC, DONE still clear", status(), 0x47);
    d2 = prom_read_status();
    ckv("POR after RSTSAC", d2 & 0x01, 0x01);

    // ==== RESET DRV clears the control register ====
    printf("RESET DRV\n");
    outb(1, CT_IEN | CT_DNI);
    power_on();
    ck("RESET DRV clears IEN", !top->irq_oe);
    ckv("RESET DRV: POC again", status(), 0xf7);

    printf("tb_sc499: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
