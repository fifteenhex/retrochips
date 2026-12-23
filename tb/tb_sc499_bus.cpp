// tb_sc499_bus.cpp - the SC-499 behind its AT-bus pins (sc499_bus.sv):
// the address decode, /IOR and /IOW cycles several clocks long, /DACK
// cycles with T/C, and the data bus driven only while a read lasts.
//
//     make check-sc499_bus
//
// The board's own behaviour is tb_sc499's; this checks that a pin-level
// cycle reaches it once, at the right address, with the right data.
// Expected values from [H] the Domain Engineering Handbook ch. 12
// (12-4..12-6), [S] Apollo's 008845 specification and [G] Archive's
// Information Guide, as in tb_sc499.cpp. `tick` is high on every clock
// here, so a microsecond is one clock; BASE is 0x200 [S 8, G 4].
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vsc499_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>

static Vsc499_bus *top;
static int fails, checks;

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

// the drive side: one block to read, and a sink for written bytes
static uint8_t blk[512], sink[600];
static int fidx = 512, nsink, pend = -1;
static int last_cmd = -1;

static void clk1() {
    top->tick = 1;
    top->cmd_ready = top->cmd_valid;
    top->rsp_valid = top->rsp_ready && pend >= 0;
    top->rsp_code = pend < 0 ? 0 : pend;
    top->di_valid = fidx < 512;
    top->di_byte = fidx < 512 ? blk[fidx] : 0;
    top->do_ready = 1;
    top->clk = 0; top->eval();
    bool fc = top->cmd_valid && top->cmd_ready;
    int cb = top->cmd_byte;
    bool fr = top->rsp_valid && top->rsp_ready;
    bool fd = top->di_valid && top->di_ready;
    bool fo = top->do_valid && top->do_ready;
    int ob = top->do_byte;
    top->clk = 1; top->eval();
    if (fc) last_cmd = cb;
    if (fr) pend = -1;
    if (fd) fidx++;
    if (fo && nsink < 600) sink[nsink++] = ob;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// an I/O read of `port`, /IOR held for `len` clocks; the value is what is
// on D7..D0 on the strobe's last clock; *oe whether it was driven then,
// *oe_after whether it still is the clock after /IOR goes
static uint8_t io_rd(unsigned port, bool *oe = nullptr, bool *oe_after = nullptr, int len = 6) {
    top->aen = 0; top->sa = port; run(1);
    top->ior_n = 0;
    run(len - 1);
    top->eval();
    uint8_t v = top->d_out;
    if (oe) *oe = top->d_oe;
    clk1();
    top->ior_n = 1; top->eval();
    if (oe_after) *oe_after = top->d_oe;
    run(2);
    return v;
}
static void io_wr(unsigned port, uint8_t v, bool aen = false, int len = 6) {
    top->aen = aen; top->sa = port; top->d_in = v; run(1);
    top->iow_n = 0; run(len);
    top->iow_n = 1; run(1);
    top->d_in = 0xee; top->aen = 0; run(2);   // the data goes away after the strobe
}
// one /DACK cycle: AEN high, /DACK, /IOR or /IOW, T/C with it
static uint8_t dma_rd(bool tc, bool *oe = nullptr) {
    top->aen = 1; top->sa = 0x3ff; top->dack_n = 0; top->tc = tc; run(1);
    top->ior_n = 0; run(4);
    top->eval();
    uint8_t v = top->d_out;
    if (oe) *oe = top->d_oe;
    clk1();
    top->ior_n = 1; run(1);
    top->dack_n = 1; top->tc = 0; top->aen = 0; run(2);
    return v;
}
static void dma_wr(uint8_t v, bool tc) {
    top->aen = 1; top->sa = 0x3ff; top->dack_n = 0; top->tc = tc; top->d_in = v; run(1);
    top->iow_n = 0; run(4);
    top->iow_n = 1; run(1);
    top->dack_n = 1; top->tc = 0; top->aen = 0; top->d_in = 0xee; run(2);
}
static int wait_st(uint8_t m, uint8_t want) {
    for (int i = 0; i < 2000; i++) { if ((io_rd(0x201) & m) == want) return 1; run(3); }
    return 0;
}
static void command(uint8_t c) {
    io_wr(0x200, c); io_wr(0x201, 0x40);
    wait_st(0x40, 0x00);
    io_wr(0x201, 0x00);
    wait_st(0x40, 0x40);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vsc499_bus;
    bool oe, oe_after;
    top->ior_n = 1; top->iow_n = 1; top->dack_n = 1; top->aen = 0; top->tc = 0;
    top->cart_in = 1; top->wprot = 1; top->at_bot = 1;
    for (int i = 0; i < 512; i++) blk[i] = (uint8_t)(i * 13 + 5);

    printf("decode\n");
    top->reset_drv = 1; run(4); top->reset_drv = 0; run(4);
    // POC: 1111 0000 [H 12-6; S 22: RESET DRV sets DONE]
    ckv("status at 0x201", io_rd(0x201, &oe, &oe_after), 0xf0);
    ck("D driven during the read", oe);
    ck("D released as /IOR ends", !oe_after);
    io_rd(0x202, &oe);
    ck("0x202 does not drive D", !oe);
    io_rd(0x205, &oe);
    ck("0x205 (base + 5) does not drive D", !oe);
    io_rd(0x209, &oe);
    ck("0x209 (another board) does not drive D", !oe);
    io_rd(0x201 | 0x100, &oe);
    ck("0x301 does not drive D", !oe);
    top->aen = 1; top->sa = 0x201; run(1); top->ior_n = 0; run(5); top->eval();
    oe = top->d_oe; top->ior_n = 1; top->aen = 0; run(3);
    ck("AEN high: no register read", !oe);

    printf("the POC and READ STATUS through the pins\n");
    run(100000 + 4);
    ckv("exception after the POC", io_rd(0x201), 0x50);
    // a write to 0x209 or with AEN high must not reach the board
    io_wr(0x201, 0x40, true);
    io_wr(0x209, 0x40);
    run(40);
    ckv("writes elsewhere ignored", io_rd(0x201), 0x50);
    command(0xc0);
    uint8_t sb[6];
    for (int i = 0; i < 6; i++) {
        wait_st(0x40, 0x00);
        sb[i] = io_rd(0x200);
        io_wr(0x201, 0x40); run(25); wait_st(0x40, 0x40); io_wr(0x201, 0x00);
    }
    // byte 0: wp; byte 1: POR and BOM [H 12-4, 12-5]
    ckv("byte 0 through the pins", sb[0], 0x90);
    ckv("byte 1 through the pins", sb[1], 0x89);
    ckv("byte 2 through the pins", sb[2], 0x00);
    ckv("ready", io_rd(0x201), 0x30);

    printf("a READ block by /DACK cycles\n");
    command(0x80);
    ck("READ reached the drive", last_cmd == 0x80);
    fidx = 0; pend = 1;                 // BLOCK
    ck("READY for the block", wait_st(0x40, 0x00));
    io_wr(0x202, 0);
    run(4);
    ck("DRQ", top->drq);
    uint8_t got[512];
    bool all_oe = true;
    for (int i = 0; i < 512; i++) {
        got[i] = dma_rd(i == 511, &oe);
        all_oe = all_oe && oe;
    }
    ck("512 bytes, each once", fidx == 512);
    ck("the block's bytes", memcmp(got, blk, 512) == 0);
    ck("D driven in every /DACK read", all_oe);
    ck("DONE", io_rd(0x201) & 0x10);
    ck("no DRQ", !top->drq);
    pend = 2;                           // FM
    ck("exception", wait_st(0x20, 0x00));

    printf("a WRITE block by /DACK cycles\n");
    top->wprot = 0;
    command(0xc0);
    for (int i = 0; i < 6; i++) {
        wait_st(0x40, 0x00); io_rd(0x200);
        io_wr(0x201, 0x40); run(25); wait_st(0x40, 0x40); io_wr(0x201, 0x00);
    }
    command(0x40);
    pend = 1;
    ck("READY to write", wait_st(0x40, 0x00));
    io_wr(0x202, 0);
    nsink = 0;
    for (int i = 0; i < 256; i++) dma_wr((uint8_t)(i ^ 0xa5), i == 255);
    run(600);
    ck("a T/C at 256 ends the block: 512 bytes to the drive", nsink == 512);
    bool okw = true;
    for (int i = 0; i < 256; i++) okw = okw && sink[i] == (uint8_t)(i ^ 0xa5);
    for (int i = 256; i < 512; i++) okw = okw && sink[i] == 0;
    ck("written bytes, then the zero fill", okw);
    ck("DONE at T/C", io_rd(0x201) & 0x10);

    printf("tb_sc499_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
