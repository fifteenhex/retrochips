// tb_omti8621_bus.cpp - the OMTI 8621 behind the AT bus I/O cycle
// (omti8621_bus.sv): the port decode from the W5/W6/W22 jumpers, AEN,
// -IOR/-IOW strobes of any length, -SBHE word cycles, -I/O CS16, -DACK
// cycles and RESET DRV.
//
//     make check-omti8621_bus
//
// Expectations from the OMTI 8000 Series AT Reference (3001241 rev D):
// the base addresses Table 2-1 (p. 2-3), the I/O channel signals pp.
// 3-4..3-7, the ports and the protocol pp. 4-2..4-4. The protocol itself
// is tb_omti8621's business; this bench checks that each bus cycle
// reaches the core once, at the right edge, with the right data.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vomti8621_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vomti8621_bus *top;
static int fails, checks;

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

// a controller side that answers READ (one 8-byte block), and a DATA OUT
// command ($0A) of 4 bytes, everything else with no data
static uint8_t blk[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
static uint8_t got[8];
static int gotn, ncmd, resets, dir, inpos;
static uint8_t cdb0;
static bool acked;

static void clk1() {
    top->eval();
    top->cmd_ack = 0;
    bool f_cmd = false;
    if (top->cmd_valid && !acked) {
        cdb0 = top->cmd_cdb[3] >> 24;
        ncmd++;
        dir = cdb0 == 0x08 ? 1 : cdb0 == 0x0a ? 2 : 0;
        inpos = 0; gotn = 0;
        top->cmd_ack = 1; f_cmd = true;
    }
    top->rsp_valid = top->rsp_ready;
    top->rsp_dir = dir; top->rsp_len = dir == 1 ? 8 : dir == 2 ? 4 : 0;
    top->rsp_status = 0;
    bool f_rsp = top->rsp_ready;
    top->di_valid = dir == 1 && inpos < 8;
    top->di_byte = blk[inpos & 7];
    top->do_ready = 1;
    top->eval();
    bool f_di = top->di_valid && top->di_ready;
    bool f_do = top->do_valid;
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (f_cmd) acked = true;
    if (f_rsp) acked = false;
    if (f_di) inpos++;
    if (f_do && gotn < 8) got[gotn++] = dob;
    if (top->bus_reset) resets++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static void idle() {
    top->ior_n = 1; top->iow_n = 1; top->dack_n = 1; top->aen = 0; top->sbhe_n = 1;
}

// -IOR for `len` clocks at `a`; the value late in the strobe
static unsigned oe_in, oe_after;
static uint16_t ior(unsigned a, bool word = false, int len = 6) {
    top->sa = a; top->sbhe_n = !word; run(1);
    top->ior_n = 0; run(len);
    top->eval();
    uint16_t v = top->sd_out;
    oe_in = top->sd_oe;
    top->ior_n = 1; top->eval(); oe_after = top->sd_oe;
    run(1); top->sbhe_n = 1; run(3);
    return v;
}
// -IOW: the data changes half way; the value on the last clock counts
static void iow(unsigned a, uint16_t v, bool word = false, int len = 6) {
    top->sa = a; top->sbhe_n = !word; top->sd_in = v ^ 0xffff; run(1);
    top->iow_n = 0; run(len / 2);
    top->sd_in = v; run(len - len / 2);
    top->iow_n = 1; run(1); top->sbhe_n = 1; run(3);
}
static uint16_t dack_rd(int len = 6) {
    top->aen = 1; top->dack_n = 0; run(1);
    top->ior_n = 0; run(len);
    top->eval();
    uint16_t v = top->sd_out;
    oe_in = top->sd_oe;
    top->ior_n = 1; top->eval(); oe_after = top->sd_oe;
    run(1); top->dack_n = 1; top->aen = 0; run(3);
    return v;
}
static void dack_wr(uint16_t v) {
    top->aen = 1; top->dack_n = 0; top->sd_in = v; run(1);
    top->iow_n = 0; run(6); top->iow_n = 1; run(1);
    top->dack_n = 1; top->aen = 0; run(3);
}

static unsigned B = 0x1a0;
static uint8_t st() { return ior(B + 1) & 0xff; }
static bool wait_st(uint8_t want) {
    for (int i = 0; i < 500; i++) if ((st() & 0x0f) == want) return true;
    return false;
}
static void cmd(uint8_t op) {
    wait_st(0x00);
    iow(B + 2, 0);
    for (int i = 0; i < 6; i++) { wait_st(0x0d); iow(B, i ? 0 : op); }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vomti8621_bus;
    idle();
    top->tick = 1;
    top->w5 = 0; top->w6 = 0; top->w22 = 0; top->jumpers = 0x3c;
    top->reset_drv = 1; run(6); top->reset_drv = 0; run(6);

    printf("the port decode (Table 2-1, p. 2-3)\n");
    ckv("$1A1: STATUS", st(), 0xc0);
    ckv("on SD7..0 during -IOR", oe_in, 1);
    ckv("and not after it", oe_after, 0);
    ckv("$1A2: CONFIGURATION", ior(0x1a2) & 0xff, 0x3c);
    ior(0x1a3);
    ckv("$1A3 read: N/A", oe_in, 0);
    ior(0x321);
    ckv("$321 with W22 out: nothing", oe_in, 0);
    ior(0x1a5);
    ckv("$1A5 with W5 out: nothing", oe_in, 0);
    top->aen = 1; ior(0x1a1); top->aen = 0;
    ckv("AEN high: nothing", oe_in, 0);
    top->w22 = 1; top->w5 = 1;
    ckv("W22 W5 in: $325 is STATUS", ior(0x325) & 0xff, 0xc0);
    ckv("driven", oe_in, 1);
    ior(0x1a5);
    ckv("and $1A5 is nothing", oe_in, 0);
    top->w22 = 0; top->w5 = 0; top->w6 = 1;
    ckv("W6 in: $1A9", ior(0x1a9) & 0xff, 0xc0);
    ior(0x1a1);
    ckv("and $1A1 is nothing", oe_in, 0);
    top->w6 = 0;

    printf("-I/O CS16 from the address (p. 3-7)\n");
    top->sa = 0x1a0; top->eval();
    ck("at $1A0", top->iocs16_pull);
    top->sa = 0x1a1; top->eval();
    ck("not at $1A1", !top->iocs16_pull);
    top->sa = 0x1a0; top->aen = 1; top->eval();
    ck("not with AEN", !top->iocs16_pull);
    top->aen = 0; top->sa = 0x320; top->eval();
    ck("not at another board's base", !top->iocs16_pull);

    printf("a command through the cycles\n");
    cmd(0x08);
    ckv("the CDB reached the controller side", cdb0, 0x08);
    ckv("once", ncmd, 1);
    ck("data in", wait_st(0x0b));
    uint16_t w0 = ior(B, true, 20);
    ckv("a word: byte 0 in SD7..0", w0, 0x2211);
    ckv("both lanes driven", oe_in, 3);
    ckv("a long -IOR takes one word: the next is the second", ior(B, true), 0x4433);
    wait_st(0x0b);
    ckv("-SBHE high: a byte", ior(B, false) & 0xff, 0x55);
    ckv("on SD7..0 only", oe_in, 1);
    wait_st(0x0b);
    ckv("then the next byte", ior(B, false) & 0xff, 0x66);
    wait_st(0x0b);
    ckv("last word", ior(B, true), 0x8877);
    ck("status phase", wait_st(0x0f));
    ckv("status byte", ior(B) & 0xff, 0x00);
    ckv("idle", st(), 0xc0);

    printf("a word write and its data (p. 4-2)\n");
    cmd(0x0a);
    ck("data out", wait_st(0x09));
    iow(B, 0xb2a1, true);
    wait_st(0x09);
    iow(B, 0xd4c3, true);
    ck("status phase", wait_st(0x0f));
    ck("bytes in order, the value of the strobe's end",
       gotn == 4 && got[0] == 0xa1 && got[1] == 0xb2 && got[2] == 0xc3 && got[3] == 0xd4);
    ior(B);

    printf("-DACK cycles and IRQ14\n");
    iow(B + 3, 0x03);                    // DMA and interrupt enable
    cmd(0x08);
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    ck("DRQ", top->drq);
    ckv("-DACK -IOR: a word", dack_rd(20), 0x2211);
    ckv("both lanes", oe_in, 3);
    ckv("released with -IOR", oe_after, 0);
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    ckv("one word per -DACK cycle", dack_rd(), 0x4433);
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    dack_rd();
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    dack_rd();
    ck("status phase", wait_st(0x0f));
    ck("IRQ14", top->irq14);
    ior(B);
    ck("cleared by the status byte", !top->irq14);
    cmd(0x0a);
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    dack_wr(0x0201);
    for (int i = 0; i < 100 && !top->drq; i++) run(1);
    dack_wr(0x0403);
    ck("status phase", wait_st(0x0f));
    ck("-DACK -IOW: words in order", gotn == 4 && got[0] == 1 && got[1] == 2 && got[2] == 3 && got[3] == 4);
    ior(B);

    printf("RESET (port 1 write) and RESET DRV\n");
    int r0 = resets;
    iow(B + 1, 0x00);
    ckv("one software reset", resets - r0, 1);
    run(150);
    iow(B + 3, 0x02);
    cmd(0x00);
    ck("status phase", wait_st(0x0f));
    top->reset_drv = 1; run(4); top->reset_drv = 0; run(4);
    ckv("RESET DRV: idle", st(), 0xc0);
    ck("no IRQ14", !top->irq14);

    top->final();
    delete top;
    printf("tb_omti8621_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
