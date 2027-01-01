// tb_omti8621_board.cpp - the whole OMTI 8621 board (omti8621_board.sv): the
// fixed-disk interface and the floppy section behind one connector.
//
//     make check-omti8621_board
//
// What this bench is for: the two sections "share the same physical PCB
// board but are otherwise independent" with "full concurrent operations
// between these two sections", a DMA transfer on the floppy at the same
// time as programmed I/O on the fixed disk (OMTI 8000 Series AT Reference
// p. 3-7; Technical Reference 008778-03 p. 5-6). So: the fixed disk
// behaves as tb_omti8621 and tb_omti8621_bus found it, the floppy as
// tb_omti8621_fd found it, and neither disturbs the other on the shared
// connector: SD7..0, -IOR/-IOW, RESET DRV, T/C.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vomti8621_board.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vomti8621_board *top;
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

// fixed disk: READ ($08) answers 16 bytes 0xe0.., WRITE ($0a) takes 16; the rest no data
static uint8_t wbytes[16];
static bool w_acked;
static int w_dir, w_inpos, w_got, w_ncmd;
// floppy: one 128-byte sector, bytes 1, 2, 3 ...
static bool f_acked;
static int f_inpos, f_nreq;

static void clk1() {
    top->eval();
    top->cmd_ack = 0;
    bool f_cmd = false;
    if (top->cmd_valid && !w_acked) {
        int op = top->cmd_cdb[3] >> 24;
        w_dir = op == 0x08 ? 1 : op == 0x0a ? 2 : 0;
        w_inpos = 0; w_got = 0; w_ncmd++;
        top->cmd_ack = 1; f_cmd = true;
    }
    top->rsp_valid = top->rsp_ready;
    top->rsp_dir = w_dir; top->rsp_len = w_dir ? 16 : 0; top->rsp_status = 0;
    bool f_rsp = top->rsp_ready;
    top->di_valid = w_dir == 1 && w_inpos < 16;
    top->di_byte = 0xe0 + w_inpos;
    top->do_ready = 1;
    top->fd_cmd_ack = 0;
    bool g_cmd = false;
    if (top->fd_cmd_valid && !f_acked) { f_nreq++; f_inpos = 0; top->fd_cmd_ack = 1; g_cmd = true; }
    top->fd_rsp_valid = top->fd_rsp_ready;
    top->fd_rsp_code = 0; top->fd_rsp_del = 0; top->fd_rsp_wc = 0; top->fd_rsp_bc = 0;
    top->fd_rsp_c = 0; top->fd_rsp_h = 0; top->fd_rsp_r = 1; top->fd_rsp_n = 0;
    bool g_rsp = top->fd_rsp_ready;
    top->fd_di_valid = f_inpos < 128;
    top->fd_di_byte = f_inpos + 1;
    top->fd_do_ready = 1;
    top->eval();
    bool w_di = top->di_valid && top->di_ready;
    bool w_do = top->do_valid;
    uint8_t wdb = top->do_byte;
    bool g_di = top->fd_di_valid && top->fd_di_ready;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (f_cmd) w_acked = true;
    if (f_rsp) w_acked = false;
    if (w_di) w_inpos++;
    if (w_do && w_got < 16) wbytes[w_got++] = wdb;
    if (g_cmd) f_acked = true;
    if (g_rsp) f_acked = false;
    if (g_di) f_inpos++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static unsigned oe_in;
static uint16_t ior(unsigned a, bool word = false, int len = 6) {
    top->sa = a; top->sbhe_n = !word; run(1);
    top->ior_n = 0; run(len);
    top->eval();
    uint16_t v = top->sd_out;
    oe_in = top->sd_oe;
    top->ior_n = 1; run(1); top->sbhe_n = 1; run(3);
    return v;
}
static void iow(unsigned a, uint16_t v, bool word = false, int len = 6) {
    top->sa = a; top->sbhe_n = !word; top->sd_in = v ^ 0xffff; run(1);
    top->iow_n = 0; run(len / 2);
    top->sd_in = v; run(len - len / 2);
    top->iow_n = 1; run(1); top->sbhe_n = 1; run(3);
}
static uint8_t fdma_rd(bool tc) {
    top->aen = 1; top->dack2_n = 0; run(1);
    top->ior_n = 0; top->tc = tc; run(6);
    top->eval();
    uint8_t v = top->sd_out;
    top->ior_n = 1; run(1); top->tc = 0; top->dack2_n = 1; top->aen = 0; run(3);
    return v;
}

static bool wait_w(uint8_t want) {
    for (int i = 0; i < 500; i++) if ((ior(0x1a1) & 0x0f) == want) return true;
    return false;
}
static bool wait_msr(uint8_t mask, uint8_t want) {
    for (int i = 0; i < 500; i++) if ((ior(0x3f4) & mask) == want) return true;
    return false;
}
static void wcmd(uint8_t op) {
    wait_w(0x00);
    iow(0x1a2, 0);
    for (int i = 0; i < 6; i++) { wait_w(0x0d); iow(0x1a0, i ? 0 : op); }
}
static void fcmd(std::initializer_list<uint8_t> b) {
    for (uint8_t x : b) { wait_msr(0xc0, 0x80); iow(0x3f5, x); }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vomti8621_board;
    top->ior_n = 1; top->iow_n = 1; top->dack_n = 1; top->dack2_n = 1; top->aen = 0;
    top->sbhe_n = 1; top->tc = 0; top->tick = 1;
    top->w5 = 0; top->w6 = 0; top->w22 = 0; top->w7 = 1; top->jumpers = 0x3c;
    top->drv_present = 1; top->drv_2s = 1;
    top->reset_drv = 1; run(6); top->reset_drv = 0; run(6);

    printf("both sections on one connector\n");
    ckv("Winchester STATUS at $1A1", ior(0x1a1) & 0xff, 0xc0);
    ckv("floppy MSR at $3F4 (765 in reset after RESET DRV)", ior(0x3f4) & 0xff, 0x00);
    ckv("the Winchester's STATUS drives SD7..0", oe_in & 1, 1);
    top->sa = 0x1a0; top->eval();
    ck("-I/O CS16 for $1A0", top->iocs16_pull);
    top->sa = 0x3f5; top->eval();
    ck("not for the floppy's data register ($3F5): eight-bit", !top->iocs16_pull);
    top->sa = 0x3f4; top->eval();
    ck("nor its MSR", !top->iocs16_pull);
    top->sa = 0x000;
    ckv("CONFIGURATION at $1A2 is the jumpers", ior(0x1a2) & 0xff, 0x3c);
    iow(0x3f2, 0x1c);
    ckv("DOR at $3F2", top->dor, 0x1c);
    ckv("writing the floppy's DOR leaves the Winchester idle", ior(0x1a1) & 0xff, 0xc0);
    iow(0x1a3, 0x02);          // Winchester MASK: interrupt enable
    ckv("and the floppy's DOR is not the Winchester's MASK", top->dor, 0x1c);
    iow(0x1a3, 0x00);

    printf("the fixed disk as before\n");
    wcmd(0x00);
    ck("TEST DRIVE READY reaches the controller side", (run(20), w_ncmd == 1));
    ck("STATUS byte phase", wait_w(0x0f));
    ckv("status byte", ior(0x1a0) & 0xff, 0x00);
    ckv("idle again", ior(0x1a1) & 0xff, 0xc0);

    printf("concurrent: floppy DMA while the fixed disk transfers by programmed I/O\n");
    for (int i = 0; i < 4; i++) { fcmd({0x08}); wait_msr(0xc0, 0xc0); ior(0x3f5); wait_msr(0xc0, 0xc0); ior(0x3f5); }
    fcmd({0x03, 0x00, 0x00});
    fcmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x07, 0x80});
    wcmd(0x08);
    for (int i = 0; i < 500 && !top->drq2; i++) run(1);
    ck("DRQ2 while the Winchester command runs", top->drq2);
    ck("the Winchester's DRQ is not the floppy's", !top->drq);
    bool wok = true, fok = true;
    int fn = 0, wn = 0;
    // interleave: a floppy DMA byte, a Winchester word
    while (fn < 128 || wn < 8) {
        if (fn < 128) {
            for (int k = 0; k < 500 && !top->drq2; k++) run(1);
            fok &= fdma_rd(fn == 127) == (uint8_t)(fn + 1);
            fn++;
        }
        if (wn < 8) {
            wait_w(0x0b);
            uint16_t v = ior(0x1a0, true);
            wok &= v == (uint16_t)((0xe0 + 2 * wn) | ((0xe0 + 2 * wn + 1) << 8));
            wn++;
        }
    }
    ck("128 floppy bytes by DMA intact", fok);
    ck("8 Winchester words by programmed I/O intact", wok);
    ck("IRQ6 for the floppy's result", (wait_msr(0xc0, 0xc0), top->irq6));
    ck("and not IRQ14 (not enabled)", !top->irq14);
    uint8_t r[7];
    for (int i = 0; i < 7; i++) { wait_msr(0xc0, 0xc0); r[i] = ior(0x3f5) & 0xff; }
    ckv("floppy ST0: normal termination by T/C", r[0], 0x00);
    ck("Winchester status byte", wait_w(0x0f));
    ckv("its status", ior(0x1a0) & 0xff, 0x00);
    ck("IRQ6 low", !top->irq6);

    printf("the fixed disk's own DMA pair (-DACK, not -DACK2)\n");
    iow(0x1a3, 0x01);                       // MASK: DMA enable
    wcmd(0x08);
    for (int i = 0; i < 500 && !top->drq; i++) run(1);
    ck("DRQ for the Winchester with DMAE", top->drq);
    ck("not DRQ2", !top->drq2);
    {
        top->aen = 1; top->dack2_n = 0; top->sbhe_n = 0; run(1);
        top->ior_n = 0; run(6); top->eval();
        ck("-DACK2 does not take the Winchester's word", top->drq);
        top->ior_n = 1; run(2); top->dack2_n = 1; top->aen = 0; top->sbhe_n = 1; run(3);
        top->aen = 1; top->dack_n = 0; top->sbhe_n = 0; run(1);
        top->ior_n = 0; run(6); top->eval();
        uint16_t v = top->sd_oe == 3 ? top->sd_out : 0;
        top->ior_n = 1; run(2); top->dack_n = 1; top->aen = 0; top->sbhe_n = 1; run(3);
        ckv("-DACK delivers it", v, 0xe1e0);
    }
    iow(0x1a3, 0x00);
    for (int i = 0; i < 7; i++) { wait_w(0x0b); ior(0x1a0, true); }
    ck("status byte phase", wait_w(0x0f));
    ior(0x1a0);

    printf("interrupts are separate\n");
    iow(0x1a3, 0x02);
    wcmd(0x00);
    ck("IRQ14 at the Winchester's status phase", (wait_w(0x0f), top->irq14));
    ck("not IRQ6", !top->irq6);
    ior(0x1a0);
    ck("IRQ14 cleared by the status byte", !top->irq14);

    printf("RESET DRV resets both\n");
    wcmd(0x00);
    top->reset_drv = 1; run(6); top->reset_drv = 0; run(6);
    ckv("floppy DOR cleared", top->dor, 0x00);
    ckv("floppy MSR 00", ior(0x3f4) & 0xff, 0x00);
    ck("the Winchester's command is forgotten (busy low)", !top->busy);
    ckv("Winchester STATUS idle after its reset window", ior(0x1a1) & 0xff, 0xc0);

    printf("\n%d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
