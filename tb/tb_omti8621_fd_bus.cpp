// tb_omti8621_fd_bus.cpp - the OMTI 8621's floppy section behind the AT bus
// I/O cycle (omti8621_fd_bus.sv): the register decode from W7, AEN,
// -IOR/-IOW strobes of any length, eight-bit lanes, -DACK2 cycles with
// T/C, IRQ6 and DRQ2, RESET DRV.
//
//     make check-omti8621_fd_bus
//
// Expectations from the OMTI 8000 Series AT Reference (3001241 rev D): the
// floppy base Table 2-1 (p. 2-3: W7 in $3F0, out $370), the registers
// Table 4-3 (p. 4-5), the I/O channel pp. 3-4..3-7; the Technical
// Reference p. 5-7 (the floppy is 8-bit and uses a DMA channel). The 765
// protocol is tb_omti8621_fd's business; this bench checks that each bus
// cycle reaches the core once, at the right edge, with the right data.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vomti8621_fd_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vomti8621_fd_bus *top;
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

// an image of one track of 128-byte sectors whose bytes are 1, 2, 3...
static bool acked, rsp_done;
static int inpos, nreq, last_op;
static int written;
static uint8_t wbuf[128];

static void clk1() {
    top->eval();
    top->fd_cmd_ack = 0;
    bool f_cmd = false;
    if (top->fd_cmd_valid && !acked) {
        nreq++;
        last_op = top->fd_op;
        inpos = 0; written = 0;
        top->fd_cmd_ack = 1; f_cmd = true;
    }
    top->fd_rsp_valid = top->fd_rsp_ready;
    top->fd_rsp_code = 0; top->fd_rsp_del = 0; top->fd_rsp_wc = 0; top->fd_rsp_bc = 0;
    top->fd_rsp_c = 0; top->fd_rsp_h = 0; top->fd_rsp_r = 1; top->fd_rsp_n = 0;
    bool f_rsp = top->fd_rsp_ready;
    top->fd_di_valid = inpos < 128;
    top->fd_di_byte = inpos + 1;
    top->fd_do_ready = 1;
    top->eval();
    bool f_di = top->fd_di_valid && top->fd_di_ready;
    bool f_do = top->fd_do_valid;
    uint8_t dob = top->fd_do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (f_cmd) acked = true;
    if (f_rsp) acked = false;
    if (f_di) inpos++;
    if (f_do && written < 128) wbuf[written++] = dob;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static void idle() {
    top->ior_n = 1; top->iow_n = 1; top->dack_n = 1; top->aen = 0; top->tc = 0;
}

static unsigned oe_in, oe_after;
static uint8_t ior(unsigned a, int len = 6) {
    top->sa = a; run(1);
    top->ior_n = 0; run(len);
    top->eval();
    uint8_t v = top->sd_out;
    oe_in = top->sd_oe;
    top->ior_n = 1; top->eval(); oe_after = top->sd_oe;
    run(4);
    return v;
}
static void iow(unsigned a, uint8_t v, int len = 6) {
    top->sa = a; top->sd_in = v ^ 0xff; run(1);
    top->iow_n = 0; run(len / 2);
    top->sd_in = v; run(len - len / 2);
    top->iow_n = 1; run(4);
}
static uint8_t dack_rd(bool tc, int len = 6) {
    top->aen = 1; top->dack_n = 0; run(1);
    top->ior_n = 0; top->tc = tc; run(len);
    top->eval();
    uint8_t v = top->sd_out;
    oe_in = top->sd_oe;
    top->ior_n = 1; top->eval(); oe_after = top->sd_oe;
    run(1); top->tc = 0; top->dack_n = 1; top->aen = 0; run(3);
    return v;
}
static void dack_wr(uint8_t v, bool tc) {
    top->aen = 1; top->dack_n = 0; top->sd_in = v; run(1);
    top->iow_n = 0; top->tc = tc; run(6); top->iow_n = 1; run(1);
    top->tc = 0; top->dack_n = 1; top->aen = 0; run(3);
}

static unsigned B = 0x3f0;
enum { DOR = 2, MSR = 4, DATA = 5, ACR = 6, DIR = 7 };
static bool wait_msr(uint8_t mask, uint8_t want) {
    for (int i = 0; i < 300; i++) if ((ior(B + MSR) & mask) == want) return true;
    return false;
}
static void cmd(std::initializer_list<uint8_t> b) {
    for (uint8_t x : b) { wait_msr(0xc0, 0x80); iow(B + DATA, x); }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vomti8621_fd_bus;
    idle();
    top->tick = 1;
    top->w7 = 1;
    top->drv_present = 1; top->drv_2s = 1; top->drv_wp = 0; top->drv_dchg = 0;
    top->fd_cmd_ack = 0;
    top->reset_drv = 1; run(6); top->reset_drv = 0; run(6);

    printf("the register decode (Table 2-1, Table 4-3)\n");
    ckv("$3F4: MSR reads 00 while the 765 is held in reset", ior(0x3f4), 0x00);
    ckv("on SD7..0 during -IOR", oe_in, 1);
    ckv("and not after it", oe_after, 0);
    iow(0x3f2, 0x1c);
    ckv("$3F2: DOR holds the byte written", top->dor, 0x1c);
    ckv("$3F4: RQM after leaving reset", ior(0x3f4), 0x80);
    ck("IRQ6 for the four polling interrupts", top->irq6);
    for (int i = 0; i < 4; i++) {
        cmd({0x08});
        wait_msr(0xc0, 0xc0); ior(0x3f5); wait_msr(0xc0, 0xc0); ior(0x3f5);
    }
    ck("IRQ6 low once they are read", !top->irq6);
    ior(0x3f2); ckv("$3F2 read: write-only, not driven", oe_in, 0);
    ior(0x3f0); ckv("$3F0 read: not answered", oe_in, 0);
    ior(0x3f1); ckv("$3F1 read: not answered", oe_in, 0);
    ior(0x3f3); ckv("$3F3 read: not answered", oe_in, 0);
    ior(0x3f6); ckv("$3F6 read: write-only", oe_in, 0);
    iow(0x3f6, 0x2d); ckv("$3F6: ACR", top->acr, 0x2d);
    iow(0x3f7, 0x01); ckv("$3F7 write: DCR", top->dcr, 0x01);
    top->drv_dchg = 1;
    ckv("$3F7 read: DIR bit 7 is the diskette change of the drive DOR selects", ior(0x3f7), 0x80);
    top->drv_dchg = 0;
    ckv("and follows the pin", ior(0x3f7), 0x00);
    ior(0x1a1); ckv("a Winchester port ($1A1): not this section", oe_in, 0);
    iow(0x1a2, 0x00); ckv("a write there does not reach DOR", top->dor, 0x1c);
    iow(0x372, 0x0c); ckv("$372 with W7 in: not decoded", top->dor, 0x1c);
    iow(0x3fa, 0x0c); ckv("$3FA (SA3 set): not decoded", top->dor, 0x1c);
    ior(0x3fc); ckv("$3FC (SA3 set): not driven", oe_in, 0);
    top->aen = 1; iow(0x3f2, 0x0c); top->aen = 0;
    ckv("AEN high: no port answers", top->dor, 0x1c);
    top->aen = 1; ior(0x3f4); ckv("AEN: no read", oe_in, 0); top->aen = 0;
    iow(0x3f2, 0x1c);

    printf("W7 out: $370 (Table 2-1)\n");
    top->w7 = 0;
    iow(0x372, 0x14); ckv("$372: DOR", top->dor, 0x14);
    iow(0x3f2, 0x1c); ckv("$3F2: not decoded", top->dor, 0x14);
    ckv("$374: MSR", ior(0x374), 0x80);
    top->w7 = 1;
    iow(0x3f2, 0x1c);

    printf("strobes of any length; reads once, writes at the end\n");
    // a SPECIFY through a long strobe, a short one
    for (int len : {4, 5, 12}) {
        char b[80];
        cmd({0x03, 0x00, 0x01});      // non-DMA
        wait_msr(0xff, 0x80);
        snprintf(b, sizeof b, "SPECIFY through %d-clock read strobes leaves the 765 idle", len);
        ckv(b, ior(0x3f4, len), 0x80);
    }
    // READ DATA of the one sector: programmed I/O through strobes of different length
    int nr0 = nreq;
    for (uint8_t x : {0x46, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x07, 0x80}) {
        wait_msr(0xc0, 0x80);
        iow(0x3f5, x, 3);
    }
    ck("the command reached the image port", (wait_msr(0x20, 0x20), nreq == nr0 + 1));
    ckv("READ op", last_op, 0);
    bool ok = true;
    for (int i = 0; i < 128; i++) {
        wait_msr(0x80, 0x80);
        ok &= ior(0x3f5, 4 + (i % 5) * 3) == (uint8_t)(i + 1);
    }
    ck("128 bytes, each read once however long its strobe", ok);
    ck("the result phase follows", wait_msr(0xc0, 0xc0));
    ck("IRQ6 at the result phase", top->irq6);
    uint8_t r[7];
    for (int i = 0; i < 7; i++) { wait_msr(0xc0, 0xc0); r[i] = ior(0x3f5, 4 + i); }
    ckv("ST0", r[0], 0x40);
    ckv("ST1 (end of cylinder)", r[1], 0x80);
    ck("IRQ6 low after the result", !top->irq6);

    printf("a DMA cycle: -DACK2, DRQ2, T/C\n");
    iow(0x3f2, 0x1c);
    cmd({0x03, 0x00, 0x00});          // DMA mode
    cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x07, 0x80});
    for (int i = 0; i < 300 && !top->drq2; i++) run(1);
    ck("DRQ2 up with the first byte", top->drq2);
    ckv("byte 1 by -DACK2 with -IOR: SD7..0 driven", dack_rd(false), 1);
    ckv("SD driven for the strobe", oe_in, 1);
    ckv("and released after", oe_after, 0);
    bool dok = true;
    for (int i = 1; i < 128; i++) {
        for (int k = 0; k < 300 && !top->drq2; k++) run(1);
        dok &= dack_rd(i == 127) == (uint8_t)(i + 1);
    }
    ck("127 more bytes", dok);
    ck("T/C with the last byte ended the command", wait_msr(0xc0, 0xc0));
    for (int i = 0; i < 7; i++) r[i] = ior(0x3f5);
    ckv("normal termination (T/C, not EN): ST0", r[0], 0x00);
    ckv("ST1", r[1], 0x00);
    ckv("C+1 (last sector of the track)", r[3], 0x01);
    ckv("R = 1", r[5], 0x01);
    // a DMA write, T/C mid-way
    cmd({0x45, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x07, 0x80});
    for (int i = 0; i < 300 && !top->drq2; i++) run(1);
    ck("DRQ2 for a write", top->drq2);
    for (int i = 0; i < 10; i++) {
        for (int k = 0; k < 300 && !top->drq2; k++) run(1);
        dack_wr(0xa0 + i, i == 9);
    }
    ck("command ends", wait_msr(0xc0, 0xc0));
    run(300);
    ckv("the write strobe's last data and T/C: byte 0", wbuf[0], 0xa0);
    ckv("byte 9 (T/C taken from the write cycle)", wbuf[9], 0xa9);
    ckv("the rest zero-filled", wbuf[10], 0x00);
    ckv("to the end of the 128-byte field", written, 128);
    for (int i = 0; i < 7; i++) ior(0x3f5);

    printf("RESET DRV\n");
    top->reset_drv = 1; run(6); top->reset_drv = 0; run(6);
    ckv("DOR cleared", top->dor, 0x00);
    ckv("MSR reads 00", ior(0x3f4), 0x00);
    ck("IRQ6 low", !top->irq6);

    printf("\n%d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
