/*
 * test_sc499.c - checks the LIBRARY: that retrochips_sc499.h's calls reach
 * the verilated SC-499 the way the header says -- port access, time, the
 * DMA cycles, IRQ and DRQ, and the polled drive side. The board's
 * behaviour is tb/tb_sc499's.
 *
 * The sequence is the DN3500 boot PROM's: reset, READ STATUS (expecting
 * POR), READ, two blocks by DMA and the file mark after them; then a
 * WRITE of one block and a WRITE FILE MARK.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_sc499.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static RetrochipsSc499 *c;

/* the drive: a tape of two data blocks and a file mark */
static uint8_t tape[4][512];
static int ntape = 3, pos, cur = -1, fm_at = 2;
static uint8_t wrote[512];
static int nwrote;

static void drive(void) {
    uint8_t cmd;
    if (retrochips_sc499_drive_reset(c)) { pos = 0; cur = -1; }
    if (retrochips_sc499_drive_command(c, &cmd)) cur = cmd;
    if (cur == 0x40) nwrote += retrochips_sc499_drive_get(c, wrote + nwrote, 512 - nwrote);
    if (!retrochips_sc499_drive_wants_response(c)) return;
    if (cur == 0x21) { pos = 0; retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_OK); }
    else if (cur == 0x80) {
        if (pos >= ntape) retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_NOD);
        else if (pos == fm_at) { pos++; retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_FM); }
        else {
            retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_BLOCK);
            retrochips_sc499_drive_put(c, tape[pos++], 512);
        }
    } else if (cur == 0x40) {
        if (nwrote == 512) { memcpy(tape[pos++], wrote, 512); nwrote = 0; }
        retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_BLOCK);
    } else if (cur == 0x60) { pos++; retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_OK); }
    else retrochips_sc499_drive_respond(c, RETROCHIPS_SC499_OK);
    retrochips_sc499_drive_set(c, 1, 0, pos == 0);
}
static void run(int us) { for (int i = 0; i < us; i++) { retrochips_sc499_tick(c, 1); drive(); } }
static uint8_t st(void) { uint8_t v = retrochips_sc499_read(c, 1); drive(); return v; }
static int wait_bit(uint8_t m, uint8_t want) {
    for (int i = 0; i < 4000; i++) { if ((st() & m) == want) return 1; run(2); }
    return 0;
}
/* the PROM's command send (0x394a) and READ STATUS (0x387e) */
static void send(uint8_t cmd) {
    retrochips_sc499_write(c, 0, cmd); retrochips_sc499_write(c, 1, 0x40);
    wait_bit(0x40, 0x00); retrochips_sc499_write(c, 1, 0x00); wait_bit(0x40, 0x40);
}
static uint16_t read_status(void) {
    uint8_t b[6];
    send(0xc0);
    for (int i = 0; i < 6; i++) {
        wait_bit(0x40, 0x00);
        b[i] = retrochips_sc499_read(c, 0);
        retrochips_sc499_write(c, 1, 0x40); run(20); wait_bit(0x40, 0x40);
        retrochips_sc499_write(c, 1, 0x00);
    }
    return (uint16_t)(b[0] << 8 | b[1]);
}
/* one block by DMA, as the 8237 does it, T/C on the last byte */
static int block(int to_mem, uint8_t *buf) {
    int n = 0;
    retrochips_sc499_write(c, 2, 0);
    for (int w = 0; n < 512 && w < 100000; w++) {
        drive();
        if (!retrochips_sc499_drq(c)) { run(1); continue; }
        int ok = to_mem ? retrochips_sc499_dack_read(c, n == 511, &buf[n])
                        : retrochips_sc499_dack_write(c, buf[n], n == 511);
        n += ok;
    }
    return n;
}

int main(void) {
    for (int b = 0; b < 2; b++)
        for (int i = 0; i < 512; i++) tape[b][i] = (uint8_t)(b * 91 + i * 3);
    c = retrochips_sc499_new();
    retrochips_sc499_drive_set(c, 1, 0, 1);

    ck("the drive is reset at power-on", retrochips_sc499_drive_reset(c), 1);
    ck("status during the POC", st(), 0xf0);
    ck("port 2 reads float", retrochips_sc499_read(c, 2), 0xff);
    ck("IRQ not driven", retrochips_sc499_irq_oe(c), 0);
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    uint64_t u0 = retrochips_sc499_us(c);
    run(100000);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) /
                (double)(retrochips_sc499_us(c) - u0);
    ck("exception after the POC", st(), 0x50);

    uint16_t s = read_status();
    ck("status bytes: POR and BOM", s, 0x0089);
    ck("ready", st(), 0x30);

    retrochips_sc499_write(c, 1, 0x20);
    ck("IEN drives IRQ", retrochips_sc499_irq_oe(c), 1);
    ck("IRQ: READY", retrochips_sc499_irq(c), 1);

    send(0x80);
    uint8_t buf[512];
    ck("READY for block 0", wait_bit(0x40, 0x00), 1);
    ck("no DRQ before DMA go", retrochips_sc499_drq(c), 0);
    ck("block 0 moved", block(1, buf), 512);
    ck("block 0 data", memcmp(buf, tape[0], 512), 0);
    ck("DONE", st() & 0x10, 0x10);
    ck("READY for block 1", wait_bit(0x40, 0x00), 1);
    ck("block 1 moved", block(1, buf), 512);
    ck("block 1 data", memcmp(buf, tape[1], 512), 0);
    ck("EXCEPTION at the file mark", wait_bit(0x20, 0x00), 1);
    s = read_status();
    ck("status: file mark", s, 0x8100);

    send(0x21);
    ck("BOT done", wait_bit(0x40, 0x00), 1);
    send(0x40);
    ck("READY to write", wait_bit(0x40, 0x00), 1);
    for (int i = 0; i < 512; i++) buf[i] = (uint8_t)(i ^ 0x5a);
    ck("block written", block(0, buf), 512);
    ck("READY for the next", wait_bit(0x40, 0x00), 1);
    ck("the drive has the block", memcmp(tape[0], buf, 512), 0);
    send(0x60);
    ck("WFM done", wait_bit(0x40, 0x00), 1);

    printf("test_sc499: %.0f ns per microsecond tick (%.1f%% of a core in real time)\n",
           ns, ns / 10.0);
    printf("test_sc499: %d checks, %d failed\n", checks, fails);
    retrochips_sc499_free(c);
    return fails ? 1 : 0;
}
