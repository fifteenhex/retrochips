/*
 * test_ncr53c710.c - checks the LIBRARY: that retrochips_ncr53c710.h's calls
 * reach the verilated 53C710 the way the header says (register addressing
 * and ticks, the memory callbacks and their byte order, the self window,
 * the target's command callback, the raw bus). The chip's behaviour is
 * tb/tb_ncr53c710_scsi_bus's business. Prints the cost per tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ncr53c710.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static unsigned char mem[0x10000];
static int nreads, nwrites, last_wsize;
static unsigned last_addr;
static int big = 1;
static unsigned get(unsigned a, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; i++)
        v |= (unsigned)mem[a + i] << (big ? 8 * (n - 1 - i) : 8 * i);
    return v;
}
static void put(unsigned a, int n, unsigned v) {
    for (int i = 0; i < n; i++)
        mem[a + i] = v >> (big ? 8 * (n - 1 - i) : 8 * i);
}
static int rd(void *o, uint32_t a, int size, uint32_t *v) {
    (void)o;
    if (a + size > sizeof mem) return 1;
    nreads++; last_addr = a;
    *v = get(a, size);
    return 0;
}
static int wr(void *o, uint32_t a, int size, uint32_t v) {
    (void)o;
    if (a + size > sizeof mem) return 1;
    nwrites++; last_addr = a; last_wsize = size;
    put(a, size, v);
    return 0;
}

static unsigned char inq[36] = {0, 0, 2, 2, 31, 0, 0, 0, 'R', 'E', 'T', 'R', 'O', 'C', 'H', 'P'};
static int ncmd, last_op, last_id;
static void cmd(void *o, RetrochipsNcr53c710Cmd *k) {
    (void)o;
    ncmd++; last_op = k->cdb[0]; last_id = k->id;
    if (k->cdb[0] == 0x12) { k->dir = 1; k->len = k->cdb[4]; k->data = inq; }
}

/* SCRIPTS, chapter 5 encodings */
static unsigned asm_at;
static void emit(unsigned w) { put(asm_at, 4, w); asm_at += 4; }

static int run_to_int(RetrochipsNcr53c710 *c, int max) {
    for (int i = 0; i < max; i++) {
        if (retrochips_ncr53c710_peek8(c, 0x21) & 3) return 1;
        retrochips_ncr53c710_tick(c, 1);
    }
    return 0;
}

int main(void) {
    RetrochipsNcr53c710 *c = retrochips_ncr53c710_new(RETROCHIPS_NCR53C710_TARGET);
    retrochips_ncr53c710_set_memory(c, 0, rd, wr);
    retrochips_ncr53c710_set_target(c, 1 << 2, 0, cmd, 0);

    printf("registers\n");
    ck("SCNTL0 after reset", retrochips_ncr53c710_read8(c, 0x00), 0xC0);
    retrochips_ncr53c710_write32(c, 0x34, 0x11223344);
    ck("longword write and read", retrochips_ncr53c710_read32(c, 0x34), 0x11223344);
    ck("a byte by its little-endian address", retrochips_ncr53c710_read8(c, 0x35), 0x33);
    ck("peek gives the same", retrochips_ncr53c710_peek8(c, 0x37), 0x11);
    uint64_t t0 = retrochips_ncr53c710_ticks(c);
    retrochips_ncr53c710_write8(c, 0x36, 0x99);
    retrochips_ncr53c710_read8(c, 0x36);
    ck("an access is one tick", (unsigned)(retrochips_ncr53c710_ticks(c) - t0), 2);

    printf("memory callbacks, big endian\n");
    /* MOVE MEMORY 3, 0x2001, 0x3001; INT 0x77 */
    asm_at = 0x1000;
    emit(0xC0000003); emit(0x2001); emit(0x3001);
    emit(0x98080000); emit(0x77);
    put(0x2000, 4, 0xA0A1A2A3);
    retrochips_ncr53c710_write32(c, 0x2C, 0x1000);
    ck("ran to the INT", run_to_int(c, 2000), 1);
    ck("DSPS: the vector", retrochips_ncr53c710_read32(c, 0x30), 0x77);
    ck("three bytes moved in memory order", get(0x3001, 3), 0xA1A2A3);
    ck("the last write was a word (2 left at an even address)", last_wsize, 2);
    retrochips_ncr53c710_read8(c, 0x0C);

    printf("the self window\n");
    retrochips_ncr53c710_set_self_window(c, 0xF000);
    asm_at = 0x1100;
    emit(0xC0000004); emit(0xF000 + 0x34); emit(0x3100);
    emit(0x98080000); emit(0x78);
    nreads = 0;
    retrochips_ncr53c710_write32(c, 0x2C, 0x1100);
    run_to_int(c, 2000);
    ck("SCRATCH stored through the window", get(0x3100, 4), 0x11993344);
    retrochips_ncr53c710_read8(c, 0x0C);

    printf("the target and its command callback\n");
    retrochips_ncr53c710_write8(c, 0x04, 0x80);           /* SCID 7 */
    retrochips_ncr53c710_write8(c, 0x3B, 0x81);           /* SCLK/1, COM */
    mem[0x4000] = 0x80;
    unsigned char cdb[6] = {0x12, 0, 0, 0, 16, 0};
    memcpy(mem + 0x4010, cdb, 6);
    asm_at = 0x1200;
    emit(0x41040000); emit(0x1300);                       /* SELECT ATN 2 */
    emit(0x0E000001); emit(0x4000);                       /* MOVE 1 MSG_OUT */
    emit(0x0A000006); emit(0x4010);                       /* MOVE 6 CMD */
    emit(0x09000010); emit(0x4100);                       /* MOVE 16 DATA_IN */
    emit(0x0B000001); emit(0x4020);                       /* MOVE 1 STATUS */
    emit(0x0F000001); emit(0x4030);                       /* MOVE 1 MSG_IN */
    emit(0x60000040); emit(0);                            /* CLEAR ACK */
    emit(0x48000000); emit(0);                            /* WAIT DISCONNECT */
    emit(0x98080000); emit(0x79);
    retrochips_ncr53c710_write32(c, 0x2C, 0x1200);
    clock_t s0 = clock();
    uint64_t k0 = retrochips_ncr53c710_ticks(c);
    run_to_int(c, 200000);
    double ns = 1e9 * (double)(clock() - s0) / CLOCKS_PER_SEC /
                (double)(retrochips_ncr53c710_ticks(c) - k0);
    ck("the SCRIPT ran to its INT", retrochips_ncr53c710_read32(c, 0x30), 0x79);
    ck("one command, INQUIRY, at ID 2", ncmd * 0x100 + last_op * 0x10 + last_id, 0x100 + 0x120 + 2);
    ck("the data from the callback in memory", memcmp(mem + 0x4100, inq, 16), 0);
    ck("status GOOD", mem[0x4020], 0);
    ck("bus free (get_lines)", retrochips_ncr53c710_get_lines(c) & 0x180, 0);
    printf("  cost: %.0f ns a tick (TARGET, SCRIPTS and SCSI running)\n", ns);
    retrochips_ncr53c710_free(c);

    printf("the raw bus, little endian\n");
    c = retrochips_ncr53c710_new(RETROCHIPS_NCR53C710_RAW);
    big = 0;
    retrochips_ncr53c710_set_little_endian(c, 1);
    retrochips_ncr53c710_set_memory(c, 0, rd, wr);
    retrochips_ncr53c710_write8(c, 0x01, 0x08);           /* SCNTL1 RST */
    retrochips_ncr53c710_tick(c, 4);
    ck("SCNTL1 RST: the chip pulls RST", retrochips_ncr53c710_get_pulls(c) & 1, 1);
    retrochips_ncr53c710_write8(c, 0x01, 0x00);
    retrochips_ncr53c710_tick(c, 4);
    retrochips_ncr53c710_read8(c, 0x0D);
    retrochips_ncr53c710_set_bus(c, (1u << 6) | (0x5Au << 10));   /* ATN, data 5A */
    retrochips_ncr53c710_tick(c, 4);
    ck("SBCL shows ATN from the cable", retrochips_ncr53c710_read8(c, 0x0B), 0x08);
    ck("SBDL shows the data", retrochips_ncr53c710_read8(c, 0x0A), 0x5A);
    retrochips_ncr53c710_set_bus(c, 0);
    put(0x5000, 4, 0x98080000); put(0x5004, 4, 0x7A);
    retrochips_ncr53c710_write32(c, 0x2C, 0x5000);
    clock_t s1 = clock();
    uint64_t k1 = retrochips_ncr53c710_ticks(c);
    run_to_int(c, 2000);
    retrochips_ncr53c710_tick(c, 100000);
    double ns2 = 1e9 * (double)(clock() - s1) / CLOCKS_PER_SEC /
                 (double)(retrochips_ncr53c710_ticks(c) - k1);
    ck("little endian: the INT fetched", retrochips_ncr53c710_read32(c, 0x30), 0x7A);
    ck("IRQ/ masked by default (DIEN 00)", retrochips_ncr53c710_irq(c), 0);
    retrochips_ncr53c710_write8(c, 0x39, 0x04);
    retrochips_ncr53c710_write32(c, 0x2C, 0x5000);
    run_to_int(c, 2000);
    retrochips_ncr53c710_tick(c, 2);
    ck("IRQ/ with DIEN SIR", retrochips_ncr53c710_irq(c), 1);
    printf("  cost: %.0f ns a tick (RAW, idle)\n", ns2);
    retrochips_ncr53c710_free(c);

    printf("test_ncr53c710: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
