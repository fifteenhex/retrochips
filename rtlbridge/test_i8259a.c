/*
 * test_i8259a.c - checks the LIBRARY: that retrochips_i8259a.h's calls
 * reach the verilated 8259A the way the header says (a write is an
 * ICW/OCW, read selects as OCW3 says, set_ir passes the synchronisers,
 * ack runs a whole sequence in either mode, the pair's slave answers
 * through CAS). The chip's behaviour is tb/tb_i8259a's business. Also
 * measures the cost of the calls.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8259a.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, int got, int want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, (unsigned)got, (unsigned)want); fails++; }
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(void) {
    /* a single chip, 8086 mode */
    RetrochipsI8259a *p = retrochips_i8259a_new();
    retrochips_i8259a_write(p, 0, 0, 0x13);     /* ICW1: edge, single, IC4 */
    retrochips_i8259a_write(p, 0, 1, 0x40);     /* ICW2: vectors 0x40.. */
    retrochips_i8259a_write(p, 0, 1, 0x01);     /* ICW4: 8086 */
    retrochips_i8259a_write(p, 0, 1, 0xf0);     /* OCW1 */
    ck("single: OCW1 reads back at A0 = 1", retrochips_i8259a_read(p, 0, 1), 0xf0);
    ck("single: no INT", retrochips_i8259a_int_pin(p), 0);
    retrochips_i8259a_set_ir(p, 2, 1);
    ck("set_ir(2): INT", retrochips_i8259a_int_pin(p), 1);
    ck("IRR at A0 = 0", retrochips_i8259a_read(p, 0, 0), 0x04);
    ck("ack: 8086 vector 0x42", retrochips_i8259a_ack(p), 0x42);
    retrochips_i8259a_write(p, 0, 0, 0x0b);     /* OCW3: read ISR */
    ck("ISR after ack", retrochips_i8259a_read(p, 0, 0), 0x04);
    retrochips_i8259a_write(p, 0, 0, 0x20);     /* EOI */
    ck("ISR after EOI", retrochips_i8259a_read(p, 0, 0), 0x00);
    retrochips_i8259a_set_ir(p, 2, 0);
    retrochips_i8259a_set_ir(p, 5, 1);
    retrochips_i8259a_set_ir(p, 5, 0);
    ck("a request gone before ack: default IR7", retrochips_i8259a_ack(p), 0x47);
    retrochips_i8259a_set_ir(p, 1, 1);
    retrochips_i8259a_write(p, 0, 0, 0x0c);     /* poll */
    ck("poll through read()", retrochips_i8259a_read(p, 0, 0), 0x81);
    retrochips_i8259a_write(p, 0, 0, 0x20);
    retrochips_i8259a_set_ir(p, 1, 0);

    /* MCS-80 mode: ack returns the CALL address */
    retrochips_i8259a_write(p, 0, 0, 0x96);     /* A7..A5 = 100, interval 4, single */
    retrochips_i8259a_write(p, 0, 1, 0x12);
    retrochips_i8259a_set_ir(p, 3, 1);
    ck("ack, MCS-80: 0x12 << 8 | 100 011 00", retrochips_i8259a_ack(p), 0x128c);
    retrochips_i8259a_write(p, 0, 0, 0x20);
    retrochips_i8259a_set_ir(p, 3, 0);
    retrochips_i8259a_set_ir(p, 6, 1);
    ck("inta(): CALL on the first pulse", retrochips_i8259a_inta(p), 0xcd);
    ck("inta(): low address", retrochips_i8259a_inta(p), 0x98);
    ck("inta(): high address", retrochips_i8259a_inta(p), 0x12);

    /* cost */
    retrochips_i8259a_write(p, 0, 0, 0x13);
    retrochips_i8259a_write(p, 0, 1, 0x40);
    retrochips_i8259a_write(p, 0, 1, 0x03);     /* 8086, AEOI */
    double t0 = now();
    int n = 20000;
    for (int i = 0; i < n; i++) {
        retrochips_i8259a_set_ir(p, 4, 1);
        retrochips_i8259a_ack(p);
        retrochips_i8259a_set_ir(p, 4, 0);
    }
    double t1 = now();
    for (int i = 0; i < n; i++) retrochips_i8259a_read(p, 0, 1);
    double t2 = now();
    printf("  cost: set_ir+ack+set_ir %.2f us, read %.3f us (CPU time, single chip)\n",
           (t1 - t0) / n * 1e6, (t2 - t1) / n * 1e6);
    retrochips_i8259a_free(p);

    /* a pair, slave on IR2 (the PC/AT wiring) */
    p = retrochips_i8259a_new_pair(2);
    retrochips_i8259a_write(p, 0, 0, 0x11);     /* master: cascade, IC4 */
    retrochips_i8259a_write(p, 0, 1, 0x08);
    retrochips_i8259a_write(p, 0, 1, 0x04);     /* IR2 has a slave */
    retrochips_i8259a_write(p, 0, 1, 0x01);
    retrochips_i8259a_write(p, 1, 0, 0x11);     /* slave */
    retrochips_i8259a_write(p, 1, 1, 0x70);
    retrochips_i8259a_write(p, 1, 1, 0x02);     /* ID 2 */
    retrochips_i8259a_write(p, 1, 1, 0x01);
    retrochips_i8259a_set_ir(p, 2, 1);
    ck("pair: set_ir on the slave's master input is ignored", retrochips_i8259a_int_pin(p), 0);
    retrochips_i8259a_set_ir(p, 8 + 1, 1);      /* slave IR1 = IRQ9 */
    ck("pair: slave IR1 reaches the master's INT", retrochips_i8259a_int_pin(p), 1);
    ck("pair: ack gives the slave's vector", retrochips_i8259a_ack(p), 0x71);
    retrochips_i8259a_write(p, 0, 0, 0x0b);
    retrochips_i8259a_write(p, 1, 0, 0x0b);
    ck("pair: master ISR IR2", retrochips_i8259a_read(p, 0, 0), 0x04);
    ck("pair: slave ISR IR1", retrochips_i8259a_read(p, 1, 0), 0x02);
    retrochips_i8259a_write(p, 1, 0, 0x20);
    retrochips_i8259a_write(p, 0, 0, 0x20);
    retrochips_i8259a_set_ir(p, 0, 1);
    ck("pair: a master input gives the master's vector", retrochips_i8259a_ack(p), 0x08);
    retrochips_i8259a_reset(p);
    ck("reset: master IMR clear", retrochips_i8259a_read(p, 0, 1), 0x00);
    retrochips_i8259a_free(p);

    printf("test_i8259a: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
