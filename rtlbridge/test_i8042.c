/*
 * test_i8042.c - checks the LIBRARY: that retrochips_i8042.h's calls
 * reach the verilated 8042 the way the header says (host accesses that
 * do not tick, commands answered on ticks, the two device pipes, the
 * pins, attach and reset). The chip's behaviour is tb/tb_i8042's
 * business. Prints the cost per tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i8042.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

/* tick until OBF, at most lim ticks; returns the byte or -1 */
static int next(RetrochipsI8042 *k, int lim) {
    for (int i = 0; i < lim; i++) {
        if (retrochips_i8042_peek(k, 1) & 1) return retrochips_i8042_read(k, 0);
        retrochips_i8042_tick(k, 1);
    }
    return -1;
}

int main(void) {
    RetrochipsI8042 *k = retrochips_i8042_new();
    RetrochipsI8042Pins p;

    uint64_t t0 = retrochips_i8042_ticks(k);
    retrochips_i8042_write(k, 1, 0xaa);
    ck("a write does not tick", (unsigned)(retrochips_i8042_ticks(k) - t0), 0);
    ck("IBF straight after the write", retrochips_i8042_peek(k, 1) & 2, 2);
    ck("AA answered on ticks with 55", (unsigned)next(k, 20), 0x55);
    ck("peek of 64h has no side effect", retrochips_i8042_peek(k, 1) & 1, 0);

    /* command byte: IRQ1 and IRQ12 on, no translation */
    retrochips_i8042_write(k, 1, 0x60);
    retrochips_i8042_tick(k, 4);
    retrochips_i8042_write(k, 0, 0x03);
    retrochips_i8042_tick(k, 4);

    /* keyboard pipe */
    uint8_t sc[] = {0x1c, 0xf0, 0x1c};
    ck("dev_send queues", retrochips_i8042_dev_send(k, RETROCHIPS_I8042_KBD, sc, 3), 3);
    ck("dev_pending counts them", retrochips_i8042_dev_pending(k, RETROCHIPS_I8042_KBD), 3);
    int first = -1;
    for (int i = 0; i < 3000 && first < 0; i++) {
        retrochips_i8042_tick(k, 1);
        retrochips_i8042_get_pins(k, &p);
        if (p.irq1) first = retrochips_i8042_read(k, 0);
    }
    ck("keyboard byte raises IRQ1 and reads back", (unsigned)first, 0x1c);
    ck("second byte", (unsigned)next(k, 3000), 0xf0);
    ck("third byte", (unsigned)next(k, 3000), 0x1c);
    retrochips_i8042_tick(k, 100);   /* the last stop bit leaves the wire */
    ck("queue empty after", retrochips_i8042_dev_pending(k, RETROCHIPS_I8042_KBD), 0);

    /* host to keyboard, and the host's answer back */
    retrochips_i8042_write(k, 0, 0xed);
    uint8_t got[4];
    int n = 0;
    for (int i = 0; i < 3000 && n == 0; i++) {
        retrochips_i8042_tick(k, 1);
        n = retrochips_i8042_dev_recv(k, RETROCHIPS_I8042_KBD, got, 4);
    }
    ck("dev_recv gets the byte written to 60h", n == 1 ? got[0] : 0x100, 0xed);
    uint8_t ack = 0xfa;
    retrochips_i8042_dev_send(k, RETROCHIPS_I8042_KBD, &ack, 1);
    ck("the host's answer arrives", (unsigned)next(k, 3000), 0xfa);

    /* mouse pipe: D4 out, packet in, IRQ12 */
    retrochips_i8042_write(k, 1, 0xd4);
    retrochips_i8042_tick(k, 4);
    retrochips_i8042_write(k, 0, 0xf4);
    n = 0;
    for (int i = 0; i < 3000 && n == 0; i++) {
        retrochips_i8042_tick(k, 1);
        n = retrochips_i8042_dev_recv(k, RETROCHIPS_I8042_AUX, got, 4);
    }
    ck("D4: the mouse gets the byte", n == 1 ? got[0] : 0x100, 0xf4);
    retrochips_i8042_dev_send(k, RETROCHIPS_I8042_AUX, &ack, 1);
    int irq12 = 0;
    for (int i = 0; i < 3000 && !irq12; i++) {
        retrochips_i8042_tick(k, 1);
        retrochips_i8042_get_pins(k, &p);
        irq12 = p.irq12;
    }
    ck("mouse answer raises IRQ12", irq12, 1);
    ck("  with status bit 5", retrochips_i8042_peek(k, 1) & 0x20, 0x20);
    ck("  and reads back", retrochips_i8042_read(k, 0), 0xfa);

    /* pins: D1 to gate A20 off, FE to pulse reset */
    retrochips_i8042_write(k, 1, 0xd1);
    retrochips_i8042_tick(k, 4);
    retrochips_i8042_write(k, 0, 0xdd);
    retrochips_i8042_tick(k, 4);
    retrochips_i8042_get_pins(k, &p);
    ck("D1 DD: a20 pin 0", p.a20, 0);
    retrochips_i8042_write(k, 1, 0xfe);
    int seen = 0;
    for (int i = 0; i < 20; i++) {
        retrochips_i8042_tick(k, 1);
        retrochips_i8042_get_pins(k, &p);
        seen |= p.reset;
    }
    ck("FE: reset pin pulses", seen, 1);
    ck("  and ends", p.reset, 0);

    /* straps reach C0 */
    retrochips_i8042_set_straps(k, 0x7c);
    retrochips_i8042_tick(k, 4);
    retrochips_i8042_write(k, 1, 0xc0);
    ck("set_straps: C0 bits 7..2", (unsigned)next(k, 20) & 0xfc, 0x7c);
    retrochips_i8042_set_straps(k, 0xfc);

    /* no device: a send times out (FE after 15 ms = 12000 ticks) */
    retrochips_i8042_dev_attach(k, RETROCHIPS_I8042_KBD, 0);
    retrochips_i8042_write(k, 0, 0xff);
    ck("detached keyboard: FE", (unsigned)next(k, 14000), 0xfe);
    retrochips_i8042_dev_attach(k, RETROCHIPS_I8042_KBD, 1);

    /* reset clears the controller and the pipes */
    retrochips_i8042_dev_send(k, RETROCHIPS_I8042_AUX, sc, 3);
    retrochips_i8042_reset(k);
    ck("reset empties the device queues", retrochips_i8042_dev_pending(k, RETROCHIPS_I8042_AUX), 0);
    retrochips_i8042_get_pins(k, &p);
    ck("reset: A20 on again", p.a20, 1);

    /* cost: a byte in flight the whole time */
    struct timespec a, b;
    const int N = 400000;
    uint8_t x = 0x55;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < N; i += 1000) {
        if (!retrochips_i8042_dev_pending(k, RETROCHIPS_I8042_KBD))
            retrochips_i8042_dev_send(k, RETROCHIPS_I8042_KBD, &x, 1);
        if (retrochips_i8042_peek(k, 1) & 1) retrochips_i8042_read(k, 0);
        retrochips_i8042_tick(k, 1000);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = ((b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec)) / N;
    printf("cost: %.0f ns per tick (%.0f%% of a core at 800k ticks/s, a 12 MHz crystal)\n",
           ns, ns * 800000 / 1e7);

    retrochips_i8042_free(k);
    printf("test_i8042: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
