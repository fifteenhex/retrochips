/*
 * test_via.c - checks the LIBRARY: that retrochips_via.h's calls reach the
 * verilated 6522 the way the header says (ticks, sampling delay, shift
 * helpers, the two variants). The chip's behaviour is tb/tb_via6522's
 * business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_via.h"
#include <stdio.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

int main(void) {
    RetrochipsVia *v = retrochips_via_new(RETROCHIPS_VIA_6522);
    retrochips_via_write(v, 2, 0x5a);
    ck("write then read DDRB", retrochips_via_read(v, 2), 0x5a);
    ck("peek has no side effect and gives the same", retrochips_via_peek(v, 2), 0x5a);

    uint64_t t0 = retrochips_via_ticks(v);
    retrochips_via_write(v, 6, 10);
    retrochips_via_write(v, 5, 0);
    ck("an access is one tick", (unsigned)(retrochips_via_ticks(v) - t0), 2);
    ck("ticks_to_timer reads the counter (N+1)", retrochips_via_ticks_to_timer(v, 1000), 11);
    retrochips_via_tick(v, 10);
    ck("no flag after N ticks", retrochips_via_peek(v, 13) & 0x40, 0);
    retrochips_via_tick(v, 1);
    ck("IFR6 at N+1 ticks", retrochips_via_peek(v, 13) & 0x40, 0x40);
    retrochips_via_write(v, 14, 0xc0);
    RetrochipsViaPins p;
    retrochips_via_get_pins(v, &p);
    ck("enabled flag pulls /IRQ", p.irq, 1);
    retrochips_via_read(v, 4);
    retrochips_via_get_pins(v, &p);
    ck("reading T1C-L releases /IRQ", p.irq, 0);

    /* shift in under external clock (mode 3), as the ADB transceiver */
    retrochips_via_write(v, 11, 0x0c);
    retrochips_via_read(v, 10);
    t0 = retrochips_via_ticks(v);
    retrochips_via_shift_in(v, 0xa7);
    ck("shift_in takes 16 ticks", (unsigned)(retrochips_via_ticks(v) - t0), 16);
    ck("shift_in lands the byte in SR", retrochips_via_peek(v, 10), 0xa7);
    ck("shift_in sets IFR2", retrochips_via_peek(v, 13) & 4, 4);
    /* shift out (mode 7) */
    retrochips_via_write(v, 11, 0x1c);
    retrochips_via_write(v, 10, 0x3c);
    ck("shift_out returns what was written", retrochips_via_shift_out(v), 0x3c);
    ck("shift_out sets IFR2", retrochips_via_peek(v, 13) & 4, 4);

    /* board pins: settled at once, an edge caught on the next tick */
    retrochips_via_set_pins(v, 0xff, 0xff, 0, 1, 1, 1);
    ck("CA1 edge not flagged before a tick", retrochips_via_peek(v, 13) & 2, 0);
    retrochips_via_tick(v, 1);
    ck("CA1 edge flagged on the first tick", retrochips_via_peek(v, 13) & 2, 2);
    retrochips_via_write(v, 3, 0x00);
    retrochips_via_set_pins(v, 0x5a, 0xff, 0, 1, 1, 1);
    ck("port A read sees a pin set with no tick", retrochips_via_peek(v, 15), 0x5a);
    retrochips_via_free(v);

    RetrochipsVia *v2 = retrochips_via_new(RETROCHIPS_VIA_PORTS_ONLY);
    retrochips_via_write(v2, 6, 0x12);
    ck("ports-only variant has no T1 latch", retrochips_via_read(v2, 6), 0);
    retrochips_via_set_pins(v2, 0xff, 0xff, 1, 0, 1, 1);
    retrochips_via_tick(v2, 1);
    ck("ports-only IFR0 live: CA2 low reads 1", retrochips_via_peek(v2, 13) & 1, 1);
    retrochips_via_set_pins(v2, 0xff, 0xff, 1, 1, 1, 1);
    retrochips_via_tick(v2, 1);
    ck("ports-only IFR0 live: CA2 high reads 0", retrochips_via_peek(v2, 13) & 1, 0);
    ck("ports-only never times out", retrochips_via_ticks_to_timer(v2, 500), 500);
    retrochips_via_free(v2);

    printf("test_via: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
