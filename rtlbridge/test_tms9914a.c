/*
 * test_tms9914a.c - checks the LIBRARY: that retrochips_tms9914a.h's calls
 * reach the verilated TMS9914A the way the header says (an access takes no
 * time, peek has no side effect, a tick is one phi cycle, the pins, ACCRQ
 * and the DMA cycles, the cable helpers both ways). The chip's behaviour
 * is tb/tb_tms9914a's business. Expectations are from the TI data manual
 * (Dec 1982): the registers (p.2-2), Data In/Out (p.2-11), DMA (p.2-11),
 * the three-wire handshake (ch.3). Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_tms9914a.h"
#include <stdio.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

enum { I0_BI = 0x20, I0_BO = 0x10, A_LADS = 0x04, B_SRQ = 0x04, B_IFC = 0x02, B_REN = 0x01 };

/* run until the helper talker has sent everything, or give up */
static void drain_put(RetrochipsTms9914a *a) {
    for (int i = 0; i < 2000 && retrochips_tms9914a_put_pending(a); i++)
        retrochips_tms9914a_tick(a, 1);
    retrochips_tms9914a_tick(a, 8);
}

int main(void) {
    RetrochipsTms9914a *a = retrochips_tms9914a_new();
    RetrochipsTms9914aPins p;
    RetrochipsTms9914aLines l = {0};

    /* power-on: held in swrst */
    ck("power-on: Int Status 0 empty", retrochips_tms9914a_peek(a, 0), 0);
    ck("INT not pulled", retrochips_tms9914a_int(a), 0);
    retrochips_tms9914a_get_pins(a, &p);
    ck("nothing asserted, not in charge", (unsigned)(p.out.atn | p.te | p.cic | p.accrq | p.tr), 0);
    ck("registers 4 and 5 are not readable", retrochips_tms9914a_readable(4) |
       retrochips_tms9914a_readable(5), 0);
    ck("register 3 is", retrochips_tms9914a_readable(3), 1);

    /* time: an access takes none, a tick is one phi cycle */
    retrochips_tms9914a_write(a, 3, 0x00);              /* clear swrst */
    retrochips_tms9914a_write(a, 4, 21);                /* address 21 */
    ck("accesses take no time", (unsigned)retrochips_tms9914a_ticks(a), 0);
    retrochips_tms9914a_tick(a, 10);
    ck("tick(10) is 10 phi cycles", (unsigned)retrochips_tms9914a_ticks(a), 10);

    /* an outside controller addresses the part, then sends a byte */
    retrochips_tms9914a_put(a, 0x20 | 21, 1, 0);
    drain_put(a);
    ck("addressed to listen (Address Status LADS)", retrochips_tms9914a_peek(a, 2) & A_LADS, A_LADS);
    retrochips_tms9914a_read(a, 0);                     /* clear MAC etc */
    retrochips_tms9914a_write(a, 0, I0_BI);             /* mask: BI */
    retrochips_tms9914a_put(a, 0x55, 0, 0);
    drain_put(a);
    ck("a byte arrived: BI", retrochips_tms9914a_peek(a, 0) & I0_BI, I0_BI);
    ck("peek has no side effect: BI still there", retrochips_tms9914a_peek(a, 0) & I0_BI, I0_BI);
    ck("INT pulled (BI unmasked)", retrochips_tms9914a_int(a), 1);
    retrochips_tms9914a_get_pins(a, &p);
    ck("ACCRQ asserted by BI", p.accrq, 1);
    ck("Data In", retrochips_tms9914a_read(a, 7), 0x55);
    retrochips_tms9914a_get_pins(a, &p);
    ck("reading Data In reset ACCRQ", p.accrq, 0);
    ck("... and cleared BI: INT released", retrochips_tms9914a_int(a), 0);

    /* DMA read */
    retrochips_tms9914a_put(a, 0x66, 0, 0);
    drain_put(a);
    retrochips_tms9914a_get_pins(a, &p);
    ck("ACCRQ for the next byte", p.accrq, 1);
    ck("a DMA read returns Data In", retrochips_tms9914a_dma_read(a), 0x66);
    retrochips_tms9914a_get_pins(a, &p);
    ck("ACCGR reset ACCRQ", p.accrq, 0);
    retrochips_tms9914a_read(a, 0);

    /* END from EOI */
    retrochips_tms9914a_put(a, 0x77, 0, 1);
    drain_put(a);
    ck("byte with EOI: BI and END", retrochips_tms9914a_read(a, 0) & 0x28, 0x28);
    retrochips_tms9914a_read(a, 7);

    /* the part as a talker, with an outside listener */
    retrochips_tms9914a_write(a, 3, 0x89);              /* lon set ... */
    retrochips_tms9914a_write(a, 3, 0x09);              /* ... and cleared */
    retrochips_tms9914a_write(a, 3, 0x8A);              /* ton */
    retrochips_tms9914a_listen(a, 1);
    retrochips_tms9914a_tick(a, 10);
    retrochips_tms9914a_get_pins(a, &p);
    ck("talker: TE high", p.te, 1);
    ck("talker: a DMA cycle requested for Data Out", p.accrq, 1);
    retrochips_tms9914a_read(a, 0);
    retrochips_tms9914a_write(a, 7, 0x41);
    retrochips_tms9914a_tick(a, 100);
    uint8_t b = 0; int eoi = 9;
    ck("the listener got the byte", retrochips_tms9914a_get(a, &b, &eoi), 1);
    ck("... 0x41", b, 0x41);
    ck("... without EOI", eoi, 0);
    ck("nothing more", retrochips_tms9914a_get(a, &b, &eoi), 0);
    retrochips_tms9914a_write(a, 3, 0x88);              /* feoi */
    retrochips_tms9914a_write(a, 7, 0x42);
    retrochips_tms9914a_tick(a, 100);
    retrochips_tms9914a_get(a, &b, &eoi);
    ck("feoi: 0x42 with EOI", (unsigned)(b | eoi << 8), 0x142);
    retrochips_tms9914a_tick(a, 20);
    retrochips_tms9914a_get_pins(a, &p);
    ck("BO again: ACCRQ", p.accrq, 1);
    retrochips_tms9914a_dma_write(a, 0x43);
    retrochips_tms9914a_get_pins(a, &p);
    ck("a DMA write reset ACCRQ", p.accrq, 0);
    retrochips_tms9914a_tick(a, 100);
    retrochips_tms9914a_get(a, &b, &eoi);
    ck("... and the byte went out", b, 0x43);
    retrochips_tms9914a_listen(a, 0);
    retrochips_tms9914a_write(a, 3, 0x0A);              /* ton off */

    /* the pins the host drives */
    l.srq = 1; l.ifc = 1; l.ren = 1;
    retrochips_tms9914a_set_lines(a, &l);
    retrochips_tms9914a_tick(a, 4);
    ck("SRQ, IFC and REN from the cable show in the Bus Status",
       retrochips_tms9914a_read(a, 3) & (B_SRQ | B_IFC | B_REN), B_SRQ | B_IFC | B_REN);
    l.srq = l.ifc = l.ren = 0;
    retrochips_tms9914a_set_lines(a, &l);
    retrochips_tms9914a_tick(a, 4);
    ck("... and go away", retrochips_tms9914a_read(a, 3) & (B_SRQ | B_IFC | B_REN), 0);

    /* controller pins */
    retrochips_tms9914a_write(a, 3, 0x8F);              /* sic */
    retrochips_tms9914a_tick(a, 6);
    retrochips_tms9914a_get_pins(a, &p);
    ck("sic: IFC asserted, in charge, ATN true", (unsigned)(p.out.ifc | p.cic << 1 | p.out.atn << 2), 7);
    retrochips_tms9914a_write(a, 3, 0x0F);
    retrochips_tms9914a_write(a, 3, 0x80);
    retrochips_tms9914a_write(a, 3, 0x00);

    /* TR and the RESET pin */
    retrochips_tms9914a_write(a, 3, 0x06);              /* fget */
    retrochips_tms9914a_get_pins(a, &p);
    ck("fget: TR high", p.tr, 1);
    retrochips_tms9914a_tick(a, 20);
    retrochips_tms9914a_get_pins(a, &p);
    ck("... a short pulse", p.tr, 0);
    retrochips_tms9914a_write(a, 1, 0x01);
    retrochips_tms9914a_reset(a);
    l.ifc = 1; retrochips_tms9914a_set_lines(a, &l); l.ifc = 0;
    retrochips_tms9914a_tick(a, 4);
    retrochips_tms9914a_set_lines(a, &l);
    ck("RESET: swrst holds Int Status 1 empty", retrochips_tms9914a_peek(a, 1), 0);

    /* cost: idle, then bytes both ways */
    retrochips_tms9914a_write(a, 3, 0x00);
    const uint64_t N = 1000000;
    double c0 = now();
    retrochips_tms9914a_tick(a, N);
    double idle_ns = (now() - c0) / N * 1e9;
    retrochips_tms9914a_write(a, 4, 21);
    retrochips_tms9914a_put(a, 0x20 | 21, 1, 0);
    drain_put(a);
    retrochips_tms9914a_read(a, 0);
    retrochips_tms9914a_write(a, 3, 0x8A);
    retrochips_tms9914a_listen(a, 1);
    c0 = now();
    uint64_t done = 0;
    unsigned got = 0;
    while (done < N) {
        if (retrochips_tms9914a_peek(a, 0) & I0_BO) {
            retrochips_tms9914a_read(a, 0);
            retrochips_tms9914a_write(a, 7, (uint8_t)done);
        }
        while (retrochips_tms9914a_get(a, 0, 0)) got++;
        retrochips_tms9914a_tick(a, 16);
        done += 16;
    }
    double busy_ns = (now() - c0) / N * 1e9;
    ck("bytes flowed during the timing run", got > 1000, 1);
    printf("cost: %.0f ns per phi tick idle, %.0f ns sending bytes\n", idle_ns, busy_ns);

    retrochips_tms9914a_free(a);
    printf("test_tms9914a: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
