/*
 * test_mc68901.c - checks the LIBRARY: that retrochips_mc68901.h's calls
 * reach the verilated MC68901 the way the header says (ticks, accesses
 * that take no time, peek without side effects, the /DS capture a read
 * makes, the acknowledge, pins, serial clocks from a timer output, the
 * serial helpers both ways). The chip's behaviour is tb/tb_mc68901's
 * business. Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mc68901.h"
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

enum { GPIP, AER, DDR, IERA, IERB, IPRA, IPRB, ISRA, ISRB, IMRA, IMRB, VR,
       TACR, TBCR, TCDCR, TADR, TBDR, TCDR, TDDR, SCR, UCR, RSR, TSR, UDR };

int main(void) {
    RetrochipsMc68901 *m = retrochips_mc68901_new();
    RetrochipsMc68901Pins p;

    retrochips_mc68901_write(m, AER, 0x5a);
    ck("write then read AER", retrochips_mc68901_read(m, AER), 0x5a);
    uint64_t t0 = retrochips_mc68901_ticks(m);
    retrochips_mc68901_read(m, RSR);
    retrochips_mc68901_write(m, AER, 0);
    ck("an access takes no XTAL time", (unsigned)(retrochips_mc68901_ticks(m) - t0), 0);
    retrochips_mc68901_tick(m, 100);
    ck("tick(100) is 100 XTAL cycles", (unsigned)(retrochips_mc68901_ticks(m) - t0), 100);

    /* timers count ticks; read() captures the counter first, peek() not */
    retrochips_mc68901_write(m, TADR, 100);
    retrochips_mc68901_write(m, TACR, 0x01);          /* divide by 4 */
    retrochips_mc68901_tick(m, 40);
    ck("peek returns the capture of the last access", retrochips_mc68901_peek(m, TADR), 100);
    ck("read returns the counter as it stands", retrochips_mc68901_read(m, TADR), 90);
    retrochips_mc68901_write(m, TACR, 0);

    /* GPIP: settled at once; an interrupt and its acknowledge */
    retrochips_mc68901_write(m, VR, 0x40);
    retrochips_mc68901_write(m, AER, 0x01);
    retrochips_mc68901_write(m, IERB, 0x01);
    retrochips_mc68901_write(m, IMRB, 0x01);
    ck("no interrupt yet", retrochips_mc68901_irq(m), 0);
    ck("iack with nothing pending is -1 (IEO)", (unsigned)retrochips_mc68901_iack(m), (unsigned)-1);
    retrochips_mc68901_set_gpip(m, 0x01);
    ck("set_gpip: the edge is seen with no tick", retrochips_mc68901_irq(m), 1);
    ck("GPIP reads the level", retrochips_mc68901_peek(m, GPIP), 0x01);
    ck("iack returns the vector", (unsigned)retrochips_mc68901_iack(m), 0x40);
    ck("and clears the request", retrochips_mc68901_irq(m), 0);
    retrochips_mc68901_write(m, DDR, 0xf0);
    retrochips_mc68901_write(m, GPIP, 0xa0);
    retrochips_mc68901_get_pins(m, &p);
    ck("get_pins: GPIP outputs", (unsigned)(p.gpip_out & p.gpip_oe), 0xa0);
    retrochips_mc68901_write(m, DDR, 0);

    /* TAI: event count, sampled at the timer clock */
    retrochips_mc68901_write(m, TADR, 5);
    retrochips_mc68901_write(m, TACR, 0x08);
    retrochips_mc68901_write(m, AER, 0x10);
    for (int i = 0; i < 2; i++) {
        retrochips_mc68901_set_tai(m, 1); retrochips_mc68901_tick(m, 4);
        retrochips_mc68901_set_tai(m, 0); retrochips_mc68901_tick(m, 4);
    }
    ck("set_tai: two events counted", retrochips_mc68901_read(m, TADR), 3);
    retrochips_mc68901_write(m, TACR, 0);

    /* serial: TC and RC from TDO, as on an Atari; 8N1 divide by 16 */
    retrochips_mc68901_set_serial_clocks(m, RETROCHIPS_MC68901_CLK_TDO, RETROCHIPS_MC68901_CLK_TDO);
    retrochips_mc68901_write(m, TDDR, 1);
    retrochips_mc68901_write(m, TCDCR, 0x01);        /* timer D divide by 4 */
    retrochips_mc68901_write(m, UCR, 0x88);
    retrochips_mc68901_write(m, RSR, 0x01);
    retrochips_mc68901_write(m, TSR, 0x05);          /* H, TE */
    retrochips_mc68901_get_pins(m, &p);
    ck("SO driven high after TE with H", (unsigned)(p.so && p.so_oe), 1);
    const char *msg = "MFP";
    for (const char *c = msg; *c; c++) retrochips_mc68901_write(m, UDR, (uint8_t)*c),
        retrochips_mc68901_tick(m, 8 * 16 * 11);     /* a character: 8 XTAL per TC */
    retrochips_mc68901_tick(m, 8 * 16 * 12);
    {
        uint8_t b; unsigned fl; int n = 0, ok = 1;
        while (retrochips_mc68901_so_get(m, &b, &fl)) {
            if (n < 3 && (b != (uint8_t)msg[n] || fl)) ok = 0;
            n++;
        }
        ck("so_get collects the bytes written to UDR", (unsigned)(ok && n == 3), 1);
    }
    retrochips_mc68901_si_put(m, 0x5a);
    ck("si_pending counts the queued byte", retrochips_mc68901_si_pending(m), 1);
    retrochips_mc68901_tick(m, 8 * 16 * 12);
    ck("si_put: the byte reaches the receive buffer", retrochips_mc68901_peek(m, RSR) & 0x80, 0x80);
    ck("and reads back from UDR", retrochips_mc68901_read(m, UDR), 0x5a);
    ck("the queue drained", retrochips_mc68901_si_pending(m), 0);
    retrochips_mc68901_si_break(m, 2);
    retrochips_mc68901_tick(m, 8 * 16 * 30);
    ck("si_break: the receiver sees a break", retrochips_mc68901_read(m, RSR) & 0x08, 0x08);

    /* reset: the RESET pin's behaviour */
    retrochips_mc68901_reset(m);
    ck("reset clears VR", retrochips_mc68901_peek(m, VR), 0);
    ck("and keeps timer D's counter (data 01)", retrochips_mc68901_read(m, TDDR), 1);

    /* cost: idle, then with the USART busy both ways */
    {
        RetrochipsMc68901 *c = retrochips_mc68901_new();
        const uint64_t N = 2000000;
        double a = now();
        retrochips_mc68901_tick(c, N);
        double idle_ns = (now() - a) * 1e9 / N;
        retrochips_mc68901_set_serial_clocks(c, RETROCHIPS_MC68901_CLK_TDO, RETROCHIPS_MC68901_CLK_TDO);
        retrochips_mc68901_write(c, TDDR, 1);
        retrochips_mc68901_write(c, TCDCR, 0x01);
        retrochips_mc68901_write(c, UCR, 0x88);
        retrochips_mc68901_write(c, RSR, 0x01);
        retrochips_mc68901_write(c, TSR, 0x05);
        retrochips_mc68901_write(c, TACR, 0x01);
        a = now();
        for (uint64_t i = 0; i < N; i += 1000) {
            if (retrochips_mc68901_peek(c, TSR) & 0x80) retrochips_mc68901_write(c, UDR, 0x55);
            if (retrochips_mc68901_si_pending(c) < 2) retrochips_mc68901_si_put(c, 0xaa);
            if (retrochips_mc68901_peek(c, RSR) & 0x80) retrochips_mc68901_read(c, UDR);
            uint8_t b; unsigned fl;
            while (retrochips_mc68901_so_get(c, &b, &fl)) {}
            retrochips_mc68901_tick(c, 1000);
        }
        double busy_ns = (now() - a) * 1e9 / N;
        printf("  cost: %.0f ns per XTAL cycle idle, %.0f ns with the USART busy both ways\n",
               idle_ns, busy_ns);
        retrochips_mc68901_free(c);
    }

    retrochips_mc68901_free(m);
    printf("test_mc68901: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
