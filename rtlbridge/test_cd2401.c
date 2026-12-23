/*
 * test_cd2401.c - checks the LIBRARY: that retrochips_cd2401.h's calls
 * reach the verilated CD2401 the way the header says (ticks, accesses
 * that take no time, 16-bit accesses, the request lines and the
 * acknowledge, the byte helpers both ways, the modem pins). The chip's
 * behaviour is tb/tb_cd2401's business. Also measures the cost of a tick.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_cd2401.h"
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
enum { COR1 = 0x10, IER = 0x11, CCR = 0x13, COR3 = 0x16, CMR = 0x1b, RTPRH = 0x24,
       LICR = 0x26, RFOC = 0x30, TFTC = 0x80, GFRCR = 0x81, REOIR = 0x84, TEOIR = 0x85,
       TCOR = 0xc0, TBPR = 0xc3, RCOR = 0xc8, RBPR = 0xcb, MSVR_RTS = 0xde,
       TPILR = 0xe0, RPILR = 0xe1, CAR = 0xee, LIVR = 0x09, DR = 0xf8 };

int main(void) {
    RetrochipsCd2401 *m = retrochips_cd2401_new();
    ck("GFRCR 0 just after reset", retrochips_cd2401_read(m, GFRCR), 0);
    retrochips_cd2401_tick(m, 1100);
    ck("nonzero after the initialisation", retrochips_cd2401_read(m, GFRCR) != 0, 1);
    uint64_t t0 = retrochips_cd2401_ticks(m);
    retrochips_cd2401_write(m, CAR, 2);
    ck("write then read CAR", retrochips_cd2401_read(m, CAR), 2);
    ck("accesses take no CLK time", (unsigned)(retrochips_cd2401_ticks(m) - t0), 0);
    ck("LICR of channel 2", retrochips_cd2401_read(m, LICR), 0x08);
    retrochips_cd2401_write16(m, RTPRH, 0xabcd);
    ck("write16 then read16", retrochips_cd2401_read16(m, RTPRH), 0xabcd);
    ck("the even byte is the high one", retrochips_cd2401_read(m, RTPRH), 0xab);
    ck("no request lines", retrochips_cd2401_irq(m), 0);
    ck("iack with nothing pending: -1", (unsigned)retrochips_cd2401_iack(m, 2), (unsigned)-1);

    /* channel 0: Clk0 (CLK/8), divisor 1: a bit is 16 CLK; 8N1 */
    retrochips_cd2401_write(m, CAR, 0);
    retrochips_cd2401_write(m, CMR, 0x02);
    retrochips_cd2401_write(m, COR1, 0x17);
    retrochips_cd2401_write(m, COR3, 0x02);
    retrochips_cd2401_write(m, TCOR, 0); retrochips_cd2401_write(m, TBPR, 1);
    retrochips_cd2401_write(m, RCOR, 0); retrochips_cd2401_write(m, RBPR, 1);
    retrochips_cd2401_write(m, LIVR, 0x40);
    retrochips_cd2401_write(m, TPILR, 2); retrochips_cd2401_write(m, RPILR, 3);
    retrochips_cd2401_write(m, CCR, 0x2a);            /* InitCh EnTx EnRx */
    /* the generators take the new divisor at their next reload: the old
     * one (x81) has half bits of 65 Clk0 ticks, 520 CLK */
    retrochips_cd2401_tick(m, 600);
    ck("CCR accepted", retrochips_cd2401_read(m, CCR), 0);
    retrochips_cd2401_write(m, IER, 0x01);
    retrochips_cd2401_tick(m, 2);
    ck("transmit request line", retrochips_cd2401_irq(m), RETROCHIPS_CD2401_IRQ_TX);
    ck("iack(2): LIVR | 10", (unsigned)retrochips_cd2401_iack(m, 2), 0x42);
    ck("TFTC in the service", retrochips_cd2401_read(m, TFTC), 16);
    retrochips_cd2401_write(m, DR, 'Z');
    retrochips_cd2401_write(m, IER, 0);
    retrochips_cd2401_write(m, TEOIR, 0);
    uint8_t b = 0;
    ck("nothing sent yet", retrochips_cd2401_tx_get(m, 0, &b), 0);
    retrochips_cd2401_tick(m, 10 * 16 + 20);
    ck("tx_get: a character after ten bit times", retrochips_cd2401_tx_get(m, 0, &b), 1);
    ck("... Z", b, 'Z');

    retrochips_cd2401_write(m, IER, 0x08);
    ck("rx_put queues", retrochips_cd2401_rx_put(m, 0, 'Q'), 1);
    retrochips_cd2401_tick(m, 10 * 16 + 20);
    ck("rx_pending 0 once taken", retrochips_cd2401_rx_pending(m, 0), 0);
    ck("receive request line", retrochips_cd2401_irq(m), RETROCHIPS_CD2401_IRQ_RX);
    ck("iack(3): LIVR | 11", (unsigned)retrochips_cd2401_iack(m, 3), 0x43);
    ck("RFOC 1", retrochips_cd2401_read(m, RFOC), 1);
    ck("RDR Q", retrochips_cd2401_read(m, DR), 'Q');
    retrochips_cd2401_write(m, REOIR, 0);
    retrochips_cd2401_write(m, IER, 0);

    int rts_n, dtr_n;
    retrochips_cd2401_get_modem(m, 0, &rts_n, &dtr_n);
    ck("RTS* high after reset", rts_n, 1);
    retrochips_cd2401_write(m, MSVR_RTS, 1);
    retrochips_cd2401_get_modem(m, 0, &rts_n, &dtr_n);
    ck("MSVR-RTS drives RTS* low", rts_n, 0);
    retrochips_cd2401_set_modem(m, 0, 0, 1, 1);
    retrochips_cd2401_tick(m, 4);
    ck("set_modem: MSVR sees CTS", retrochips_cd2401_read(m, MSVR_RTS) & 0x20, 0x20);
    ck("TxD marks", retrochips_cd2401_txd(m, 0), 1);

    /* cost: idle, then with characters going both ways */
    double c0 = now();
    retrochips_cd2401_tick(m, 2000000);
    double idle = (now() - c0) / 2e6 * 1e9;
    retrochips_cd2401_write(m, IER, 0x09);
    c0 = now();
    for (int i = 0; i < 400; i++) {
        retrochips_cd2401_rx_put(m, 0, (uint8_t)i);
        retrochips_cd2401_tick(m, 5000);
        while (retrochips_cd2401_irq(m)) {
            int v = retrochips_cd2401_iack(m, (retrochips_cd2401_irq(m) & 4) ? 3 : 2);
            if ((v & 3) == 2) {
                retrochips_cd2401_write(m, DR, 'x');
                retrochips_cd2401_write(m, TEOIR, 0);
                retrochips_cd2401_write(m, IER, 0x08);
            } else {
                int n = retrochips_cd2401_read(m, RFOC);
                while (n--) retrochips_cd2401_read(m, DR);
                retrochips_cd2401_write(m, REOIR, 0);
                retrochips_cd2401_write(m, IER, 0x09);
            }
            while (retrochips_cd2401_tx_get(m, 0, &b)) ;
        }
    }
    double busy = (now() - c0) / 2e6 * 1e9;
    printf("cost: %.0f ns per CLK idle, %.0f ns busy\n", idle, busy);
    retrochips_cd2401_free(m);
    printf("test_cd2401: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
