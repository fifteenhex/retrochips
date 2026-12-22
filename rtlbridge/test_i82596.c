/*
 * test_i82596.c - checks the LIBRARY: that retrochips_i82596.h's calls
 * reach the verilated 82596 the way the header says -- PORT and CA, CLK
 * ticks, memory through the host's callbacks in address order for both
 * LE/BE settings, a transmitted frame at tx_frame(), a queued frame on
 * RxD, the interrupt. The chip's behaviour is tb/tb_i82596's business.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_i82596.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static int fails, checks;
static void ck(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

static uint8_t ram[1 << 20];
static int be;                         /* memory as a big endian CPU sees it */
static int n_rd, n_wr;
static uint8_t txf[2048];
static int txlen = -1, txok;

static int rd(void *op, uint32_t a, uint8_t *b, int n) {
    (void)op; n_rd++;
    if (a + n > sizeof ram) return 1;
    memcpy(b, ram + a, n);
    return 0;
}
static int wr(void *op, uint32_t a, const uint8_t *b, int n) {
    (void)op; n_wr++;
    if (a + n > sizeof ram) return 1;
    memcpy(ram + a, b, n);
    return 0;
}
static void tx(void *op, const uint8_t *f, int len, int ok) {
    (void)op;
    memcpy(txf, f, len); txlen = len; txok = ok;
}
static const RetrochipsI82596Host host = { rd, wr, tx };

static void w16(uint32_t a, uint16_t v) {
    if (be) { ram[a] = v >> 8; ram[a + 1] = v; } else { ram[a] = v; ram[a + 1] = v >> 8; }
}
static uint16_t r16(uint32_t a) { return be ? ram[a] << 8 | ram[a + 1] : ram[a] | ram[a + 1] << 8; }
static void w32(uint32_t a, uint32_t v) { w16(a, v); w16(a + 2, v >> 16); }   /* two words */

enum { SCP = 0x1000, ISCP = 0x1100, SCB = 0x1200, CBL = 0x2000, RFA = 0x3000 };

static int wait(RetrochipsI82596 *c, int (*f)(RetrochipsI82596 *), int max) {
    for (int i = 0; i < max; i++) { if (f(c)) return 1; retrochips_i82596_tick(c, 1); }
    return f(c);
}
static int busy_clear(RetrochipsI82596 *c) { (void)c; return r16(ISCP) == 0; }
static int cmd_clear(RetrochipsI82596 *c) { (void)c; return r16(SCB + 2) == 0; }
static int cu_idle(RetrochipsI82596 *c) { return retrochips_i82596_cus(c) == 0; }
static int got_tx(RetrochipsI82596 *c) { (void)c; return txlen >= 0; }
static int rfd_done(RetrochipsI82596 *c) { (void)c; return r16(RFA) & 0x8000; }

static void scb(RetrochipsI82596 *c, uint16_t cmd) {
    w16(SCB + 2, cmd);
    retrochips_i82596_ca(c);
    wait(c, cmd_clear, 100000);
    retrochips_i82596_tick(c, 20);     /* the status write is acknowledged */
}

static void session(int big) {
    be = big;
    memset(ram, 0, sizeof ram);
    printf("%s endian\n", big ? "big" : "little");
    RetrochipsI82596 *c = retrochips_i82596_new(big);
    retrochips_i82596_set_host(c, &host, NULL);
    w16(SCP + 2, big ? 0x54 : 0x44);           /* SYSBUS: linear (fig. 15) */
    w32(SCP + 8, ISCP);
    w16(ISCP, 1);
    w32(ISCP + 4, SCB);
    n_rd = n_wr = 0;
    retrochips_i82596_port(c, SCP | 2);
    retrochips_i82596_ca(c);
    ck("PORT + CA: BUSY cleared", wait(c, busy_clear, 100000), 1);
    wait(c, retrochips_i82596_irq, 1000);
    ck("... through the read and write callbacks", n_rd > 0 && n_wr > 0, 1);
    ck("... SCB status CX CNA", r16(SCB), 0xA000);
    ck("... irq", retrochips_i82596_irq(c), 1);
    ck("... INT pin active high", retrochips_i82596_int_pin(c), 1);
    scb(c, 0xA000);
    ck("ACK: irq released", retrochips_i82596_irq(c), 0);

    /* Configure (no source insertion), IA Setup, Transmit (fig. 25, 22, 30) */
    static const uint8_t cfg[14] = {0x0E, 0xC8, 0x40, 0x2E, 0x00, 0x60, 0x00, 0xF2,
                                    0x00, 0x00, 0x40, 0xFF, 0x00, 0x3F};
    static const uint8_t ia[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
    w16(CBL, 0); w16(CBL + 2, 2); w32(CBL + 4, CBL + 0x40);
    memcpy(ram + CBL + 8, cfg, 14);
    w16(CBL + 0x40, 0); w16(CBL + 0x42, 1); w32(CBL + 0x44, CBL + 0x80);
    memcpy(ram + CBL + 0x48, ia, 6);
    uint8_t f[64];
    for (int i = 0; i < 64; i++) f[i] = (uint8_t)(i * 13 + 1);
    memcpy(f, "\xff\xff\xff\xff\xff\xff", 6);
    w16(CBL + 0x80, 0); w16(CBL + 0x82, 0x8004); w32(CBL + 0x84, 0xffffffff);
    w32(CBL + 0x88, 0xffffffff);
    w16(CBL + 0x8c, 0x8000 | 64);
    memcpy(ram + CBL + 0x90, f, 64);
    w32(SCB + 4, CBL);
    txlen = -1;
    clock_t t0 = clock();
    uint64_t k0 = retrochips_i82596_clks(c);
    scb(c, 0x0100);
    wait(c, got_tx, 200000);
    wait(c, cu_idle, 200000);
    double ns = (double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / (double)(retrochips_i82596_clks(c) - k0);
    ck("transmit: tx_frame called", txlen, 64);
    ck("... the bytes", memcmp(txf, f, 64) == 0, 1);
    ck("... with a good FCS", txok, 1);
    ck("... command status C OK", r16(CBL + 0x80), 0xA000);
    printf("  cost while transmitting: %.0f ns per CLK\n", ns);

    scb(c, 0xF000);                    /* acknowledge everything */
    ck("ACK: irq released again", retrochips_i82596_irq(c), 0);

    /* receive: RU Start, one simplified RFD (fig. 42) */
    w16(RFA, 0); w16(RFA + 2, 0x8000); w32(RFA + 4, RFA); w32(RFA + 8, 0xffffffff);
    w16(RFA + 12, 0); w16(RFA + 14, 1600);
    w32(SCB + 8, RFA);
    scb(c, 0x0010);
    ck("RU Start: ready", retrochips_i82596_rus(c), 4);
    uint8_t g[60];
    memcpy(g, ia, 6);
    for (int i = 6; i < 60; i++) g[i] = (uint8_t)(i * 7);
    ck("receive queued", retrochips_i82596_receive(c, g, 60), 1);
    ck("... a frame stored", wait(c, rfd_done, 200000), 1);
    wait(c, retrochips_i82596_irq, 1000);
    ck("... RFD C OK", r16(RFA), 0xA000);
    ck("... count EOF F 60", r16(RFA + 12), 0xC000 | 60);
    ck("... the bytes", memcmp(ram + RFA + 16, g, 60) == 0, 1);
    ck("... FR, irq", retrochips_i82596_irq(c) && (r16(SCB) & 0x4000), 1);
    ck("... nothing left queued", retrochips_i82596_rx_pending(c), 0);

    t0 = clock();
    k0 = retrochips_i82596_clks(c);
    retrochips_i82596_tick(c, 200000);
    ns = (double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / (double)(retrochips_i82596_clks(c) - k0);
    printf("  cost idle: %.0f ns per CLK\n", ns);
    retrochips_i82596_free(c);
}

int main(void) {
    session(0);
    session(1);
    printf("test_i82596: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
