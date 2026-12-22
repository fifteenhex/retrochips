/*
 * retrochips_mc68901.h - the retrochips MC68901 MFP (rtl/mc68901/), verilated,
 * as a C object an emulator can drive.
 *
 * ONE TICK IS ONE XTAL CYCLE. The model has no clock of its own: the host
 * says how many cycles of the timer clock (2.4576 MHz on an Atari ST, TT
 * and Falcon) have passed and calls retrochips_mc68901_tick(). The four
 * timers count them; the USART runs on its TC and RC pins, which the host
 * either drives or wires to a timer output (set_serial_clocks), as the
 * Atari machines wire TDO to both.
 *
 * A REGISTER ACCESS IS NOT A TICK. The bus is asynchronous to XTAL, so
 * read and write take no XTAL time; the access is complete when the call
 * returns, side effects included (a read of UDR clears BF, of RSR clears
 * OE, of TSR clears UE). `addr` is the register number RS5..RS1, 0..23
 * (GPIP = 0 .. UDR = 23); on an Atari the register at $FFFA01 + 2n is n.
 * peek() returns the same value with no side effect.
 *
 * TIMER DATA READS. The part returns the counter "captured on the last
 * low-to-high transition of the DS pin". /DS is a 68000's lower data
 * strobe, which rises at the end of every word the CPU fetches, so in a
 * running machine the capture is a fetch old; read() therefore makes a
 * /DS edge just before it reads, and returns the counter as it stands.
 * A write ends with one, as on the bus. peek() makes none, and returns
 * the capture of the last access.
 *
 * INTERRUPTS. irq() is the /IRQ pin (1 = asserted). iack() is an
 * interrupt acknowledge cycle with IEI low: it returns the vector the MFP
 * passes (clearing that channel's pending bit, and setting its in-service
 * bit in software end-of-interrupt mode), or -1 when the MFP has nothing
 * to acknowledge and would assert IEO instead, so the host passes the
 * acknowledge down its daisy chain (the TT's second MFP).
 *
 * PINS. The GPIP inputs, TAI, TBI, SI and the clock pins are levels; a
 * change is let through the chip's synchronisers before the call returns,
 * without advancing XTAL. TAI and TBI are then sampled at the timer
 * clock, as the part does. get_pins() reads the outputs back; /IRQ is
 * open drain (reported as `irq`, 1 = pulling low).
 *
 * THE SERIAL HELPERS put bytes on SI and collect them from SO, at the
 * rate and asynchronous format the guest has programmed (UCR, seen as
 * the guest writes it through this object), so a host can connect a
 * chardev without timing bits itself:
 *   si_put() queues a byte; the shim drives start, data LSB first,
 *     parity and stop bits on SI, one bit per 16 (or 1) receiver clocks.
 *   so_get() returns the next character the shim saw on SO, sampled
 *     mid-bit on TC's rising edges, with FE/PE/BREAK flags.
 * The synchronous format is not covered by the helpers.
 *
 * COST, measured by test_mc68901 (CPU time, -O2, on the development VM
 * while a dozen other jobs shared its 12 cores, so an upper figure; three
 * runs): 185 to 200 ns per XTAL cycle idle, 230 to 310 ns with characters
 * going both ways. A 2.4576 MHz MFP therefore costs 0.5 to 0.75 s of host
 * time per emulated second, whether or not anything happens. A host that only needs the
 * timers between interrupts may tick in large steps; nothing in the
 * model needs a call per cycle.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_MC68901_H
#define RETROCHIPS_MC68901_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsMc68901 RetrochipsMc68901;

typedef struct {
    uint8_t gpip_out;       /* GPIP data register, as driven */
    uint8_t gpip_oe;        /* DDR: 1 = that line is an output */
    uint8_t tao, tbo, tco, tdo;
    uint8_t so, so_oe;      /* SO level; so_oe 0 = high impedance */
    uint8_t rr_n, tr_n;     /* DMA handshakes, active low */
    uint8_t irq;            /* 1 = /IRQ asserted */
} RetrochipsMc68901Pins;

/* registers, RS5..RS1 */
enum {
    RETROCHIPS_MC68901_GPIP, RETROCHIPS_MC68901_AER, RETROCHIPS_MC68901_DDR,
    RETROCHIPS_MC68901_IERA, RETROCHIPS_MC68901_IERB,
    RETROCHIPS_MC68901_IPRA, RETROCHIPS_MC68901_IPRB,
    RETROCHIPS_MC68901_ISRA, RETROCHIPS_MC68901_ISRB,
    RETROCHIPS_MC68901_IMRA, RETROCHIPS_MC68901_IMRB, RETROCHIPS_MC68901_VR,
    RETROCHIPS_MC68901_TACR, RETROCHIPS_MC68901_TBCR, RETROCHIPS_MC68901_TCDCR,
    RETROCHIPS_MC68901_TADR, RETROCHIPS_MC68901_TBDR, RETROCHIPS_MC68901_TCDR,
    RETROCHIPS_MC68901_TDDR, RETROCHIPS_MC68901_SCR, RETROCHIPS_MC68901_UCR,
    RETROCHIPS_MC68901_RSR, RETROCHIPS_MC68901_TSR, RETROCHIPS_MC68901_UDR,
};

/* where TC and RC come from */
enum {
    RETROCHIPS_MC68901_CLK_PIN = 0,  /* the host drives it: set_tc()/set_rc() */
    RETROCHIPS_MC68901_CLK_TAO, RETROCHIPS_MC68901_CLK_TBO,
    RETROCHIPS_MC68901_CLK_TCO, RETROCHIPS_MC68901_CLK_TDO,
};

/* flags returned with a character collected from SO */
enum {
    RETROCHIPS_MC68901_FE = 1,      /* stop bit was spacing */
    RETROCHIPS_MC68901_PE = 2,      /* parity did not match UCR */
    RETROCHIPS_MC68901_BREAK = 4,   /* all bits spacing: a break */
};

RetrochipsMc68901 *retrochips_mc68901_new(void);
void retrochips_mc68901_free(RetrochipsMc68901 *m);
/* the RESET pin: the data sheet's reset (timer data, UDR and TSR kept) */
void retrochips_mc68901_reset(RetrochipsMc68901 *m);

void retrochips_mc68901_tick(RetrochipsMc68901 *m, uint64_t n);   /* n XTAL cycles */
uint64_t retrochips_mc68901_ticks(const RetrochipsMc68901 *m);

uint8_t retrochips_mc68901_read(RetrochipsMc68901 *m, int addr);
void retrochips_mc68901_write(RetrochipsMc68901 *m, int addr, uint8_t val);
uint8_t retrochips_mc68901_peek(RetrochipsMc68901 *m, int addr);

int retrochips_mc68901_irq(RetrochipsMc68901 *m);
/* an acknowledge with IEI low: the vector, or -1 (IEO would go low) */
int retrochips_mc68901_iack(RetrochipsMc68901 *m);

void retrochips_mc68901_set_gpip(RetrochipsMc68901 *m, uint8_t levels);
void retrochips_mc68901_set_tai(RetrochipsMc68901 *m, int level);
void retrochips_mc68901_set_tbi(RetrochipsMc68901 *m, int level);
void retrochips_mc68901_get_pins(RetrochipsMc68901 *m, RetrochipsMc68901Pins *p);

/* serial pins */
void retrochips_mc68901_set_si(RetrochipsMc68901 *m, int level);
void retrochips_mc68901_set_serial_clocks(RetrochipsMc68901 *m, int tc_src, int rc_src);
void retrochips_mc68901_set_tc(RetrochipsMc68901 *m, int level);   /* CLK_PIN only */
void retrochips_mc68901_set_rc(RetrochipsMc68901 *m, int level);   /* CLK_PIN only */

/* Queue a byte for SI. Returns 1, or 0 when the queue (256) is full. */
int retrochips_mc68901_si_put(RetrochipsMc68901 *m, uint8_t byte);
/* Queue a break: SI spacing for `chars` character times, then marking. */
int retrochips_mc68901_si_break(RetrochipsMc68901 *m, unsigned chars);
/* Bytes (and breaks) queued and not yet completely on the line. */
unsigned retrochips_mc68901_si_pending(const RetrochipsMc68901 *m);
/* The next character seen on SO: 1 and *byte, *flags set, or 0. */
int retrochips_mc68901_so_get(RetrochipsMc68901 *m, uint8_t *byte, unsigned *flags);

#ifdef __cplusplus
}
#endif
#endif
