/*
 * retrochips_scn2681.h - the retrochips SCN2681 DUART (rtl/scn2681/),
 * verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE X1/CLK PERIOD (3.6864 MHz on every board the data sheet
 * has in mind). The model has no clock of its own: the host says how many
 * X1 periods have passed, and the baud rate generator, the counter/timer,
 * the input-change sampler and both channels advance by that many.
 *
 * A REGISTER ACCESS TAKES NO TIME. read() and write() complete an access
 * (the end of the RDN or WRN strobe) between two X1 periods, side effects
 * included: reading RHR pops the FIFO, reading IPCR clears its change
 * bits, reading or writing MR moves the MR pointer, reading address E or F
 * starts or stops the counter, writing E or F sets or resets OPR bits.
 * peek() returns what a read would see, with no side effect. The data
 * sheet asks for three X1 edges between consecutive writes to one command
 * register (p. 2-203, note 10); the model does not need them.
 *
 * reg is A3..A0 (Table 1, p. 2-195): 0 MR1A/MR2A, 1 SRA/CSRA, 2 -/CRA,
 * 3 RHRA/THRA, 4 IPCR/ACR, 5 ISR/IMR, 6 CTU/CTUR, 7 CTL/CTLR, 8 MRB,
 * 9 SRB/CSRB, A -/CRB, B RHRB/THRB, C -, D IP/OPCR, E start counter / set
 * OP bits, F stop counter / reset OP bits.
 *
 * PINS. RxDA, RxDB and IP6..IP0 are levels the host sets. TxDA, TxDB,
 * OP7..OP0 and INTRN are read back; an OP pin in an open-drain function
 * (OPCR) reports pulled-low or released through `op_od`, and INTRN is open
 * drain: irq() is 1 while the chip pulls it low. The board owns pull-ups.
 *
 * THE TERMINALS. Each channel has a far end the shim plays: a transmitter
 * on RxD and a receiver on TxD, both bit by bit through those same pins.
 * set_line() gives a far end its own rate and format, independent of how
 * the guest has programmed the DUART: that is how a host sends a carriage
 * return at 9600 baud into a receiver the guest has set to 1200 and lets
 * the chip make of it what the real one would (an autobauding boot PROM
 * relies on exactly that). A line with baud = 0 FOLLOWS THE GUEST: the
 * rate is the one its CSR selects from the baud rate generator (16 x the
 * divisor in X1 periods a bit, so exact) and the format is its MR1 (and
 * MR2's stop length: two stop bits for 1.563 and over); the shim reads
 * them from a shadow of the writes that pass through this object, so a
 * guest that follows the line must program the chip through it. A
 * following line whose CSR selects the timer or an IP pin has no rate:
 * rx_put() refuses, and nothing is decoded from TxD.
 *
 *   rx_put()  queues a byte; it goes out on RxD as start, data (LSB first),
 *             parity, stop, at the line's rate, back to back with the
 *             bytes before it.
 *   rx_idle() queues marking time, rx_break() spacing time.
 *   tx_get()  returns the next character seen on TxD, sampled at the
 *             middle of each bit at the line's rate, with flags.
 *
 * COST, measured with test_scn2681 (CPU time, -O2, on the development VM
 * shared with other jobs, so an upper figure): 136 to 159 ns per X1 tick,
 * idle or with both channels busy both ways at 9600. Every X1 tick is one
 * evaluation of the model, so at 3.6864 MHz that is 0.50 to 0.59 s of
 * host time per emulated second, about half a core. test_scn2681 prints
 * the figure for the machine it runs on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_SCN2681_H
#define RETROCHIPS_SCN2681_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsScn2681 RetrochipsScn2681;

typedef struct {
    uint8_t txda, txdb;     /* TxD levels */
    uint8_t op;             /* OP7..OP0: the level driven, or 1 = released */
    uint8_t op_od;          /* OP7..OP0 in an open-drain function now */
    uint8_t intr_pull;      /* 1 = INTRN pulled low */
} RetrochipsScn2681Pins;

/* parity of a far end */
enum {
    RETROCHIPS_SCN2681_PAR_NONE = 0,
    RETROCHIPS_SCN2681_PAR_EVEN = 1,
    RETROCHIPS_SCN2681_PAR_ODD = 2,
    RETROCHIPS_SCN2681_PAR_MARK = 3,    /* always 1 (force parity / A/D = 1) */
    RETROCHIPS_SCN2681_PAR_SPACE = 4,   /* always 0 */
};

typedef struct {
    uint32_t baud;          /* bits per second; 0 = follow the guest */
    uint8_t bits;           /* 5..8 */
    uint8_t parity;         /* RETROCHIPS_SCN2681_PAR_* */
    uint8_t stop;           /* 1 or 2 */
} RetrochipsScn2681Line;

/* flags returned with a character collected from TxD */
enum {
    RETROCHIPS_SCN2681_FE = 1,      /* the stop bit was spacing */
    RETROCHIPS_SCN2681_PE = 2,      /* the parity bit did not match */
    RETROCHIPS_SCN2681_BREAK = 4,   /* data and stop all spacing */
};

RetrochipsScn2681 *retrochips_scn2681_new(void);
void retrochips_scn2681_free(RetrochipsScn2681 *d);
/* the RESET pin: high for a few clocks, then low */
void retrochips_scn2681_reset(RetrochipsScn2681 *d);
/* X1/CLK frequency, for converting the lines' baud rates (default 3686400) */
void retrochips_scn2681_set_x1_hz(RetrochipsScn2681 *d, uint32_t hz);

void retrochips_scn2681_tick(RetrochipsScn2681 *d, uint64_t n);   /* n X1 periods */
uint64_t retrochips_scn2681_ticks(const RetrochipsScn2681 *d);

uint8_t retrochips_scn2681_read(RetrochipsScn2681 *d, int reg);
void retrochips_scn2681_write(RetrochipsScn2681 *d, int reg, uint8_t val);
uint8_t retrochips_scn2681_peek(RetrochipsScn2681 *d, int reg);

/* ch: 0 = A, 1 = B. Direct pins (a queued far end overrides set_rxd
 * while it has something to send). */
void retrochips_scn2681_set_rxd(RetrochipsScn2681 *d, int ch, int level);
void retrochips_scn2681_set_ip(RetrochipsScn2681 *d, uint8_t ip6_0);
void retrochips_scn2681_get_pins(RetrochipsScn2681 *d, RetrochipsScn2681Pins *p);
int retrochips_scn2681_irq(RetrochipsScn2681 *d);

/* the far end of channel ch; NULL or baud 0 = follow the guest */
void retrochips_scn2681_set_line(RetrochipsScn2681 *d, int ch, const RetrochipsScn2681Line *l);
/* queue a byte on RxD: 1, or 0 if the queue (256) is full or the line has no rate */
int retrochips_scn2681_rx_put(RetrochipsScn2681 *d, int ch, uint8_t byte);
/* queue marking / spacing on RxD for `ticks` X1 periods */
int retrochips_scn2681_rx_idle(RetrochipsScn2681 *d, int ch, uint32_t ticks);
int retrochips_scn2681_rx_break(RetrochipsScn2681 *d, int ch, uint32_t ticks);
/* items queued and not yet completely on the line */
unsigned retrochips_scn2681_rx_pending(const RetrochipsScn2681 *d, int ch);
/* the next character seen on TxD: 1 and *byte, *flags set, or 0 */
int retrochips_scn2681_tx_get(RetrochipsScn2681 *d, int ch, uint8_t *byte, unsigned *flags);
/* X1 periods one character takes on the line as set (0 if it has no rate) */
uint64_t retrochips_scn2681_char_ticks(const RetrochipsScn2681 *d, int ch);

#ifdef __cplusplus
}
#endif
#endif
