/*
 * retrochips_mc6840.h - the retrochips MC6840 programmable timer module
 * (rtl/mc6840/mc6840.sv), verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE E CYCLE. The model has no clock of its own: the host
 * says how many cycles of the bus clock E (the 6800's phi2, a 68000's E)
 * have passed. E is every timer's internal clock (CRx bit 1 = 1), and the
 * external clock and gate pins are sampled once per E, as on the part:
 * a level the host sets is seen at the next tick, and a pin must hold a
 * level for at least one tick for the chip to see it.
 *
 * A REGISTER ACCESS IS ONE E CYCLE, as on the part: read() and write()
 * each complete an access on E's falling edge and advance time by one
 * tick, and that tick counts on every timer running from E. Side effects
 * included: a counter MSB read loads the LSB buffer and, after a status
 * read that saw the flag, clears that timer's interrupt flag. peek()
 * returns what a read would see, with no side effect and no time.
 *
 * Registers by RS2..RS0 (0..7), as the manual's Table 3-1: write 0 =
 * CR3 or CR1 (CR2 bit 0), 1 = CR2, 2/4/6 = MSB buffer, 3/5/7 = timer
 * 1/2/3 latches; read 1 = status, 2/4/6 = timer 1/2/3 counter MSB,
 * 3/5/7 = LSB buffer. A 16-bit latch write or counter read is two calls,
 * MSB first, as on the part.
 *
 * PINS, timer 1..3. /Cx and /Gx are levels (active low, as on the
 * package): set_clock() and set_gate(). The chip counts a /Cx
 * high-to-low transition (the manual does not say which edge; see
 * doc/mc6840.md). set_clock_ratio() instead has the shim drive /Cx as a
 * square wave at E * num / den, for a timer fed by a fixed clock: num * 2
 * <= den (each level must last an E cycle); num = 0 stops it, leaving
 * the pin where it is. outputs() is O1..O3 in bits 0..2; /IRQ is open
 * drain, and irq() is 1 while the chip pulls it low.
 *
 * RESET. new() and reset() pulse /RESET: latches $FFFF, CR1 bit 0 set
 * (all timers held preset), CR2 and CR3 cleared, flags cleared. The
 * guest then writes CR3 at register 0, CR2 (bit 0 = 1), and CR1 with bit
 * 0 clear to start the timers, as the manual's Chapter 4 does.
 *
 * COST, measured with test_mc6840 (CPU time, -O2, on the development VM
 * shared with other jobs, so an upper figure): 106 to 113 ns per E tick,
 * all three timers running or one /Cx driven by set_clock_ratio(). Every
 * tick is one evaluation, so that is about 11% of a core per MHz of E.
 * test_mc6840 prints the figure for the machine it runs on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_MC6840_H
#define RETROCHIPS_MC6840_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsMc6840 RetrochipsMc6840;

RetrochipsMc6840 *retrochips_mc6840_new(void);
void retrochips_mc6840_free(RetrochipsMc6840 *t);
/* pulse /RESET (hardware reset) */
void retrochips_mc6840_reset(RetrochipsMc6840 *t);

void retrochips_mc6840_tick(RetrochipsMc6840 *t, uint64_t n);    /* n E cycles */
uint64_t retrochips_mc6840_ticks(const RetrochipsMc6840 *t);

/* rs: RS2..RS0, 0..7. Each is one E cycle (one tick). */
uint8_t retrochips_mc6840_read(RetrochipsMc6840 *t, int rs);
void retrochips_mc6840_write(RetrochipsMc6840 *t, int rs, uint8_t val);
uint8_t retrochips_mc6840_peek(RetrochipsMc6840 *t, int rs);

/* timer: 1..3; level: the pin's level (/Cx, /Gx are active low) */
void retrochips_mc6840_set_clock(RetrochipsMc6840 *t, int timer, int level);
void retrochips_mc6840_set_gate(RetrochipsMc6840 *t, int timer, int level);
/* drive /Cx as a square wave at E * num / den; num * 2 <= den; 0 = off */
void retrochips_mc6840_set_clock_ratio(RetrochipsMc6840 *t, int timer, uint32_t num,
                                       uint32_t den);

unsigned retrochips_mc6840_outputs(RetrochipsMc6840 *t);         /* O1..O3 in bits 0..2 */
int retrochips_mc6840_irq(RetrochipsMc6840 *t);                  /* 1 = /IRQ pulled low */

#ifdef __cplusplus
}
#endif
#endif
