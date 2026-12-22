/*
 * retrochips_via.h - the retrochips 6522 (rtl/via6522/via6522.sv), verilated,
 * as a C object an emulator can drive.
 *
 * ONE TICK IS ONE PHI2 CYCLE. The model has no clock of its own: the
 * host decides how many PHI2 cycles have passed and calls
 * retrochips_via_tick(). A register access is itself one PHI2 cycle (the
 * 6522 completes an access on a PHI2 edge), so read and write advance
 * the model by one tick too; retrochips_via_ticks() counts every tick the
 * model has run, so a host that maps ticks to its own time can subtract
 * the ones it spent on accesses and pin wiggling.
 *
 * PINS. retrochips_via_set_pins() lets a changed pin through the chip's
 * metastability flops without advancing PHI2, so a port read right
 * after it sees the new level, and a control-line edge is caught on the
 * next tick. It does not tick; the shift helpers below do, and say how
 * many.
 *
 * Port inputs are the levels the BOARD puts on undriven pins; where the
 * chip drives a pin the shim resolves it to the chip's own value, so the
 * host never has to.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_VIA_H
#define RETROCHIPS_VIA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsVia RetrochipsVia;

enum {
    RETROCHIPS_VIA_6522 = 0,       /* a 6522: timers and shift register */
    /* The core with HAS_TIMERS=0 HAS_SR=0 IFR0_LIVE=1: the VIA2 inside
     * Apple's IOSB and PrimeTime, which are a 6522 without its counters. */
    RETROCHIPS_VIA_PORTS_ONLY = 1,
};

typedef struct {
    uint8_t pa_out, pa_oe, pb_out, pb_oe;
    uint8_t ca2_out, ca2_oe, cb1_out, cb1_oe, cb2_out, cb2_oe;
    uint8_t irq;                /* 1 = pulling /IRQ low */
} RetrochipsViaPins;

RetrochipsVia *retrochips_via_new(int variant);
void retrochips_via_free(RetrochipsVia *v);
void retrochips_via_reset(RetrochipsVia *v);

void retrochips_via_tick(RetrochipsVia *v, uint64_t n);
uint64_t retrochips_via_ticks(const RetrochipsVia *v);

uint8_t retrochips_via_read(RetrochipsVia *v, int reg);     /* one tick */
void retrochips_via_write(RetrochipsVia *v, int reg, uint8_t val); /* one tick */
uint8_t retrochips_via_peek(RetrochipsVia *v, int reg);     /* no tick, no side effect */

/* Board levels on the inputs. ca1..cb2: 0 or 1. */
void retrochips_via_set_pins(RetrochipsVia *v, uint8_t pa_in, uint8_t pb_in,
                           int ca1, int ca2, int cb1, int cb2);
void retrochips_via_get_pins(RetrochipsVia *v, RetrochipsViaPins *p);

/*
 * Clock one byte INTO the shift register under external clock (ACR
 * mode 3): eight CB1 cycles with the bits on CB2, MSB first, as the
 * Macintosh ADB transceiver does. 16 ticks. Leaves CB1 high.
 */
void retrochips_via_shift_in(RetrochipsVia *v, uint8_t byte);
/*
 * Clock one byte OUT under external clock (ACR mode 7): eight CB1
 * cycles, sampling CB2 after each falling edge. Returns the byte. 16
 * ticks.
 */
uint8_t retrochips_via_shift_out(RetrochipsVia *v);

/*
 * Ticks until the next timer underflow that could set IFR5 or IFR6,
 * read from the counters (an upper bound for a host deciding when to
 * look again; never more than `cap`).
 */
uint32_t retrochips_via_ticks_to_timer(RetrochipsVia *v, uint32_t cap);

#ifdef __cplusplus
}
#endif
#endif
