/*
 * retrochips_mc146818.h - the retrochips MC146818 real-time clock
 * (rtl/mc146818/mc146818.sv), verilated, as a C object an emulator can
 * drive.
 *
 * ONE TICK IS ONE OSC1 PERIOD. The model has no clock of its own: the
 * host says how many periods of the time base have passed, at whatever
 * frequency it has told the chip it is running (register A, DV2..0:
 * 4.194304 MHz, 1.048576 MHz or 32.768 kHz). Every tick goes through the
 * RTL; nothing about the time is computed in C. A register access takes
 * no tick (the access port is the core's, not the multiplexed bus).
 *
 * COST, measured on the development VM (test_mc146818 prints it, as CPU
 * time): 70-80 ns a tick with the VM's load average near 29 on 12 cores.
 * On the 32.768 kHz time base -- what a PC/AT BIOS selects, register
 * A = $26 -- that is about 2.5 ms of host time per emulated second. On
 * 4.194304 MHz it is about 0.3 s per second, too dear to run in real
 * time; a host whose guest picks a fast time base should batch ticks
 * (one call per emulated millisecond, say) and accept the cost, or run
 * its own clock. There is no cheaper path that keeps the RTL the clock.
 *
 * ACCESS. Either directly (_read/_write with a register number 0..63),
 * or through an address/data pair the way a PC/AT, an Alpha or an Atari
 * TT reach it: _write_addr() puts a byte on AD7..AD0 during AS (the chip
 * latches AD5..AD0 only; a PC's NMI mask in bit 7 of port $70 is board
 * glue, not the chip), _read_data()/_write_data() is the data strobe.
 *
 * POWER. _new() is a chip with the battery just connected: everything
 * zero, VRT clear, the divider running at 4.194304 MHz. The RESET pin is
 * _set_pins(), and does what the data sheet says (clears the interrupt
 * enables, SQWE and the flags; the clock and RAM keep going).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_MC146818_H
#define RETROCHIPS_MC146818_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsMc146818 RetrochipsMc146818;

/* register numbers (data sheet Figure 15) */
enum {
    RETROCHIPS_MC146818_SEC = 0, RETROCHIPS_MC146818_SEC_ALARM = 1,
    RETROCHIPS_MC146818_MIN = 2, RETROCHIPS_MC146818_MIN_ALARM = 3,
    RETROCHIPS_MC146818_HOUR = 4, RETROCHIPS_MC146818_HOUR_ALARM = 5,
    RETROCHIPS_MC146818_DOW = 6, RETROCHIPS_MC146818_DATE = 7,
    RETROCHIPS_MC146818_MONTH = 8, RETROCHIPS_MC146818_YEAR = 9,
    RETROCHIPS_MC146818_REG_A = 10, RETROCHIPS_MC146818_REG_B = 11,
    RETROCHIPS_MC146818_REG_C = 12, RETROCHIPS_MC146818_REG_D = 13,
};

RetrochipsMc146818 *retrochips_mc146818_new(void);
void retrochips_mc146818_free(RetrochipsMc146818 *r);

/* n periods of OSC1 */
void retrochips_mc146818_tick(RetrochipsMc146818 *r, uint64_t n);
uint64_t retrochips_mc146818_ticks(const RetrochipsMc146818 *r);
/*
 * Tick until n update cycles have ended (UIP has fallen n times), at
 * most `cap` ticks; returns the ticks run. The same RTL path as _tick:
 * a convenience for a host catching up, not a shortcut.
 */
uint64_t retrochips_mc146818_run_updates(RetrochipsMc146818 *r, unsigned n,
                                         uint64_t cap);

/* register access, no tick; reads have their side effects (C, D) */
uint8_t retrochips_mc146818_read(RetrochipsMc146818 *r, int reg);
void retrochips_mc146818_write(RetrochipsMc146818 *r, int reg, uint8_t val);
uint8_t retrochips_mc146818_peek(RetrochipsMc146818 *r, int reg); /* no side effect */

/* the address/data pair */
void retrochips_mc146818_write_addr(RetrochipsMc146818 *r, uint8_t ad);
uint8_t retrochips_mc146818_read_data(RetrochipsMc146818 *r);
void retrochips_mc146818_write_data(RetrochipsMc146818 *r, uint8_t val);

/* pin levels: RESET (1 = high, not reset), PS, CKFS */
void retrochips_mc146818_set_pins(RetrochipsMc146818 *r, int reset_n, int ps,
                                  int ckfs);
int retrochips_mc146818_irq(RetrochipsMc146818 *r);  /* 1 = pulling /IRQ low */
int retrochips_mc146818_sqw(RetrochipsMc146818 *r);  /* SQW pin level */

#ifdef __cplusplus
}
#endif
#endif
