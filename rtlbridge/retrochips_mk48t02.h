/*
 * retrochips_mk48t02.h - the retrochips MK48T02 ZEROPOWER/TIMEKEEPER RAM
 * (rtl/mk48t02/mk48t02.sv), verilated, as a C object an emulator can
 * map: 2K of battery-backed RAM whose top eight bytes are a clock. The
 * same object is the MK48T08 (8K, the clock at $1FF8..$1FFF), the same
 * RTL built with different parameters.
 *
 * ONE TICK IS ONE PERIOD OF THE 32.768 kHz OSCILLATOR. The model has no
 * clock of its own: the host says how many periods have passed (32768 a
 * second, or the guest's clock runs slow or fast by the same ratio).
 * Every tick goes through the RTL; nothing about the time is computed in
 * C. A memory access takes no tick.
 *
 * COST, measured on the development VM (test_mk48t02 prints it, as CPU
 * time, with a load average near 39 on 12 cores): 50-80 ns a tick, so
 * 1.6-2.6 ms of host time per emulated second, a quarter of a percent
 * of a core; 110-170 ns a register or RAM read. Ticking in batches (one
 * call per guest timer interrupt, or 33 ticks per host millisecond) is
 * enough: nothing outside the chip sees the oscillator.
 *
 * ACCESS. _read()/_write() are the chip's own SRAM cycle at an offset
 * from its base (masked to the part's size); the clock registers are the
 * top eight bytes and behave as the data sheet says (W and R halt the
 * registers, releasing W loads the counters). A machine that spaces the
 * chip on a stride (the Q40: every fourth byte) divides before calling.
 *
 * SETTING THE TIME. _set_time() does what software does: sets W, writes
 * the seven registers in BCD, releases W. The calibration bits of the
 * control register are kept. _get_time() sets R, reads them and puts the
 * control register back. Both go through the registers, so a host can
 * seed the clock from its own at start-up and the guest sees nothing a
 * real part would not show it.
 *
 * NVRAM. _load()/_save() copy the RAM below the clock to or from a
 * buffer through the same access path, so a host can keep it in a file.
 *
 * POWER. _new() is a part with its battery just fitted and Vcc up: the
 * clock running from 00:00:00, every register 0 (a real part has no
 * defined state). _set_power() drives the Vcc monitor (below VPFD the
 * part is deselected; reads return 0xFF, writes are ignored, the clock
 * runs on) and the battery check (low at the rise of Vcc blocks the
 * first write).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_MK48T02_H
#define RETROCHIPS_MK48T02_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsMk48t02 RetrochipsMk48t02;

enum { RETROCHIPS_MK48T02 = 0, RETROCHIPS_MK48T08 = 1 };

/* register offsets from the top of the part: size - 8 + n */
enum {
    RETROCHIPS_MK48T02_CTRL = 0, RETROCHIPS_MK48T02_SEC = 1,
    RETROCHIPS_MK48T02_MIN = 2, RETROCHIPS_MK48T02_HOUR = 3,
    RETROCHIPS_MK48T02_DAY = 4, RETROCHIPS_MK48T02_DATE = 5,
    RETROCHIPS_MK48T02_MONTH = 6, RETROCHIPS_MK48T02_YEAR = 7,
};

/* binary values: sec 0-59, min 0-59, hour 0-23, day 1-7, date 1-31,
 * month 1-12, year 0-99 */
typedef struct RetrochipsMk48t02Time {
    int sec, min, hour, day, date, month, year;
} RetrochipsMk48t02Time;

RetrochipsMk48t02 *retrochips_mk48t02_new(int part);
void retrochips_mk48t02_free(RetrochipsMk48t02 *r);
unsigned retrochips_mk48t02_size(const RetrochipsMk48t02 *r);  /* 2048 or 8192 */

/* n periods of the 32.768 kHz oscillator */
void retrochips_mk48t02_tick(RetrochipsMk48t02 *r, uint64_t n);
uint64_t retrochips_mk48t02_ticks(const RetrochipsMk48t02 *r);

/* the SRAM cycle; no tick */
uint8_t retrochips_mk48t02_read(RetrochipsMk48t02 *r, unsigned addr);
void retrochips_mk48t02_write(RetrochipsMk48t02 *r, unsigned addr, uint8_t val);

/* the time, through the registers */
void retrochips_mk48t02_set_time(RetrochipsMk48t02 *r, const RetrochipsMk48t02Time *t);
void retrochips_mk48t02_get_time(RetrochipsMk48t02 *r, RetrochipsMk48t02Time *t);

/* the RAM below the clock (size - 8 bytes at most) */
void retrochips_mk48t02_load(RetrochipsMk48t02 *r, const uint8_t *buf, unsigned len);
void retrochips_mk48t02_save(RetrochipsMk48t02 *r, uint8_t *buf, unsigned len);

/* the Vcc monitor (1 = above VPFD) and the battery check (1 = good) */
void retrochips_mk48t02_set_power(RetrochipsMk48t02 *r, int vcc_ok, int bat_ok);

#ifdef __cplusplus
}
#endif
#endif
