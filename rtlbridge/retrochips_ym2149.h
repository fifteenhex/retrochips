/*
 * retrochips_ym2149.h - the retrochips YM2149 / AY-3-8910 sound generator
 * (rtl/ym2149/ym2149.sv), verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE PERIOD OF THE CLOCK PIN (2 MHz on an Atari ST, the ST
 * Engineering Hardware Specification 4.1; other machines' clocks are
 * the host's business). The model has no clock of its own; the host says
 * how many CLOCK periods have passed. With /SEL low (the YM only)
 * the chip divides CLOCK by two itself. Register accesses take no tick.
 *
 * ACCESS. Either by register number (_write/_read), or as the bus modes a
 * machine produces (BDIR/BC2/BC1, data sheet Table 1): _address() is an
 * address mode with DA7..DA0 = the byte (A8 high and /A9 low, as every
 * machine named in doc/ym2149.md straps them), so a byte with DA7..DA4
 * not 0000 deselects the chip as on the real part; _write_data() and
 * _read_data() are the write and read modes. _read_data() of a
 * deselected chip returns 0xff (the bus left floating; a host with
 * other knowledge of its bus should use _selected()).
 *
 * LEVELS. Each channel's output is the 5-bit level its D/A converter is
 * given (0 = silence; an AY build's 4-bit level is in bits 4..1). The
 * converter's curve is retrochips_ym2149_dac[] (doc/ym2149.md, "D/A
 * converter"): sourced from the data sheet's Fig. 1 and UNVERIFIED below
 * level 14. _render() runs the chip at a host sample rate, averaging the
 * converter's output over the CLOCK periods inside each sample (a box
 * filter: enough for a 44.1 kHz host, not an analogue model).
 *
 * COST, measured by test_ym2149 on this VM while other jobs shared it,
 * with all three tones, the noise and the envelope running: 50-90 ns a
 * CLOCK tick, so 0.1-0.2 s of CPU per emulated second at 2 MHz (10-20%
 * of a core); _render() at 44.1 kHz costs the same, the averaging is
 * free beside the ticks. Nothing runs between ticks, so a host may tick
 * in bursts (per audio buffer, or at each register write so a write
 * lands at the right moment), as long as the bursts cover the guest time.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_YM2149_H
#define RETROCHIPS_YM2149_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsYm2149 RetrochipsYm2149;

/* which part */
enum { RETROCHIPS_YM2149 = 0, RETROCHIPS_AY8910 = 1 };

/* register numbers (data sheet Table 3) */
enum {
    RETROCHIPS_YM2149_A_FINE = 0, RETROCHIPS_YM2149_A_COARSE = 1,
    RETROCHIPS_YM2149_B_FINE = 2, RETROCHIPS_YM2149_B_COARSE = 3,
    RETROCHIPS_YM2149_C_FINE = 4, RETROCHIPS_YM2149_C_COARSE = 5,
    RETROCHIPS_YM2149_NOISE = 6, RETROCHIPS_YM2149_MIXER = 7,
    RETROCHIPS_YM2149_A_LEVEL = 8, RETROCHIPS_YM2149_B_LEVEL = 9,
    RETROCHIPS_YM2149_C_LEVEL = 10, RETROCHIPS_YM2149_ENV_FINE = 11,
    RETROCHIPS_YM2149_ENV_COARSE = 12, RETROCHIPS_YM2149_ENV_SHAPE = 13,
    RETROCHIPS_YM2149_PORT_A = 14, RETROCHIPS_YM2149_PORT_B = 15,
};

/* the D/A converter: normalised output voltage for each 5-bit level */
extern const float retrochips_ym2149_dac[32];

RetrochipsYm2149 *retrochips_ym2149_new(int part);   /* a chip after /RESET */
void retrochips_ym2149_free(RetrochipsYm2149 *r);
void retrochips_ym2149_reset(RetrochipsYm2149 *r);    /* pulse /RESET */
void retrochips_ym2149_set_sel(RetrochipsYm2149 *r, int sel_n); /* /SEL level; 1 at _new */

/* n periods of CLOCK */
void retrochips_ym2149_tick(RetrochipsYm2149 *r, uint64_t n);
uint64_t retrochips_ym2149_ticks(const RetrochipsYm2149 *r);
/* n ticks, storing the three levels (A, B, C) after each: 3n bytes */
void retrochips_ym2149_tick_levels(RetrochipsYm2149 *r, uint64_t n, uint8_t *lv);
/* the three levels now */
void retrochips_ym2149_levels(RetrochipsYm2149 *r, uint8_t lv[3]);
/*
 * Render `frames` samples at `rate` Hz with CLOCK at `clock_hz`: each
 * sample is three floats (A, B, C), the converter's normalised output
 * averaged over the ticks it covers. Fractional ticks carry over between
 * calls, so successive calls are seamless. Returns the ticks run.
 */
uint64_t retrochips_ym2149_render(RetrochipsYm2149 *r, double clock_hz, unsigned rate,
                                  float *out, unsigned frames);

/* register access, no tick */
void retrochips_ym2149_write(RetrochipsYm2149 *r, int reg, uint8_t val);
uint8_t retrochips_ym2149_read(RetrochipsYm2149 *r, int reg);

/* the bus modes */
void retrochips_ym2149_address(RetrochipsYm2149 *r, uint8_t da);
void retrochips_ym2149_write_data(RetrochipsYm2149 *r, uint8_t val);
uint8_t retrochips_ym2149_read_data(RetrochipsYm2149 *r);
int retrochips_ym2149_selected(RetrochipsYm2149 *r);

/* I/O ports: the levels on the pins from outside (an undriven pin is 1,
 * the internal pull-up), and what the chip drives */
void retrochips_ym2149_set_ports(RetrochipsYm2149 *r, uint8_t a_in, uint8_t b_in);
/* out = the port register; oe = 0xff when the port is an output */
void retrochips_ym2149_ports(RetrochipsYm2149 *r, uint8_t *a_out, uint8_t *a_oe,
                             uint8_t *b_out, uint8_t *b_oe);

#ifdef __cplusplus
}
#endif
#endif
