/*
 * retrochips_i8237a.h - the retrochips Intel 8237A DMA controller
 * (rtl/i8237a/i8237a.sv), verilated, as a C object an emulator can drive.
 *
 * TIME IS THE HOST'S, IN CLK PERIODS. retrochips_i8237a_clock(c, n) runs
 * n periods of the chip's CLK; every state of a service (SI, S0, S1..S4,
 * SW) is one. A register access takes none.
 *
 * Registers: `reg` is A3..A0, 0..15, as the data sheet's Figures 5-7
 * (pp. 2-94, 2-95): the byte pointer flip-flop, the status read clearing
 * the TC bits, the software commands at 12-15. Accesses are refused, as on
 * the part, while HLDA is high (a read returns 0xff then).
 *
 * The bus: DREQ pins are set as levels (the sense the command register
 * programs applies, as on the part); HRQ and the DACKs are read back
 * (retrochips_i8237a_dack() as a mask of the channels acknowledged,
 * whatever the programmed sense). By default HLDA follows HRQ one CLK
 * later, a processor that always grants; turn that off to drive HLDA
 * yourself -- that is how two objects are cascaded as a PC/AT's are:
 * clock both, set the first's DREQ0 from the second's HRQ and the
 * second's HLDA from the first's DACK0.
 *
 * MEMORY AND DEVICES ARE HOST CALLBACKS, served inside the CLK in which
 * the chip asks, so a transfer takes the data sheet's states with no wait
 * states (unless retrochips_i8237a_set_ready() holds READY low).
 *   mem_read / mem_write   a byte at the chip's 16-bit address on channel
 *                          `ch` (0..3: the host adds its page register or
 *                          map bits). Return 0, or nonzero for a bus error,
 *                          which ends the service as an external EOP would.
 *   dev_read               a write transfer (I/O to memory): the byte the
 *                          device holding DACK puts on the bus
 *   dev_write              a read transfer (memory to I/O): the byte for it
 *   tc                     the chip drove EOP: channel `ch` reached its
 *                          terminal count (1 for memory-to-memory)
 * A verify transfer calls none of the data callbacks. Memory-to-memory
 * (channels 0 and 1) calls mem_read then mem_write.
 *
 * COST: measured by test_i8237a (it prints the figure): see rtlbridge/README.md.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_I8237A_H
#define RETROCHIPS_I8237A_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsI8237a RetrochipsI8237a;

typedef struct {
    int (*mem_read)(void *opaque, int ch, uint16_t addr, uint8_t *val);
    int (*mem_write)(void *opaque, int ch, uint16_t addr, uint8_t val);
    uint8_t (*dev_read)(void *opaque, int ch);
    void (*dev_write)(void *opaque, int ch, uint8_t val);
    void (*tc)(void *opaque, int ch);
} RetrochipsI8237aHost;

RetrochipsI8237a *retrochips_i8237a_new(void);
void retrochips_i8237a_free(RetrochipsI8237a *c);
void retrochips_i8237a_reset(RetrochipsI8237a *c);       /* the RESET pin */
void retrochips_i8237a_set_host(RetrochipsI8237a *c, const RetrochipsI8237aHost *h,
                                void *opaque);

uint8_t retrochips_i8237a_read(RetrochipsI8237a *c, int reg);
void retrochips_i8237a_write(RetrochipsI8237a *c, int reg, uint8_t val);

void retrochips_i8237a_set_dreq(RetrochipsI8237a *c, int ch, int level);   /* pin level */
void retrochips_i8237a_set_ready(RetrochipsI8237a *c, int level);
void retrochips_i8237a_set_eop(RetrochipsI8237a *c, int asserted);         /* external /EOP low */
void retrochips_i8237a_set_auto_hlda(RetrochipsI8237a *c, int on);         /* default on */
void retrochips_i8237a_set_hlda(RetrochipsI8237a *c, int level);

void retrochips_i8237a_clock(RetrochipsI8237a *c, uint32_t n);             /* n CLK periods */
uint64_t retrochips_i8237a_clks(const RetrochipsI8237a *c);

int retrochips_i8237a_hrq(RetrochipsI8237a *c);
int retrochips_i8237a_dack(RetrochipsI8237a *c);      /* mask, bit n = DACKn asserted */
int retrochips_i8237a_dack_pins(RetrochipsI8237a *c); /* the four pin levels */
int retrochips_i8237a_aen(RetrochipsI8237a *c);
int retrochips_i8237a_eop(RetrochipsI8237a *c);       /* the chip pulling /EOP now */

#ifdef __cplusplus
}
#endif
#endif
