/*
 * retrochips_i8259a.h - the retrochips Intel 8259A PIC (rtl/i8259a/),
 * verilated, as a C object an emulator can drive: one chip, or a master
 * with one slave cascaded on a master IR input.
 *
 * THE PART HAS NO CLOCK, and neither does this object: nothing happens
 * between calls. Every call is complete when it returns -- a register
 * access, an IR change (let through the chip's input synchronisers), an
 * acknowledge.
 *
 * CHIPS. A single chip is chip 0. In a pair, chip 0 is the master and
 * chip 1 the slave: the slave's INT is wired to master IR `slave_ir`, the
 * master's CAS2..0 to the slave's, the one /INTA to both, the master's
 * SP/EN pin high and the slave's low (the non-buffered wiring of p.
 * 2-133; an IBM PC/AT is new_pair(2), the DN3500's own wiring is its
 * documentation's to say). Each chip has its own chip select: read and
 * write take the chip. The guest programs both, ICW3 included, exactly
 * as on the board -- nothing here programs them.
 *
 * REGISTERS. `a0` is the A0 pin (port 0x20/0x21 on a PC are a0 = 0/1).
 * write() is an ICW or OCW by the data sheet's rules (A0 and D4/D3, and
 * where the ICW sequence stands). read() returns the IRR or ISR (A0 = 0,
 * as the last OCW3 selected) or the IMR (A0 = 1) -- or, after an OCW3
 * with P = 1, the poll word, which sets an IS bit: the read is the poll
 * command's acknowledge, as on the part.
 *
 * INTERRUPT LINES. set_ir() sets one IR pin's level; lines 0..7 are chip
 * 0's IR0..IR7, lines 8..15 the slave's (pair only). In a pair the
 * master's `slave_ir` line belongs to the slave's INT and set_ir() on it
 * is ignored. int_pin() is the master's (or single chip's) INT.
 *
 * ACKNOWLEDGE. ack() runs a whole INTA sequence on the shared /INTA and
 * returns what the CPU would read: in 8086 mode (ICW4 uPM = 1) the vector
 * byte of the second pulse; in MCS-80/85 mode the CALL address, the
 * third byte << 8 | the second. Which mode is decided by the chips'
 * answer to the first pulse -- a master in MCS-80 mode puts CALL (0xCD)
 * on it, one in 8086 mode nothing -- not by a copy of the guest's ICW4.
 * The slave answers if the master's CAS names it, as on the board. -1
 * means nobody drove the vector byte (a master leaving it to a slave
 * that is not there, or not programmed): the bus floats, a host reads
 * what its board makes of that. A request that went away before ack()
 * gives the DEFAULT IR7 vector, as the part does. inta() is one /INTA
 * pulse, for a host that runs the cycles itself: the byte driven, or -1.
 *
 * COST: test_i8259a prints the time per call.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_I8259A_H
#define RETROCHIPS_I8259A_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsI8259a RetrochipsI8259a;

/* one 8259A, SP/EN tied high (a master with no slaves, or SNGL = 1) */
RetrochipsI8259a *retrochips_i8259a_new(void);
/* a master and a slave whose INT is on master IR `slave_ir` (0..7) */
RetrochipsI8259a *retrochips_i8259a_new_pair(int slave_ir);
void retrochips_i8259a_free(RetrochipsI8259a *p);
/* power-on: every register as ICW1 with IC4 = 0 leaves it, ISR clear */
void retrochips_i8259a_reset(RetrochipsI8259a *p);

uint8_t retrochips_i8259a_read(RetrochipsI8259a *p, int chip, int a0);
void retrochips_i8259a_write(RetrochipsI8259a *p, int chip, int a0, uint8_t val);

void retrochips_i8259a_set_ir(RetrochipsI8259a *p, int line, int level);
int retrochips_i8259a_int_pin(RetrochipsI8259a *p);

int retrochips_i8259a_ack(RetrochipsI8259a *p);
int retrochips_i8259a_inta(RetrochipsI8259a *p);

#ifdef __cplusplus
}
#endif
#endif
