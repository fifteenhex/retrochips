/*
 * retrochips_sc499.h - the retrochips Archive SC-499 cartridge tape
 * controller board (rtl/sc499/), verilated, as a C object an emulator can
 * drive: its AT-bus ports, DMA channel and interrupt on one side, and on
 * the other the DRIVE SIDE, which the host plays (it holds the tape).
 *
 * TIME IS THE HOST'S, ONE MODEL CLOCK PER MICROSECOND. The board's delays
 * (the command acknowledge, READY after REQUEST drops, the 20 us between
 * status bytes, the power-on confidence test) are counted in
 * microseconds; retrochips_sc499_tick() advances n of them. A register
 * access and a DMA byte are each one clock, so one microsecond, the order
 * of an AT-bus I/O cycle; retrochips_sc499_us() counts them all.
 *
 * Ports, base + port (doc/sc499.md; the Apollo DN3000's base is AT I/O
 * 0x200, CPU 0x50000):
 *   0  read: data (READ STATUS bytes)   write: command
 *   1  read: status                     write: control
 *   2  write: DMA go (any value)
 *   3  write: DMA reset (any value)
 * A read of 2 or 3 does not drive the bus: it returns 0xff here.
 *
 * DMA: the board's DRQ and /DACK. retrochips_sc499_dack_read() is one
 * /DACK + /IOR cycle of the 8237 (a byte to memory, during a READ),
 * retrochips_sc499_dack_write() one /DACK + /IOW cycle (a byte from memory,
 * during a WRITE); `tc` is T/C with it. Each moves a byte only while DRQ
 * is asserted and returns 1 if it did.
 *
 * THE DRIVE SIDE, polled:
 *   - retrochips_sc499_drive_command() hands over the next command the
 *     board passes on (every command but READ STATUS and the reserved
 *     ones, which the board answers itself, and the ones it refuses for
 *     no cartridge or write protect). Taking a command discards any
 *     READ bytes still queued from the previous one.
 *   - Then the board waits for the outcome: retrochips_sc499_drive_
 *     wants_response() says it is waiting, retrochips_sc499_drive_respond()
 *     answers with one RETROCHIPS_SC499_* code. For READ and WRITE the
 *     board asks again after every block: answer BLOCK while blocks
 *     move, then FM, EOM, NOD or UDE to end the command with an exception.
 *   - READ data: after answering BLOCK, queue the block's 512 bytes with
 *     retrochips_sc499_drive_put() (they leave as DMA takes them).
 *   - WRITE data: after answering BLOCK, collect the block's 512 bytes
 *     with retrochips_sc499_drive_get() before answering the next step.
 *   - retrochips_sc499_drive_set() gives the cartridge state the status
 *     bytes report: cartridge in, write protected, tape at BOT.
 *   - retrochips_sc499_drive_reset() returns 1 once each time the board
 *     reset the drive (power-on, or the control register's rst bit): the
 *     tape goes to BOT and the command in progress is forgotten.
 *
 * COST: test_sc499 prints the ns per microsecond measured on this VM.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_SC499_H
#define RETROCHIPS_SC499_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsSc499 RetrochipsSc499;

/* drive-side outcomes (doc/sc499.md, "The drive side") */
enum {
    RETROCHIPS_SC499_OK    = 0,  /* command complete: READY */
    RETROCHIPS_SC499_BLOCK = 1,  /* READ/WRITE: a block can move */
    RETROCHIPS_SC499_FM    = 2,  /* file mark detected: exception */
    RETROCHIPS_SC499_EOM   = 3,  /* end of media: exception */
    RETROCHIPS_SC499_NOD   = 4,  /* no data (blank tape): exception */
    RETROCHIPS_SC499_UDE   = 5,  /* unrecoverable data error: exception */
    RETROCHIPS_SC499_ILL   = 6,  /* illegal command: exception */
};

RetrochipsSc499 *retrochips_sc499_new(void);
void retrochips_sc499_free(RetrochipsSc499 *c);
void retrochips_sc499_reset(RetrochipsSc499 *c);          /* RESET DRV */

void retrochips_sc499_tick(RetrochipsSc499 *c, uint64_t us);
uint64_t retrochips_sc499_us(const RetrochipsSc499 *c);

uint8_t retrochips_sc499_read(RetrochipsSc499 *c, int port);
void retrochips_sc499_write(RetrochipsSc499 *c, int port, uint8_t val);

int retrochips_sc499_irq(RetrochipsSc499 *c);     /* IRQ level when driven */
int retrochips_sc499_irq_oe(RetrochipsSc499 *c);  /* IRQ driven (IEN set) */
int retrochips_sc499_drq(RetrochipsSc499 *c);     /* DRQ */

int retrochips_sc499_dack_read(RetrochipsSc499 *c, int tc, uint8_t *byte);
int retrochips_sc499_dack_write(RetrochipsSc499 *c, uint8_t byte, int tc);

int retrochips_sc499_drive_command(RetrochipsSc499 *c, uint8_t *cmd);
int retrochips_sc499_drive_wants_response(RetrochipsSc499 *c);
void retrochips_sc499_drive_respond(RetrochipsSc499 *c, int code);
int retrochips_sc499_drive_put(RetrochipsSc499 *c, const uint8_t *buf, int n);
int retrochips_sc499_drive_get(RetrochipsSc499 *c, uint8_t *buf, int max);
void retrochips_sc499_drive_set(RetrochipsSc499 *c, int cart_in, int wprot, int at_bot);
int retrochips_sc499_drive_reset(RetrochipsSc499 *c);

#ifdef __cplusplus
}
#endif
#endif
