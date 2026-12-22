/*
 * retrochips_ncr53c710.h - the retrochips NCR 53C710 SCSI I/O processor
 * (rtl/ncr53c710/ncr53c710.sv), verilated, as a C object an emulator can
 * drive.
 *
 * ONE TICK IS ONE CLOCK OF THE MODEL, and the model is run with SCLK and
 * BCLK on every tick: the host decides what a tick is worth. The SCSI
 * core clock is SCLK divided by DCNTL CF (1, 1.5, 2 or 3), so with the
 * reset value (CF = 00, SCLK/2) and a 50 MHz SCLK one tick is 20 ns and
 * the chip's 250 ms timer is 6,250,000 SCSI core clocks, 12,500,000
 * ticks. A register access is one tick; retrochips_ncr53c710_ticks() counts
 * every tick, accesses included.
 *
 * REGISTERS are addressed by their LITTLE-ENDIAN address (data manual
 * table 4-1), lane = address & 3. A big-endian host (the 68040 of the
 * Amiga A4000T/A4091 and the MVME16x) sees register X at byte offset
 * X ^ 3 and longwords unchanged (p. 2-6), so it calls read8(addr ^ 3)
 * for a byte and read32(addr & ~3) for a longword.
 *
 * MEMORY. The chip is a bus master: its cycles are answered by the
 * host's callbacks, on the tick the chip makes them. A callback moves
 * `size` (1, 2 or 4) bytes at `addr` as ONE NUMBER in the byte order the
 * chip is set to (big endian unless set_little_endian): a big-endian
 * host reads them the way its own CPU would. Returning nonzero ends the
 * cycle with a bus error (DSTAT BF). Addresses in the window given to
 * set_self_window() are the chip's own registers (its CS/ decoded on its
 * own cycle, data manual p. 5-17), not passed to the host.
 *
 * THE SCSI BUS, two variants:
 *   RETROCHIPS_NCR53C710_TARGET: the chip and rtl/scsi/scsi_target.sv on
 *     one bus, the target answering the IDs in `target_ids`, its commands
 *     carried out by the host's disk callback. A command callback fills
 *     in the direction, length, status and the data (DATA IN: the bytes
 *     to send; DATA OUT: a buffer the bytes are put in, then the done
 *     callback is called).
 *   RETROCHIPS_NCR53C710_RAW: the chip alone; the host owns the cable:
 *     set_bus() gives what every other device pulls, get_pulls() what the
 *     chip pulls. A line is asserted if anyone pulls it.
 *   Line bits, both: DB7..0 = 17..10, DBP 9, BSY 8, SEL 7, ATN 6, REQ 5,
 *   ACK 4, C/D 3, I/O 2, MSG 1, RST 0; 1 = pulled (asserted).
 *
 * COST, measured on this VM by test_ncr53c710 (which prints it) with the
 * VM's load average near 40 on 12 cores, over five runs: 230 to 440 ns a
 * tick for the TARGET variant with the SCRIPTS processor and a SCSI
 * command running, 160 to 340 ns for RAW idle; the low figures are the
 * best estimate of an unloaded host. At 20 ns a tick (a 50 MHz SCLK)
 * that is roughly 10 times slower than the real chip.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_NCR53C710_H
#define RETROCHIPS_NCR53C710_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsNcr53c710 RetrochipsNcr53c710;

enum {
    RETROCHIPS_NCR53C710_RAW = 0,
    RETROCHIPS_NCR53C710_TARGET = 1,
};

typedef int (*RetrochipsNcr53c710MemRead)(void *opaque, uint32_t addr, int size, uint32_t *val);
typedef int (*RetrochipsNcr53c710MemWrite)(void *opaque, uint32_t addr, int size, uint32_t val);

typedef struct {
    /* from the target */
    int id, lun;
    uint8_t cdb[16];
    int cdb_len;
    /* filled in by the host's command callback */
    int dir;                /* 0 no data, 1 DATA IN (to the chip), 2 DATA OUT */
    uint32_t len;
    uint8_t status;         /* 0 GOOD, 2 CHECK CONDITION, ... */
    uint8_t *data;          /* DATA IN: len bytes to send; DATA OUT: len bytes of room */
} RetrochipsNcr53c710Cmd;
typedef void (*RetrochipsNcr53c710CmdFn)(void *opaque, RetrochipsNcr53c710Cmd *cmd);
/* DATA OUT complete: cmd->data holds the bytes */
typedef void (*RetrochipsNcr53c710DoneFn)(void *opaque, RetrochipsNcr53c710Cmd *cmd);

RetrochipsNcr53c710 *retrochips_ncr53c710_new(int variant);
void retrochips_ncr53c710_free(RetrochipsNcr53c710 *c);
void retrochips_ncr53c710_reset(RetrochipsNcr53c710 *c);    /* RESET/, 4 ticks */

void retrochips_ncr53c710_set_memory(RetrochipsNcr53c710 *c, void *opaque,
                                  RetrochipsNcr53c710MemRead rd, RetrochipsNcr53c710MemWrite wr);
void retrochips_ncr53c710_set_little_endian(RetrochipsNcr53c710 *c, int little);  /* BIG_LIT/ */
void retrochips_ncr53c710_set_self_window(RetrochipsNcr53c710 *c, uint32_t base); /* 64 bytes */

void retrochips_ncr53c710_tick(RetrochipsNcr53c710 *c, uint64_t n);
uint64_t retrochips_ncr53c710_ticks(const RetrochipsNcr53c710 *c);

uint8_t retrochips_ncr53c710_read8(RetrochipsNcr53c710 *c, int addr);          /* one tick */
void retrochips_ncr53c710_write8(RetrochipsNcr53c710 *c, int addr, uint8_t v);  /* one tick */
uint32_t retrochips_ncr53c710_read32(RetrochipsNcr53c710 *c, int addr);        /* one tick */
void retrochips_ncr53c710_write32(RetrochipsNcr53c710 *c, int addr, uint32_t v);/* one tick */
uint8_t retrochips_ncr53c710_peek8(RetrochipsNcr53c710 *c, int addr);          /* no tick, no side effect */

int retrochips_ncr53c710_irq(RetrochipsNcr53c710 *c);          /* 1 = IRQ/ asserted */

/* TARGET variant */
void retrochips_ncr53c710_set_target(RetrochipsNcr53c710 *c, uint8_t target_ids, void *opaque,
                                  RetrochipsNcr53c710CmdFn cmd, RetrochipsNcr53c710DoneFn done);
/* RAW variant: the other devices' pulls and the chip's own. The TARGET
 * variant also takes `others`, as a third device on its bus; its
 * get_pulls() is 0 (the chip's pulls are inside the bus model), and
 * get_lines() gives the bus as it stands in either variant. */
void retrochips_ncr53c710_set_bus(RetrochipsNcr53c710 *c, uint32_t others);
uint32_t retrochips_ncr53c710_get_pulls(RetrochipsNcr53c710 *c);
uint32_t retrochips_ncr53c710_get_lines(RetrochipsNcr53c710 *c); /* everyone's, 1 = asserted */

#ifdef __cplusplus
}
#endif
#endif
