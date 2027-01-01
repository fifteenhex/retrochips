/*
 * retrochips_i82072.h - the retrochips Intel 82072 floppy disk controller
 * (rtl/i82072/), verilated, with up to four floppy drives on its pins, as a
 * C object an emulator can drive.
 *
 * TIME IS THE HOST'S, IN 24 MHz OSCILLATOR PERIODS (41.67 ns): every
 * timing of the part is a count of them (data sheet 290122-002 p. 3-37).
 * retrochips_i82072_tick() advances n; a register access and a DMA byte
 * are themselves periods (one, and three), counted by
 * retrochips_i82072_clks(). A host converts its own time as n = ns * 24 /
 * 1000.
 *
 * Registers: `a0` 0 reads the Main Status Register and writes the Data Rate
 * Select Register; 1 is the data port (FIFO, command and result bytes;
 * Table 1 p. 3-33). On a Sun-3/80 these are the FDC's status and data
 * bytes (Linux asm/sun3xflop.h).
 *
 * DMA: the chip's own port. retrochips_i82072_dma() moves bytes while DRQ
 * is up, one /DACK cycle each, raising TC with the last byte of the call
 * when `tc` is set, and returns how many moved; it ticks while it waits
 * for DRQ, up to max_clks. A machine's pseudo-DMA (the Sun-3/80's
 * interrupt-driven byte loop) is the non-DMA mode: read and write a0 = 1
 * while the MSR says RQM. retrochips_i82072_set_tc() holds the TC pin
 * for a machine that drives it itself (the Sun-3/80's FCR).
 *
 * THE DRIVES are the host's disk images behind real MFM: when the head
 * arrives on a track the library asks the host for that track's sectors
 * (read_sector, once per sector; a nonzero return leaves the sector out),
 * encodes them into flux transitions with System 34 gaps and CRCs (System
 * 3740 FM for a `fm` disk), and turns the track under the head at the
 * image's rate and rpm. What the
 * controller writes is spliced into the track, decoded, and every sector
 * that reads back with a good CRC goes to write_sector. A FORMAT replaces
 * the track; its sectors reach write_sector the same way.
 *
 * COST: test_i82072 prints it: 145 to 514 ns per period on this VM
 * (shared, so the upper figure was at a load average of 24), 3.5 to 12
 * times slower than real time. A track turns once per 4.8 million periods
 * at 300 rpm, so finding a sector costs up to that many ticks; an 82072
 * has no real-time content beyond the disk's rotation, so a host can run
 * it in bursts, faster than real time, while a command is in progress.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_I82072_H
#define RETROCHIPS_I82072_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsI82072 RetrochipsI82072;

/* A disk: its geometry, and the rate it was written at (the DSR's
 * DRATESEL: 0 500 kbit/s, 1 300 kbit/s, 2 250 kbit/s, 3 1 Mbit/s). */
typedef struct {
    int cylinders, heads;
    int sectors;               /* per track, numbered from first_sector */
    int first_sector;
    int size_code;             /* N: 128 << N bytes a sector */
    int rate;
    int rpm;                   /* 300 or 360 */
    int fm;                    /* nonzero: single density (FM, Figure 13); the cells are twice as
                                * long as `rate` says (Table 4: FM runs at half the MFM rate),
                                * and the host's commands must have MFM = 0. Zero (a struct
                                * initialised without it) is MFM. */
} RetrochipsI82072Geometry;

typedef struct {
    /* fill buf (len bytes); return 0, or nonzero for a sector that is not there */
    int (*read_sector)(void *opaque, int drive, int cyl, int head, int sector,
                       uint8_t *buf, int len);
    void (*write_sector)(void *opaque, int drive, int cyl, int head, int sector,
                         const uint8_t *buf, int len);
} RetrochipsI82072Host;

RetrochipsI82072 *retrochips_i82072_new(void);
void retrochips_i82072_free(RetrochipsI82072 *c);
void retrochips_i82072_reset(RetrochipsI82072 *c);       /* the RESET pin */

void retrochips_i82072_tick(RetrochipsI82072 *c, uint64_t periods);
uint64_t retrochips_i82072_clks(const RetrochipsI82072 *c);

uint8_t retrochips_i82072_read(RetrochipsI82072 *c, int a0);
void retrochips_i82072_write(RetrochipsI82072 *c, int a0, uint8_t val);

int retrochips_i82072_irq(RetrochipsI82072 *c);          /* INT */
int retrochips_i82072_drq(RetrochipsI82072 *c);          /* DRQ */
void retrochips_i82072_set_tc(RetrochipsI82072 *c, int level);

/* to_mem = 1: out of the chip (a read). Returns bytes moved. */
int retrochips_i82072_dma(RetrochipsI82072 *c, int to_mem, uint8_t *buf, int n, int tc,
                          uint32_t max_clks);

/* drive 0..3 */
void retrochips_i82072_insert(RetrochipsI82072 *c, int drive, const RetrochipsI82072Geometry *g,
                              const RetrochipsI82072Host *h, void *opaque);
void retrochips_i82072_eject(RetrochipsI82072 *c, int drive);
void retrochips_i82072_write_protect(RetrochipsI82072 *c, int drive, int wp);
int retrochips_i82072_cylinder(const RetrochipsI82072 *c, int drive);   /* where the head is */

/* The drive-side outputs as they stand: bits 1..0 DS1 DS0, 2 HDSEL,
 * 3 MOTOR, 4 HDL, 5 STEP, 6 DIR, 7 WE, 8 MFM, 9 VCO/LD. */
uint32_t retrochips_i82072_pins(const RetrochipsI82072 *c);

#ifdef __cplusplus
}
#endif
#endif
