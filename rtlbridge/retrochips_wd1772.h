/*
 * retrochips_wd1772.h - the retrochips WD1772 / WD1770 floppy disk
 * controller (rtl/wd1772/wd1772.sv), verilated, as a C object an emulator
 * can drive, with up to four drives that serve sector images through the
 * chip's own drive pins.
 *
 * ONE TICK IS ONE PERIOD OF THE CLK PIN, 8 MHz on every machine the data
 * sheet allows (p. 44: "8 MHZ +- 1%"). The model has no clock of its own;
 * the host says how many CLK periods have passed. Register accesses take
 * no tick: a host that wants the data sheet's "a register written cannot
 * be read for 16 us" (p. 71) keeps that itself.
 *
 * REGISTERS (p. 47): 0 status (read) / command (write), 1 track, 2 sector,
 * 3 data. A read of 0 resets INTRQ and a read of 3 resets DRQ, a write of
 * 0 resets INTRQ and a write of 3 resets DRQ, as on the part. _peek()
 * reads a register with no side effect (a debugger's view).
 *
 * DRIVES. The chip's drive pins (STEP, DIRC, MO, WG, WD out; RD, IP,
 * TR00, WPRT in) connect to the drive the HOST has selected with
 * _select(): on an Atari ST that is the YM2149's port A, on an Archimedes
 * a latch -- machine glue, not this chip. A drive turns at 300 rpm while
 * MO is high, gives an index pulse of 2 ms per revolution, steps its head
 * on STEP and reports TR00 at cylinder 0. Its tracks are built from the
 * host's image in the data sheet's recommended format (pp. 58-60), with
 * the CRC computed by the library; what the chip WRITES is decoded back
 * and every sector found with a good CRC is copied into the image, so a
 * Write Sector, a Write Track (format) with the image's geometry, and
 * anything else that leaves sectors the image can hold, reach the image.
 * An image is cylinders x heads x sectors, in that order, each sector
 * 128 << len_code bytes, numbered from `first_sector`; the library
 * keeps a pointer to it and the host owns it.
 *
 * DDEN: an image says whether it is MFM or FM, and the library drives the
 * chip's /DDEN to match while that drive is selected (on an ST /DDEN is
 * tied low: MFM only). _set_dden() overrides it with no drive selected.
 *
 * RAW PINS. With no drive selected (_select(r, -1, 0)), the host drives
 * RD, IP, TR00 and WPRT itself with _set_drive_pins() and reads STEP,
 * DIRC, MO, WG and WD with _drive_pins(): a host with its own flux-level
 * drive (an IPF or SCP image) uses that.
 *
 * COST, measured by test_wd1772 on this VM while other jobs shared it:
 * 100-110 ns a CLK tick reading a sector with a drive attached, so 0.8-0.9
 * s of CPU per emulated second at 8 MHz. The chip does nothing between ticks
 * and a host may tick in bursts, but DRQ comes every 32 us (256 ticks) in
 * MFM, so a host serving DRQ by polling must not run bursts longer than
 * that while a data transfer is in progress; _tick_until() stops at the
 * first DRQ or INTRQ for that reason.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_WD1772_H
#define RETROCHIPS_WD1772_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsWd1772 RetrochipsWd1772;

/* which part: the stepping rates differ (p. 48), nothing else */
enum { RETROCHIPS_WD1772 = 0, RETROCHIPS_WD1770 = 1 };

enum {
    RETROCHIPS_WD1772_STATUS = 0, RETROCHIPS_WD1772_COMMAND = 0,
    RETROCHIPS_WD1772_TRACK = 1, RETROCHIPS_WD1772_SECTOR = 2,
    RETROCHIPS_WD1772_DATA = 3,
};

/* bits of _drive_pins() */
enum {
    RETROCHIPS_WD1772_STEP = 1, RETROCHIPS_WD1772_DIRC = 2,
    RETROCHIPS_WD1772_MO = 4, RETROCHIPS_WD1772_WG = 8, RETROCHIPS_WD1772_WD = 16,
};

RetrochipsWd1772 *retrochips_wd1772_new(int part);   /* a chip after /MR */
void retrochips_wd1772_free(RetrochipsWd1772 *r);
void retrochips_wd1772_reset(RetrochipsWd1772 *r);    /* pulse /MR */

/* n periods of CLK */
void retrochips_wd1772_tick(RetrochipsWd1772 *r, uint64_t n);
/* up to n ticks, stopping after the tick on which DRQ or INTRQ is high;
 * returns the ticks run */
uint64_t retrochips_wd1772_tick_until(RetrochipsWd1772 *r, uint64_t n);
uint64_t retrochips_wd1772_ticks(const RetrochipsWd1772 *r);

/* register access, no tick */
void retrochips_wd1772_write(RetrochipsWd1772 *r, int reg, uint8_t val);
uint8_t retrochips_wd1772_read(RetrochipsWd1772 *r, int reg);
uint8_t retrochips_wd1772_peek(RetrochipsWd1772 *r, int reg);
int retrochips_wd1772_drq(RetrochipsWd1772 *r);
int retrochips_wd1772_intrq(RetrochipsWd1772 *r);

/*
 * Drives 0..3. insert: the image (cyls * heads * spt sectors of
 * 128 << len_code bytes, sector numbers first_sector..), its density
 * (mfm 1 = MFM, 0 = FM) and the write-protect tab. Returns 0, or -1 if
 * the geometry does not fit a track (6250 bytes MFM, 3125 FM, in the
 * recommended format with its gaps) or the drive number is out of range.
 */
int retrochips_wd1772_insert(RetrochipsWd1772 *r, int drive, uint8_t *image,
                             int cyls, int heads, int spt, int len_code,
                             int first_sector, int mfm, int wprot);
void retrochips_wd1772_eject(RetrochipsWd1772 *r, int drive);
/* the drive and side the machine's glue selects; drive -1 = none */
void retrochips_wd1772_select(RetrochipsWd1772 *r, int drive, int side);
int retrochips_wd1772_cylinder(RetrochipsWd1772 *r, int drive);
/* sectors copied back into the image so far */
uint64_t retrochips_wd1772_sectors_written(RetrochipsWd1772 *r, int drive);

/* raw pins (no drive selected) */
void retrochips_wd1772_set_drive_pins(RetrochipsWd1772 *r, int rd_n, int ip_n,
                                      int tr00_n, int wprt_n);
void retrochips_wd1772_set_dden(RetrochipsWd1772 *r, int dden_n);
int retrochips_wd1772_drive_pins(RetrochipsWd1772 *r);

#ifdef __cplusplus
}
#endif
#endif
