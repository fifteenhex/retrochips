/*
 * retrochips_omti8621.h - the retrochips SMS OMTI 8621 Winchester/floppy
 * controller board (rtl/omti8621/), its fixed-disk AT-bus interface
 * verilated, as a C object an emulator can drive.
 *
 * WHAT IS MODELLED is the board as its driver sees it: the four I/O ports
 * (port 0 data / command / status byte, 1 STATUS read and RESET write, 2
 * CONFIGURATION read and SELECT write, 3 MASK write), the command, data
 * and status phases with the REQ handshake, IREQ and IRQ14 (MASK bit 1),
 * DREQ and the DMA request line (MASK bit 0). The board's own processor
 * and firmware are NOT: each command goes to the host's callbacks, which
 * carry it out against a disk image -- the same callbacks as
 * RetrochipsNcr5380Host and RetrochipsEspHost, so one disk service can
 * serve a SCSI chip and this board. The floppy section (a 765 at
 * $3F0/$370) is not here.
 *
 * TIME IS THE HOST'S, IN MODEL CLOCKS, and a model clock stands for one
 * microsecond of the board (the RTL's tick is tied high): selection takes
 * 2 of them before C/D, REQ is off for 1 after each byte or word, and a
 * software reset (a write to port 1) ignores SELECT for 100, the
 * reference's 100 us. retrochips_omti8621_tick() advances n clocks; every
 * register access and every DMA word is one clock, counted by
 * retrochips_omti8621_clks().
 *
 * The controller side is served on every clock: command() is called once
 * per command, with the CDB (6 bytes, or 10 for COPY $20), and answers
 * with a direction (0 none, 1 data to the host, 2 data from it), a length
 * in bytes and the status byte (bit 1 error; bit 5 is replaced by the
 * command's LUN, CDB byte 1 bit 5); data_in() is asked for each byte to
 * the host and returns 0 while it has none yet, data_out() is given each
 * byte from it. id and lun are both the drive, CDB byte 1 bit 5. reset()
 * (may be NULL) is called when the driver writes port 1 mid-command:
 * forget the command.
 *
 * DATA: a word access to port 0 carries byte 0 of the stream in bits
 * 7..0 and byte 1 in 15..8, as on the AT bus (reference p. 4-2). A 68k
 * machine whose bus interface swaps the byte lanes (the Apollo's does)
 * swaps the value it gets. A byte read of port 0 in the data phase takes
 * one byte (unverified on the board).
 *
 * COST: test_omti8621 prints it, per clock, on this VM (an upper figure:
 * other jobs share the machine). A 1056-byte sector is 528 word reads
 * plus a few dozen clocks of handshake.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_OMTI8621_H
#define RETROCHIPS_OMTI8621_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsOmti8621 RetrochipsOmti8621;

typedef struct {
    void (*command)(void *opaque, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status);
    int (*data_in)(void *opaque, uint8_t *byte);
    void (*data_out)(void *opaque, uint8_t byte);
    void (*reset)(void *opaque);
} RetrochipsOmti8621Host;

/* the STATUS port (port 1) bits (reference p. 4-2) */
enum {
    RETROCHIPS_OMTI8621_REQ  = 0x01,
    RETROCHIPS_OMTI8621_IO   = 0x02,   /* 1: to the host */
    RETROCHIPS_OMTI8621_CD   = 0x04,   /* 1: a command or status byte */
    RETROCHIPS_OMTI8621_BSY  = 0x08,
    RETROCHIPS_OMTI8621_DREQ = 0x10,
    RETROCHIPS_OMTI8621_IREQ = 0x20,
};

/* jumpers: what the CONFIGURATION port (2) reads */
RetrochipsOmti8621 *retrochips_omti8621_new(uint8_t jumpers);
void retrochips_omti8621_free(RetrochipsOmti8621 *c);
void retrochips_omti8621_reset(RetrochipsOmti8621 *c);       /* RESET DRV */
void retrochips_omti8621_set_jumpers(RetrochipsOmti8621 *c, uint8_t jumpers);
void retrochips_omti8621_set_host(RetrochipsOmti8621 *c, const RetrochipsOmti8621Host *h,
                                  void *opaque);

void retrochips_omti8621_tick(RetrochipsOmti8621 *c, uint64_t clks);
uint64_t retrochips_omti8621_clks(const RetrochipsOmti8621 *c);

/* byte accesses to ports 0..3; port 3 reads 0xff (not answered) */
uint8_t retrochips_omti8621_read(RetrochipsOmti8621 *c, int port);
void retrochips_omti8621_write(RetrochipsOmti8621 *c, int port, uint8_t v);
/* word accesses to port 0 (-I/O CS16) */
uint16_t retrochips_omti8621_read16(RetrochipsOmti8621 *c);
void retrochips_omti8621_write16(RetrochipsOmti8621 *c, uint16_t v);
/* -DACK cycles: a word each, taken only while DRQ is up */
uint16_t retrochips_omti8621_dma_read(RetrochipsOmti8621 *c);
void retrochips_omti8621_dma_write(RetrochipsOmti8621 *c, uint16_t v);

int retrochips_omti8621_irq(RetrochipsOmti8621 *c);    /* IRQ14 */
int retrochips_omti8621_drq(RetrochipsOmti8621 *c);    /* the DMA request */
int retrochips_omti8621_busy(RetrochipsOmti8621 *c);   /* BSY */

#ifdef __cplusplus
}
#endif
#endif
