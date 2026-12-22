/*
 * retrochips_ncr5380.h - the retrochips NCR 5380 / 53C80
 * (rtl/ncr5380/), verilated with a SCSI target on its bus
 * (ncr5380_scsi_bus.sv), as a C object an emulator can drive.
 *
 * TIME IS THE HOST'S, IN MODEL CLOCKS. The 5380 has no clock (its delays
 * are gate delays); the model counts its three delays -- the 400 ns bus
 * free filter, the 400 ns settle before a selection or a loss of BSY is
 * believed, the 60 ns data set-up before a target REQ -- in model clocks
 * taken as 13 ns (77 MHz: 32, 32 and 5 clocks). retrochips_ncr5380_tick()
 * advances n of them; at 13 ns each, a host converts its own time as
 * n = ns / 13. A register access and a DMA byte are themselves clocks
 * (one, and four), counted by retrochips_ncr5380_clks().
 *
 * Register access: `reg` is A2..A0, 0..7; reads and writes are the two
 * register maps of the data sheet (SP-1051 p. 10). A read of 7 clears
 * the interrupt, as on the part.
 *
 * DMA: the chip's own port. retrochips_ncr5380_dma() moves bytes while
 * DRQ is up, one /DACK cycle each (/DACK, the strobe, /DACK released),
 * with /EOP on the last byte of the call when `eop` is set, and returns
 * how many moved; it ticks while it waits for DRQ, up to max_clks. A
 * machine's pseudo-DMA (a Mac's, a Sun-3's) is a host calling this with
 * n = 1 for each processor access to its DMA window.
 *
 * THE OTHER END OF THE CABLE is the RTL SCSI target (rtl/scsi/scsi_target.sv)
 * answering the IDs in a mask, with the host's callbacks behind it, as in
 * retrochips_esp.h. Nothing else is on the bus unless the host pulls
 * lines itself (retrochips_ncr5380_set_pull).
 *
 * COST: 330-490 ns per model clock on this VM (test_ncr5380 prints it;
 * measured at a load average of 61 on 12 cores, so an upper figure):
 * 25 to 40 times slower than the 13 ns a clock stands for. A 5380 has
 * no real-time content: tick it only while a command is in progress or
 * the driver is polling, as fast as it goes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_NCR5380_H
#define RETROCHIPS_NCR5380_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsNcr5380 RetrochipsNcr5380;

enum {
    RETROCHIPS_NCR5380 = 0,   /* the NMOS 5380 */
    RETROCHIPS_NCR53C80 = 1,  /* the CMOS 53C80: Last Byte Sent, no ACK after EOP */
};

/* as RetrochipsEspHost in retrochips_esp.h */
typedef struct {
    void (*command)(void *opaque, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status);
    int (*data_in)(void *opaque, uint8_t *byte);
    void (*data_out)(void *opaque, uint8_t byte);
} RetrochipsNcr5380Host;

RetrochipsNcr5380 *retrochips_ncr5380_new(int variant);
void retrochips_ncr5380_free(RetrochipsNcr5380 *c);
void retrochips_ncr5380_reset(RetrochipsNcr5380 *c);        /* /RESET */

void retrochips_ncr5380_set_target(RetrochipsNcr5380 *c, uint8_t id_mask,
                                   const RetrochipsNcr5380Host *h, void *opaque);

void retrochips_ncr5380_tick(RetrochipsNcr5380 *c, uint64_t clks);
uint64_t retrochips_ncr5380_clks(const RetrochipsNcr5380 *c);

uint8_t retrochips_ncr5380_read(RetrochipsNcr5380 *c, int reg);
void retrochips_ncr5380_write(RetrochipsNcr5380 *c, int reg, uint8_t val);

int retrochips_ncr5380_irq(RetrochipsNcr5380 *c);     /* IRQ */
int retrochips_ncr5380_drq(RetrochipsNcr5380 *c);     /* DRQ */
int retrochips_ncr5380_ready(RetrochipsNcr5380 *c);   /* READY (block mode) */

/* to_mem = 1: out of the chip (a receive). Returns bytes moved. */
int retrochips_ncr5380_dma(RetrochipsNcr5380 *c, int to_mem, uint8_t *buf, int n,
                           int eop, uint32_t max_clks);

/*
 * The cable: lines the host itself pulls (asserts), and the lines as
 * they stand (asserted = 1). Bit order, high to low: DB7..0, DBP, BSY,
 * SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST.
 */
void retrochips_ncr5380_set_pull(RetrochipsNcr5380 *c, uint32_t pull);
uint32_t retrochips_ncr5380_lines(RetrochipsNcr5380 *c);

#ifdef __cplusplus
}
#endif
#endif
