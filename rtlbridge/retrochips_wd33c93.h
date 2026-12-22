/*
 * retrochips_wd33c93.h - the retrochips WD33C93A / WD33C93B SCSI Bus
 * Interface Controller (rtl/wd33c93/), verilated with a SCSI target on
 * its bus (wd33c93_scsi_bus.sv), as a C object an emulator can drive.
 *
 * TIME IS THE HOST'S, IN THE CHIP'S CLK CYCLES. retrochips_wd33c93_tick()
 * advances n CLKs (14.3 MHz on an A3000, 7.1 MHz on an A2091, 10 MHz on
 * an MVME147, 20 MHz on an Indy); every SCSI timing and the selection
 * time-out count them, through the divisor the Own ID register's FS bits
 * chose at the last Reset command. Each CLK is two model clocks: the
 * chip's own step, and one on which a register access or a DMA byte can
 * land.
 *
 * Register access: the chip has two addresses (indirect addressing, data
 * sheet p.10): a0 = 0 is the Address register (write) and Auxiliary
 * Status (read), the "SASR" of Linux's drivers; a0 = 1 is the register
 * the Address register points at, "SCMD", which auto-increments except at
 * Auxiliary Status, Data and Command. One CLK each.
 *
 * DMA: the chip's own DRQ and /DACK. retrochips_wd33c93_dma() is a DMA
 * controller's side: it moves a byte for each DRQ, ticking CLK while DRQ
 * is not asserted, until n bytes have moved, INTRQ is asserted, or
 * max_clks CLKs have passed; it returns the bytes moved. Single-byte DMA
 * mode (Control 0x80) gives one byte per CLK at most, burst (0x20) one
 * per model clock. A machine's DMA engine (the A3000's Super DMAC, the
 * A2091's DMAC, the MVME147's PCC) is the machine's model's business.
 *
 * THE OTHER END OF THE CABLE is the RTL SCSI target
 * (rtl/scsi/scsi_target.sv) answering the IDs in a mask, with the host's
 * callbacks behind it: a command (its CDB) in, a response (direction,
 * length, status) out, and the data bytes either way. The WD33C93 has no
 * RST pin: a host that resets the bus pulls RST itself
 * (retrochips_wd33c93_set_pull), as the MVME147's PCC does.
 *
 * COST: test_wd33c93 prints the ns per CLK measured on this VM. A SCSI bus
 * has no real-time content: run the model only while a command is in
 * progress, as fast as it goes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_WD33C93_H
#define RETROCHIPS_WD33C93_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsWd33c93 RetrochipsWd33c93;

enum {
    RETROCHIPS_WD33C93A = 0,
    RETROCHIPS_WD33C93B = 1,
};

/*
 * The target's host. command() is called once per command, with the CDB
 * (cdb_len bytes) and must set *dir (0 no data, 1 DATA IN to the
 * initiator, 2 DATA OUT from it), *len (bytes) and *status (0 GOOD,
 * 2 CHECK CONDITION). data_in() is asked for the next DATA IN byte and
 * returns 0 if it has none yet; data_out() is given each DATA OUT byte.
 */
typedef struct {
    void (*command)(void *opaque, int id, int lun, const uint8_t *cdb, int cdb_len,
                    int *dir, uint32_t *len, uint8_t *status);
    int (*data_in)(void *opaque, uint8_t *byte);
    void (*data_out)(void *opaque, uint8_t byte);
} RetrochipsWd33c93Host;

RetrochipsWd33c93 *retrochips_wd33c93_new(int variant);
void retrochips_wd33c93_free(RetrochipsWd33c93 *w);
/* power-on: every register zero, then as after /MR */
void retrochips_wd33c93_reset(RetrochipsWd33c93 *w);
/* /MR: the hardware reset (p.24: registers 01-15 kept), held one CLK */
void retrochips_wd33c93_mr(RetrochipsWd33c93 *w);

/* Targets answer the IDs set in id_mask; h may be NULL for none. */
void retrochips_wd33c93_set_target(RetrochipsWd33c93 *w, uint8_t id_mask,
                                   const RetrochipsWd33c93Host *h, void *opaque);

void retrochips_wd33c93_tick(RetrochipsWd33c93 *w, uint64_t clks);
uint64_t retrochips_wd33c93_clks(const RetrochipsWd33c93 *w);

uint8_t retrochips_wd33c93_read(RetrochipsWd33c93 *w, int a0);
void retrochips_wd33c93_write(RetrochipsWd33c93 *w, int a0, uint8_t val);

int retrochips_wd33c93_irq(RetrochipsWd33c93 *w);   /* INTRQ */
int retrochips_wd33c93_drq(RetrochipsWd33c93 *w);   /* DRQ asserted */

/* to_mem = 1: out of the chip (a SCSI read). Returns bytes moved. */
int retrochips_wd33c93_dma(RetrochipsWd33c93 *w, int to_mem, uint8_t *buf, int n,
                           uint32_t max_clks);

/*
 * The cable: lines the host itself pulls (asserts), and the lines as
 * they stand (asserted = 1). Bit order, high to low: DB7..0, DBP, BSY,
 * SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST.
 */
void retrochips_wd33c93_set_pull(RetrochipsWd33c93 *w, uint32_t pull);
uint32_t retrochips_wd33c93_lines(RetrochipsWd33c93 *w);

#ifdef __cplusplus
}
#endif
#endif
