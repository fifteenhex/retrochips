/*
 * retrochips_esp.h - the retrochips NCR 53C96 (rtl/esp53c96/), verilated
 * with a SCSI target on its bus (esp53c96_scsi_bus.sv), as a C object an
 * emulator can drive.
 *
 * TIME IS THE HOST'S, IN THE CHIP'S CLK CYCLES. retrochips_esp_tick()
 * advances n CLKs; every SCSI timing and the selection time-out count
 * them (16.5 MHz on a Quadra 800). Each CLK is two model clocks: the
 * chip's own step, and one on which a DMA transfer or a register access
 * can land (the chip takes neither on a CLK step).
 *
 * Register access: one CLK each, the access landing between two of the
 * chip's steps -- a processor cannot write the chip faster than that,
 * and the chip's two-deep command stack assumes so. `reg` is the chip's
 * register number 0..15 (A3..A0 on the part; a Quadra puts it on A7..A4).
 *
 * Four variants, two ways to move DMA data:
 *   RETROCHIPS_ESP_DACK  the chip's own DMA port: retrochips_esp_dma()
 *                        moves bytes while DREQ allows, one /DACK cycle
 *                        (one or two bytes) per model clock, without
 *                        advancing CLK; it returns how many moved, and the
 *                        host ticks CLK to let the chip go on.
 *   RETROCHIPS_ESP_PDMA  a held-access window in front of the DMA port,
 *                        as the Quadra IOSB's at $5001 0100:
 *                        retrochips_esp_pdma() makes one processor access
 *                        (byte, word, long), ticking CLK while it waits for
 *                        DREQ, and ends it with a bus error when the chip
 *                        has stopped.
 *
 *   RETROCHIPS_ESP_53C90   the chip built as the NCR 53C90 (Sun-3/80,
 *   RETROCHIPS_ESP_53C90A  SPARCstation 1) or the 53C90A/B (SPARCstation 2,
 *                          NeXT): the bare DMA port as RETROCHIPS_ESP_DACK,
 *                          eight bits wide, so retrochips_esp_dma() moves
 *                          one byte per /DACK cycle; the register and
 *                          command set of that part (doc/esp53c90.md);
 *                          and RESETO (retrochips_esp_reseto()).
 *
 * THE OTHER END OF THE CABLE is the RTL SCSI target (rtl/scsi/scsi_target.sv)
 * answering the IDs in a mask, with the host's callbacks behind it: a
 * command (its CDB) in, a response (direction, length, status) out, and
 * the data bytes either way. Nothing else is on the bus unless the host
 * pulls lines itself (retrochips_esp_set_pull).
 *
 * COST: about 600 ns per CLK on this VM (test_esp prints it), ten cores
 * at 16.5 MHz. A SCSI bus has no real-time content: run the model only
 * while a command is in progress, as fast as it goes. The 53C90 and
 * 53C90A variants cost the same as RETROCHIPS_ESP_DACK measured side by
 * side (1605, 1510 and 1560 ns per CLK in one run of test_esp, on a VM
 * at load 23 on 12 cores; the 600 ns above was measured unloaded).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_ESP_H
#define RETROCHIPS_ESP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsEsp RetrochipsEsp;

enum {
    RETROCHIPS_ESP_DACK = 0,
    RETROCHIPS_ESP_PDMA = 1,
    RETROCHIPS_ESP_53C90 = 2,
    RETROCHIPS_ESP_53C90A = 3,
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
} RetrochipsEspHost;

RetrochipsEsp *retrochips_esp_new(int variant);
void retrochips_esp_free(RetrochipsEsp *e);
void retrochips_esp_reset(RetrochipsEsp *e);

/* Targets answer the IDs set in id_mask; h may be NULL for none. */
void retrochips_esp_set_target(RetrochipsEsp *e, uint8_t id_mask,
                               const RetrochipsEspHost *h, void *opaque);

void retrochips_esp_tick(RetrochipsEsp *e, uint64_t clks);
uint64_t retrochips_esp_clks(const RetrochipsEsp *e);

uint8_t retrochips_esp_read(RetrochipsEsp *e, int reg);
void retrochips_esp_write(RetrochipsEsp *e, int reg, uint8_t val);

int retrochips_esp_irq(RetrochipsEsp *e);   /* /INT asserted */
int retrochips_esp_drq(RetrochipsEsp *e);   /* DREQ */
/* 53C90 and 53C90A: RESETO's watchdog half -- high for T2 every T1 while
 * a SCSI reset interrupt goes unserviced (the pin ORs in the chip's
 * RESET). Always 0 on the other variants, which have no RESETO. */
int retrochips_esp_reseto(RetrochipsEsp *e);

/* RETROCHIPS_ESP_DACK, _53C90, _53C90A: move up to n bytes, to_mem = 1
 * out of the chip. */
int retrochips_esp_dma(RetrochipsEsp *e, int to_mem, uint8_t *buf, int n);

/*
 * RETROCHIPS_ESP_PDMA: one held access. siz is the 68040's SIZ: 0 long,
 * 1 byte, 2 word. Data is left justified (a byte in D31..24). Returns 0
 * done, 1 bus error, 2 not done within max_clks CLKs (the access is
 * abandoned).
 */
int retrochips_esp_pdma(RetrochipsEsp *e, int read, int siz, uint32_t wdata,
                        uint32_t *rdata, uint32_t max_clks);

/*
 * The cable: lines the host itself pulls (asserts), and the lines as
 * they stand (asserted = 1). Bit order, high to low: DB7..0, DBP, BSY,
 * SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST.
 */
void retrochips_esp_set_pull(RetrochipsEsp *e, uint32_t pull);
uint32_t retrochips_esp_lines(RetrochipsEsp *e);

#ifdef __cplusplus
}
#endif
#endif
