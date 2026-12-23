/*
 * retrochips_cd2401.h - the retrochips CL-CD2401 (rtl/cd2401/), verilated,
 * as a C object an emulator can drive.
 *
 * ONE TICK IS ONE CLK PERIOD (20 MHz on an MVME167). The model has no
 * clock of its own: the host says how many CLK periods have passed and
 * calls retrochips_cd2401_tick(). Everything the part times -- bit
 * rates, the timer prescaler, the receive timeout, the firmware's
 * initialisation after reset (1024 CLK) and each CCR command (32 CLK)
 * -- counts them.
 *
 * A REGISTER ACCESS IS NOT A TICK. The bus is asynchronous to CLK, so
 * read and write take no CLK time; the access is complete, side effects
 * included (an RDR read pops the FIFO, an EOIR write leaves the service),
 * when the call returns. `addr` is the byte offset of the data sheet's
 * Motorola map (BYTESWAP low), which is the MVME167's: $FFF45000 + addr.
 * read16/write16 are 16-bit accesses at an even offset (RISR, RTPR, the
 * DMA word registers): the even byte is the high one.
 *
 * INTERRUPTS. irq() returns the three request lines as active-high bits:
 * bit 0 IREQ1* (modem), bit 1 IREQ2* (transmit), bit 2 IREQ3* (receive).
 * iack(level) is an acknowledge cycle with `level` on A7..A0 (the
 * MVME167's PCCchip2 drives $01, $02, $03, and its PIACK registers make
 * the same cycle): it returns the vector, or -1 when the chip does not
 * answer -- no PILR matches a pending group -- in which case the real
 * part passes the cycle on IACKOUT* and never asserts DTACK*, and the
 * host decides what that costs (the PCCchip2 times out with a TEA).
 *
 * THE LINE SIDE, per channel 0..3. rx_put() queues a byte; the model
 * takes it when the receiver is enabled and idle, and it arrives as a
 * character on RxD would, at the programmed rate and format (with the
 * parity bit it would carry). tx_get() returns the characters the
 * channel has finished sending, each when its last stop bit has left
 * TxD. The modem inputs are levels (active low, as the pins); RTS* and
 * DTR* are read back. TxD and RxD are also there as bit-level pins.
 *
 * COST, measured by test_cd2401 (CPU time, -O2): see rtlbridge/README.md.
 * A host that does not need the line timing can tick in large steps.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_CD2401_H
#define RETROCHIPS_CD2401_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsCd2401 RetrochipsCd2401;

enum {
    RETROCHIPS_CD2401_IRQ_MODEM = 1,
    RETROCHIPS_CD2401_IRQ_TX = 2,
    RETROCHIPS_CD2401_IRQ_RX = 4,
};

RetrochipsCd2401 *retrochips_cd2401_new(void);
void retrochips_cd2401_free(RetrochipsCd2401 *m);
/* RESET*: the registers to their defaults; GFRCR reads 0 for 1024 CLK */
void retrochips_cd2401_reset(RetrochipsCd2401 *m);

void retrochips_cd2401_tick(RetrochipsCd2401 *m, uint64_t n);   /* n CLK periods */
uint64_t retrochips_cd2401_ticks(const RetrochipsCd2401 *m);

uint8_t retrochips_cd2401_read(RetrochipsCd2401 *m, int addr);
void retrochips_cd2401_write(RetrochipsCd2401 *m, int addr, uint8_t val);
uint16_t retrochips_cd2401_read16(RetrochipsCd2401 *m, int addr);
void retrochips_cd2401_write16(RetrochipsCd2401 *m, int addr, uint16_t val);

unsigned retrochips_cd2401_irq(RetrochipsCd2401 *m);
int retrochips_cd2401_iack(RetrochipsCd2401 *m, int level);

/* modem inputs, active low (CTS*, CD*, DSR*); outputs read back */
void retrochips_cd2401_set_modem(RetrochipsCd2401 *m, int ch, int cts_n, int dcd_n, int dsr_n);
void retrochips_cd2401_get_modem(RetrochipsCd2401 *m, int ch, int *rts_n, int *dtr_n);

/* Queue a byte for the receiver. Returns 1, or 0 when the queue (256) is full. */
int retrochips_cd2401_rx_put(RetrochipsCd2401 *m, int ch, uint8_t byte);
unsigned retrochips_cd2401_rx_pending(const RetrochipsCd2401 *m, int ch);
/* The next character the channel has sent: 1 and *byte, or 0. */
int retrochips_cd2401_tx_get(RetrochipsCd2401 *m, int ch, uint8_t *byte);

/* bit-level pins */
void retrochips_cd2401_set_rxd(RetrochipsCd2401 *m, int ch, int level);
int retrochips_cd2401_txd(RetrochipsCd2401 *m, int ch);

#ifdef __cplusplus
}
#endif
#endif
