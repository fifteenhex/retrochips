/*
 * retrochips_scc.h - the retrochips Z85C30 SCC (rtl/z85c30/z85c30.sv),
 * verilated, as a C object an emulator can drive.
 *
 * TIME IS THE HOST'S. retrochips_scc_tick() advances the model by PCLK
 * cycles. Each channel's /RTxC runs at num/den of PCLK (default 1/1, as
 * on a Quadra, where both are 3.6864 MHz); a ratio above 1 costs extra
 * model clocks inside a PCLK cycle. A register access is one model
 * clock (no PCLK tick): the part has no wait states, and its recovery
 * time between accesses (3.5 PCLKs) is the host's business.
 *
 * Channels: 1 = A, 0 = B, the value of the A//B pin.
 *
 * Two ways to move data:
 *   - the serial pins: retrochips_scc_set_pins() for RxD, /CTS, /DCD,
 *     /SYNC and /TRxC as inputs, retrochips_scc_get_pins() for TxD,
 *     /RTS, /DTR//REQ, /INT and the rest; a host bit-banging a line must
 *     tick at least 16 PCLKs per bit at x16;
 *   - the core's byte-level host side, for a console: offer a received
 *     character with retrochips_scc_rx_offer() (accepted only when the
 *     receiver is enabled and idle -- it then enters the FIFO exactly as a
 *     character arriving on RxD would), and collect transmitted
 *     characters with retrochips_scc_tx_take() (each one is reported when
 *     its last stop bit has left TxD, so they come at the line rate).
 *
 * COST: 250-340 ns per PCLK on this VM (test_scc prints it), more than
 * a core at 3.6864 MHz. Tick it in bursts, or only while a channel is
 * sending or receiving; a quiet SCC has nothing to do.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_SCC_H
#define RETROCHIPS_SCC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsScc RetrochipsScc;

typedef struct {
    uint8_t txd, rts_n, dtr_req_n;      /* bit 1 = A, bit 0 = B */
    uint8_t trxc_out, trxc_oe, sync_n_out, sync_n_oe, wreq_n_out, wreq_oe;
    uint8_t int_pull;                   /* 1 = pulling /INT low */
    uint8_t ieo;
} RetrochipsSccPins;

RetrochipsScc *retrochips_scc_new(void);
void retrochips_scc_free(RetrochipsScc *s);
void retrochips_scc_reset(RetrochipsScc *s);        /* hardware reset */

void retrochips_scc_set_rtxc(RetrochipsScc *s, int ch, unsigned num, unsigned den);
void retrochips_scc_tick(RetrochipsScc *s, uint64_t pclks);
uint64_t retrochips_scc_pclks(const RetrochipsScc *s);

/* ab: 1 = channel A; dc: 1 = data. One model clock each. */
uint8_t retrochips_scc_read(RetrochipsScc *s, int ab, int dc);
void retrochips_scc_write(RetrochipsScc *s, int ab, int dc, uint8_t val);
/* Hardware interrupt acknowledge (/INTACK low, /RD): returns 1 and the
 * vector in *vec if the chip drove the bus. */
int retrochips_scc_intack(RetrochipsScc *s, uint8_t *vec);

/* Board levels on the input pins, bit 1 = A, bit 0 = B; iei 0 or 1. */
void retrochips_scc_set_pins(RetrochipsScc *s, uint8_t rxd, uint8_t cts_n, uint8_t dcd_n,
                             uint8_t sync_n, uint8_t trxc, int iei);
void retrochips_scc_get_pins(RetrochipsScc *s, RetrochipsSccPins *p);

/* Byte-level host side. rx_offer returns 1 if the character was taken. */
int retrochips_scc_rx_offer(RetrochipsScc *s, int ch, uint8_t c);
/* Returns 1 and the character if one has been sent since the last call
 * (a queue of 64 per channel; the oldest is dropped beyond that). */
int retrochips_scc_tx_take(RetrochipsScc *s, int ch, uint8_t *c);

#ifdef __cplusplus
}
#endif
#endif
