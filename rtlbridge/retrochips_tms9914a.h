/*
 * retrochips_tms9914a.h - the retrochips TMS9914A GPIB controller
 * (rtl/tms9914a/tms9914a.sv), verilated, as a C object an emulator can
 * drive: the HP 9000/300's internal HP-IB (an HP 340 has one at select
 * code 7) and the 98624 card.
 *
 * ONE TICK IS ONE CYCLE OF THE PART'S CLOCK (the phi pin, 500 kHz to
 * 5 MHz; the HP 300s run it from the board's clock). The model has no clock
 * of its own: the host says how many cycles have passed. The source
 * handshake's settling delay T1 (11 cycles, 6 with stdl, 3 with vstdl)
 * counts them, and so does the fget pulse on TR; the handshake states
 * move on the model's own clock, two per tick.
 *
 * A REGISTER ACCESS TAKES NO TIME. read() and write() are one access
 * each, with the side effects a real one has (an interrupt status register
 * cleared, Data In taken, Data Out sent); the host advances time with tick().
 * peek() returns what a read would see with no side effect.
 *
 * BITS ARE AS THE PROGRAMMER SEES THEM: the manual's D0 is the most
 * significant bit, so bit 7 of a register byte is D0. rs is RS2..RS0
 * (Tables 2-1 and 2-2): read 0/1 Interrupt Status 0/1, 2 Address Status,
 * 3 Bus Status, 6 Command Pass Through, 7 Data In (4 and 5 read as
 * nothing); write 0/1 Interrupt Mask 0/1, 3 Auxiliary Command, 4 Address,
 * 5 Serial Poll, 6 Parallel Poll, 7 Data Out.
 *
 * THE PINS. Lines are as the bus carries them: 1 = TRUE (low on the
 * cable). get_pins() reports what the PART asserts; set_lines() says what
 * everything else on the cable asserts. The part ORs its own with the
 * others itself, so a host with nothing else attached leaves set_lines()
 * at zero, and the part then handshakes with itself, as the real part
 * does with its own commands. INT is open drain: int_pull is 1 while the
 * part pulls it low; the board owns the pull-up. TE and the CONT sense
 * (cic = in charge, CONT pin low) are the transceiver controls. The
 * direction of each push-pull pin is the board's transceivers' business
 * and is not modelled here (doc/tms9914a.md).
 *
 * DMA. ACCRQ (accrq in the pins) asserts on a byte in Data In or a free
 * Data Out (not while in CACS) and is reset by ACCGR, a read of Data In
 * or a write of Data Out. dma_read() and dma_write() are one cycle of the
 * DMA controller with ACCGR low: Data In is read with DBIN low, Data Out
 * written with DBIN high (the sense of DBIN is inverted for DMA, p.2-11).
 *
 * THE CABLE HELPERS are a far end of the bus, so a host can connect a
 * byte stream without timing the three-wire handshake:
 *   put() queues a byte from an outside talker or controller, with ATN
 *     and EOI as given (ATN true: an interface message, the controller
 *     speaking); the shim runs DAV against the part's NRFD and NDAC.
 *   the listener: listen(1) makes the shim accept whatever the part
 *     sources (an outside listener with NRFD and NDAC in its hands);
 *     get() returns the bytes collected, with EOI as seen.
 * The helpers and set_lines() are OR-ed; the helpers never touch ATN, SRQ,
 * IFC or REN except ATN and EOI for a byte put() queued.
 *
 * COST, measured with test_tms9914a: see the line it prints (per phi tick,
 * idle and with bytes both ways), on the development VM shared with other
 * jobs, so an upper figure.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_TMS9914A_H
#define RETROCHIPS_TMS9914A_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsTms9914a RetrochipsTms9914a;

/* one line each; 1 = asserted (true, low on the cable) */
typedef struct {
    uint8_t atn, dav, ndac, nrfd, eoi, srq, ifc, ren;
    uint8_t dio;            /* DIO8..DIO1 as bits 7..0 */
} RetrochipsTms9914aLines;

typedef struct {
    RetrochipsTms9914aLines out;    /* what the part asserts */
    uint8_t int_pull;       /* 1 = INT pulled low */
    uint8_t tr;             /* TR (trigger), active high */
    uint8_t accrq;          /* 1 = ACCRQ asserted (low on the pin) */
    uint8_t te;             /* TE, active high */
    uint8_t cic;            /* 1 = CONT low: in charge */
} RetrochipsTms9914aPins;

RetrochipsTms9914a *retrochips_tms9914a_new(void);
void retrochips_tms9914a_free(RetrochipsTms9914a *a);
/* the RESET pin: swrst set, serial and parallel poll registers and the
 * clear/set features cleared, as the manual says (p.2-14) */
void retrochips_tms9914a_reset(RetrochipsTms9914a *a);

void retrochips_tms9914a_tick(RetrochipsTms9914a *a, uint64_t n);    /* n phi cycles */
uint64_t retrochips_tms9914a_ticks(const RetrochipsTms9914a *a);

uint8_t retrochips_tms9914a_read(RetrochipsTms9914a *a, int rs);
void retrochips_tms9914a_write(RetrochipsTms9914a *a, int rs, uint8_t val);
uint8_t retrochips_tms9914a_peek(RetrochipsTms9914a *a, int rs);
/* 1 while the part would drive the data lines for a read of rs */
int retrochips_tms9914a_readable(int rs);

/* one DMA cycle with ACCGR low */
uint8_t retrochips_tms9914a_dma_read(RetrochipsTms9914a *a);
void retrochips_tms9914a_dma_write(RetrochipsTms9914a *a, uint8_t val);

void retrochips_tms9914a_set_lines(RetrochipsTms9914a *a, const RetrochipsTms9914aLines *l);
void retrochips_tms9914a_get_pins(RetrochipsTms9914a *a, RetrochipsTms9914aPins *p);
int retrochips_tms9914a_int(RetrochipsTms9914a *a);

/* Queue a byte from an outside talker (ATN true: an interface message).
 * Returns 1, or 0 when the queue (256) is full. */
int retrochips_tms9914a_put(RetrochipsTms9914a *a, uint8_t byte, int atn, int eoi);
unsigned retrochips_tms9914a_put_pending(const RetrochipsTms9914a *a);
/* An outside listener accepts what the part sources while on. */
void retrochips_tms9914a_listen(RetrochipsTms9914a *a, int on);
/* The next byte the part sent: 1 and *byte, *eoi set, or 0. */
int retrochips_tms9914a_get(RetrochipsTms9914a *a, uint8_t *byte, int *eoi);

#ifdef __cplusplus
}
#endif
#endif
