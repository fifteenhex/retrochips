/*
 * retrochips_am7990.h - the retrochips Am7990 LANCE (rtl/am7990/am7990.sv),
 * verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE TCLK PERIOD: 100 ns, one bit time on the Ethernet. The
 * model has no clock of its own; the host says how many have passed with
 * retrochips_am7990_tick(). Every timer of the chip counts these: the
 * 1.6 ms ring poll is 16000 ticks, a 64-byte frame about 600.
 *
 * REGISTERS. retrochips_am7990_read/write reach RAP (adr = 1, the ADR
 * pin high) or RDP (adr = 0) and do not advance time. The DAS/READY
 * handshake is not modelled here (it is am7990_bus.sv's).
 *
 * MEMORY. The chip is a bus master: it reads the initialization block,
 * the descriptor rings and transmit buffers, and writes receive buffers
 * and descriptors, through the host's callbacks, each answered at once.
 * Addresses are 24-bit byte addresses. A WORD access is at an even
 * address and its value is the 16 bits on DAL15..0, which is the word
 * as the host CPU sees it at that address whatever its byte order
 * (the board wires memory so that a word access works). A BYTE access
 * passes the byte alone. Which bytes the chip asks for and how it orders
 * a buffer's bytes in a word follow CSR3's BSWP as the real chip does:
 * a big-endian host (68000, SPARC) sets BSWP, a little-endian one (MIPS
 * DECstation, x86) does not. A callback returning nonzero is a bus
 * error: the chip sets MERR and turns its transmitter and receiver off.
 * Each access takes one tick (a real one takes six or more).
 *
 * THE WIRE. The shim stands in for the Am7992 SIA and the cable:
 *   - every frame the chip sends (TENA high to low) is handed to
 *     tx_frame(): the bytes after the start of frame delimiter,
 *     including the FCS the chip appended (none with MODE.DTCR). A
 *     frame cut short by an underflow is handed over as it went out.
 *     Nothing is sent in internal loopback (the chip keeps TENA low).
 *   - while the chip sends, RENA is high and RX carries its own bits
 *     back, as the SIA does (the chip ignores them unless it is in
 *     external loopback); after each frame CLSN pulses for 1 us, the
 *     transceiver's heartbeat. Both can be turned off to test LCAR and
 *     CERR.
 *   - retrochips_am7990_receive() queues a frame for the chip: when the
 *     line has been quiet for 9.6 us the shim raises RENA and sends a
 *     62-bit preamble, the sync bits and the bytes, LSB first, one per
 *     tick with RCLK; with append_fcs it adds the IEEE 802.3 FCS. No
 *     collisions are made.
 *
 * COST: measured on this VM by test_am7990, which prints it: 160 ns per
 * tick with the line idle and 140 ns while frames are received (the best
 * of six runs, verilator -O2, one thread; the VM's load average was
 * about 40 on 12 cores, and the worst run was 750 ns). Real time is
 * 100 ns a tick, so the model runs at about two thirds of the wire's
 * speed; a host that needs less can run it only while the chip is
 * started and tick it in batches.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_AM7990_H
#define RETROCHIPS_AM7990_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsAm7990 RetrochipsAm7990;

typedef struct {
    void *opaque;
    /* memory; return 0, or nonzero for a bus error */
    int (*read16)(void *opaque, uint32_t addr, uint16_t *val);
    int (*write16)(void *opaque, uint32_t addr, uint16_t val);
    int (*read8)(void *opaque, uint32_t addr, uint8_t *val);
    int (*write8)(void *opaque, uint32_t addr, uint8_t val);
    /* a frame the chip transmitted; may be NULL */
    void (*tx_frame)(void *opaque, const uint8_t *buf, size_t len);
    /* /INTR changed: 1 = asserted (pulled low); may be NULL */
    void (*irq)(void *opaque, int level);
} RetrochipsAm7990Host;

/* `seed` starts the backoff generator (0 is taken as 1). */
RetrochipsAm7990 *retrochips_am7990_new(const RetrochipsAm7990Host *host, uint16_t seed);
void retrochips_am7990_free(RetrochipsAm7990 *c);
void retrochips_am7990_reset(RetrochipsAm7990 *c);          /* the RESET pin */

void retrochips_am7990_tick(RetrochipsAm7990 *c, uint64_t n);
uint64_t retrochips_am7990_ticks(const RetrochipsAm7990 *c);

enum { RETROCHIPS_AM7990_RDP = 0, RETROCHIPS_AM7990_RAP = 1 };
uint16_t retrochips_am7990_read(RetrochipsAm7990 *c, int adr);
void retrochips_am7990_write(RetrochipsAm7990 *c, int adr, uint16_t val);
int retrochips_am7990_irq(const RetrochipsAm7990 *c);       /* 1 = /INTR asserted */

/* Queue a frame for reception (the destination address first). Returns
 * 0, or -1 if the shim's queue (64 frames) is full. */
int retrochips_am7990_receive(RetrochipsAm7990 *c, const uint8_t *buf, size_t len,
                              int append_fcs);
/* Frames queued or being received. */
int retrochips_am7990_rx_pending(const RetrochipsAm7990 *c);

/* The SIA's behaviour: carrier echo while sending (default 1) and the
 * heartbeat after each frame (default 1). */
void retrochips_am7990_set_wire(RetrochipsAm7990 *c, int echo, int heartbeat);

#ifdef __cplusplus
}
#endif
#endif
