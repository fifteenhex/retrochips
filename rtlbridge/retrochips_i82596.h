/*
 * retrochips_i82596.h - the retrochips Intel 82596 LAN coprocessor
 * (rtl/i82596/), verilated, as a C object an emulator can drive.
 *
 * TIME IS THE HOST'S, IN THE CHIP'S CLKs. retrochips_i82596_tick() advances
 * n CLKs (the 82596CA's CLK; CLK2/2 on the DX). Every step of the chip --
 * initialisation, each command, each descriptor, each memory access --
 * counts them. The serial clocks TxC and RxC are made by this library,
 * one bit time = `clks_per_bit` CLKs (retrochips_i82596_set_bit_clks, at
 * least 2, default 4: a 40 MHz CLK at 10 Mb/s); interframe spacing, slot
 * time and backoff count bit times, as the Configure command says.
 *
 * THE CPU'S SIDE is the chip's two pins: retrochips_i82596_port() is a CPU
 * Port access (the two /PORT strobes, data sheet 290219-006 p. 27: the
 * value is the address with the function in bits 3:0 -- 0 reset, 1
 * self-test, 2 alternative SCP, 3 dump), retrochips_i82596_ca() a Channel
 * Attention. Each takes a few CLKs. The interrupt is
 * retrochips_i82596_irq() (asserted = 1; the INT pin's polarity is
 * SYSBUS bit 5's business, retrochips_i82596_int_pin() gives the level).
 *
 * MEMORY is the host's: the chip's bus master accesses become read() and
 * write() calls on bytes in ADDRESS order, `len` 1, 2 or 4 at an address
 * of the same alignment (the chip's byte lanes are mapped to addresses
 * here according to the LE/BE pin chosen at retrochips_i82596_new). A
 * nonzero return is a bus error; the chip has no such input, so it is
 * an access that completes with reads of all ones. A host doing DMA into
 * guest RAM (QEMU's address_space_rw) needs nothing else.
 *
 * THE WIRE: retrochips_i82596_receive() queues a frame (destination
 * address to the end of the data, without the FCS) to arrive on RxD with
 * carrier sense; the library adds preamble, SFD and FCS and leaves 96 bit
 * times between frames. A frame the chip transmits arrives at tx_frame()
 * without preamble or FCS, `fcs_ok` saying whether the FCS it carried was
 * right (0 with NC or no CRC insertion configured). The library is an
 * Ethernet transceiver: CTS is asserted and carrier sense echoes the
 * chip's own transmission, so the chip's CRS checks pass. A collision
 * can be forced with retrochips_i82596_set_collision(); an attempt cut
 * short by one never reaches tx_frame().
 *
 * COST: about 110-135 ns per CLK on this VM, idle or moving frames alike
 * (test_i82596 prints it; measured as process time while other jobs
 * shared the machine): at a 25 MHz CLK three cores. The model has no
 * idle shortcut -- every CLK is a clock of the RTL -- so a host should
 * tick it while it has work (after a CA, while a frame is queued or
 * being sent) and may let it lag in between: when both units are idle
 * and the wire is quiet the only state that moves is the backoff
 * generator and the interframe spacing count.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_I82596_H
#define RETROCHIPS_I82596_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsI82596 RetrochipsI82596;

typedef struct {
    int (*read)(void *opaque, uint32_t addr, uint8_t *buf, int len);
    int (*write)(void *opaque, uint32_t addr, const uint8_t *buf, int len);
    void (*tx_frame)(void *opaque, const uint8_t *frame, int len, int fcs_ok);
} RetrochipsI82596Host;

/* big_endian: the LE/BE pin low */
RetrochipsI82596 *retrochips_i82596_new(int big_endian);
void retrochips_i82596_free(RetrochipsI82596 *c);
void retrochips_i82596_reset(RetrochipsI82596 *c);          /* the RESET pin */
void retrochips_i82596_set_host(RetrochipsI82596 *c, const RetrochipsI82596Host *h,
                                void *opaque);
void retrochips_i82596_set_bit_clks(RetrochipsI82596 *c, int clks_per_bit);

void retrochips_i82596_tick(RetrochipsI82596 *c, uint64_t clks);
uint64_t retrochips_i82596_clks(const RetrochipsI82596 *c);

void retrochips_i82596_port(RetrochipsI82596 *c, uint32_t value);
void retrochips_i82596_ca(RetrochipsI82596 *c);
int retrochips_i82596_irq(RetrochipsI82596 *c);
int retrochips_i82596_int_pin(RetrochipsI82596 *c);

/* queue a frame for RxD; returns the number of frames waiting */
int retrochips_i82596_receive(RetrochipsI82596 *c, const uint8_t *frame, int len);
int retrochips_i82596_rx_pending(RetrochipsI82596 *c);  /* frames not yet on the wire */
int retrochips_i82596_tx_active(RetrochipsI82596 *c);   /* RTS asserted */
void retrochips_i82596_set_collision(RetrochipsI82596 *c, int on);

/* the SCB's view: CU state (0 idle, 1 suspended, 2 active), RU state */
int retrochips_i82596_cus(RetrochipsI82596 *c);
int retrochips_i82596_rus(RetrochipsI82596 *c);

#ifdef __cplusplus
}
#endif
#endif
