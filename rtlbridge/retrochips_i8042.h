/*
 * retrochips_i8042.h - the retrochips 8042 keyboard controller
 * (rtl/i8042/i8042.sv), verilated, as a C object an emulator can drive:
 * the host's ports 60h and 64h, IRQ1/IRQ12, gate A20 and the reset line,
 * and a PS/2 keyboard and mouse on the controller's clock and data lines.
 *
 * ONE TICK IS ONE INSTRUCTION CYCLE of the controller: its crystal
 * divided by 15, 1.25 us at 12 MHz. The model has no clock of its own;
 * the host says how many ticks have passed. The documents' times are in
 * ticks at 1.25 us: a byte on a link is about 11 x 2 x HALF ticks (HALF
 * below, 32 by default = 40 us), the time-outs are 1600 ticks (2 ms),
 * 12000 (15 ms) and 20000 (25 ms).
 *
 * HOST ACCESSES do not advance the model: the 8042's host interface is
 * hardware, and a read or write takes effect at once. A command is
 * carried out on the next tick (the firmware's), and its answer appears
 * in the output buffer a tick or two later, so a host that writes a
 * command and reads status straight away sees IBF set, as on the part.
 *
 * THE DEVICES are in the shim, on the controller's open-collector lines
 * through the same pins the RTL has: the device clocks, the controller
 * may hold the clock low to inhibit, and a byte from the controller is a
 * request to send. They are BYTE PIPES, not keyboards: a host queues the
 * bytes its keyboard or mouse model produces (scan codes, packets, the FA
 * acknowledge) with _dev_send, and collects what the controller sent to
 * the device with _dev_recv. Every byte the controller sends is
 * acknowledged at the line level (the eleventh clock); answering it is
 * the host's business. A port with no device attached never clocks, so a
 * send to it times out (FE, status bit 6) as on a machine with nothing
 * plugged in.
 *
 * COST, measured by test_i8042 on this VM while other jobs shared it,
 * with a byte in flight: about 180 ns a tick, so 14% of a core at the
 * 800 000 ticks a second of a 12 MHz crystal if ticked continuously.
 * Nothing in it runs on its own between ticks, so a host may tick it in
 * bursts (when the guest touches the ports, while a device has bytes
 * queued or a byte is in flight, and through a time-out it is waiting
 * on), as long as the burst covers the guest time that has passed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_I8042_H
#define RETROCHIPS_I8042_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsI8042 RetrochipsI8042;

enum {
    RETROCHIPS_I8042_KBD = 0,   /* the keyboard port */
    RETROCHIPS_I8042_AUX = 1,   /* the auxiliary (mouse) port */
};

typedef struct {
    uint8_t irq1;     /* 1 = IRQ1 asserted (keyboard or command output) */
    uint8_t irq12;    /* 1 = IRQ12 asserted (auxiliary output) */
    uint8_t a20;      /* 1 = address line 20 enabled */
    uint8_t reset;    /* 1 = the processor is being held reset */
} RetrochipsI8042Pins;

RetrochipsI8042 *retrochips_i8042_new(void);
void retrochips_i8042_free(RetrochipsI8042 *k);
void retrochips_i8042_reset(RetrochipsI8042 *k);   /* the controller and both links */

void retrochips_i8042_tick(RetrochipsI8042 *k, uint64_t n);
uint64_t retrochips_i8042_ticks(const RetrochipsI8042 *k);

/* a0 = 0: port 60h (data); a0 = 1: port 64h (status / command). */
uint8_t retrochips_i8042_read(RetrochipsI8042 *k, int a0);
void retrochips_i8042_write(RetrochipsI8042 *k, int a0, uint8_t val);
uint8_t retrochips_i8042_peek(RetrochipsI8042 *k, int a0);  /* no side effect */

void retrochips_i8042_get_pins(RetrochipsI8042 *k, RetrochipsI8042Pins *p);
/* Input port bits 7..2, the board's straps; bit 7 is the keyboard
 * inhibit switch (1 = not inhibited). Default 0xFC. */
void retrochips_i8042_set_straps(RetrochipsI8042 *k, uint8_t straps);

/* A device on a port (default: both attached), and its clock's half
 * period in ticks (default 32; PS/2 devices run 30-50 us). */
void retrochips_i8042_dev_attach(RetrochipsI8042 *k, int port, int present);
void retrochips_i8042_dev_half(RetrochipsI8042 *k, int port, int half_ticks);
/* Queue bytes from the device to the controller; returns n. */
int retrochips_i8042_dev_send(RetrochipsI8042 *k, int port, const uint8_t *b, int n);
/* Bytes queued by _dev_send not yet sent completely. */
int retrochips_i8042_dev_pending(RetrochipsI8042 *k, int port);
/* Take up to `max` bytes the controller has sent to the device. */
int retrochips_i8042_dev_recv(RetrochipsI8042 *k, int port, uint8_t *b, int max);

#ifdef __cplusplus
}
#endif
#endif
