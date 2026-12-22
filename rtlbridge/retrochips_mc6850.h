/*
 * retrochips_mc6850.h - the retrochips MC6850 ACIA (rtl/mc6850/mc6850.sv),
 * verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE E CYCLE. The model has no clock of its own: the host
 * says how many cycles of the bus clock E (the 6800's phi2, the 6809's E,
 * a 68000's E) have passed. Nothing inside the 6850 runs on E but its
 * register accesses, so a tick costs nothing unless a serial clock edge
 * falls in it.
 *
 * TX CLK AND RX CLK ARE RATIOS OF E. set_clocks(u, tx, rx, den) says that
 * TX CLK runs at E * tx / den and RX CLK at E * rx / den (each at most E;
 * 0 stops that clock). The shim keeps the phase of each and delivers one
 * falling edge of TX CLK (which moves Tx Data) and one rising edge of RX
 * CLK (which samples Rx Data) for every period that ends within a tick.
 * The divide-by-1, 16 or 64 the guest selects in the control register is
 * then the chip's own business, as on the part. Example: an Atari ST's E
 * is 8 MHz / 10 and its ACIAs' TX/RX CLK 500 kHz, so tx = rx = 5, den = 8
 * (these two figures are not from any document in this project's refs;
 * the Atari's own wiring belongs to the machine's repository).
 *
 * A REGISTER ACCESS IS ONE E CYCLE, as on the part: read() and write()
 * each complete an access on E's falling edge and advance time by one
 * tick, side effects included (reading data clears RDRF, the status-then-
 * data sequences that clear DCD and overrun, writing data clears TDRE).
 * peek() returns what a read would see, with no side effect and no time.
 * A host that times E itself can subtract the accesses from its ticks.
 *
 * POWER-ON. new() and reset() leave the chip in its power-on reset: /RTS
 * and /IRQ inactive, TDRE clear, until the guest writes a master reset
 * (control register bits 1..0 = 11) and then a control word, as the data
 * sheet requires.
 *
 * PINS. Rx Data, /CTS and /DCD are levels (/CTS and /DCD active low, as
 * on the package). /IRQ is open drain: irq() is 1 while the chip pulls
 * it low; the board owns the pull-up and any wired-OR.
 *
 * THE SERIAL HELPERS put bytes on Rx Data and collect them from Tx Data
 * through those same pins, at the rate and format the guest has
 * programmed, so a host can connect a byte stream without timing bits:
 *   rx_put() queues a byte; the shim drives start, data (LSB first),
 *     parity and stop bits on Rx Data, one bit per RX CLK period times
 *     the divide ratio, in the format in the control register when the
 *     byte starts. Bytes queued back to back go out back to back.
 *   tx_get() returns the next character the shim saw on Tx Data,
 *     sampled mid-bit, with FE/PE/BREAK flags.
 * Both read the format from a shadow of the control-register writes, so
 * the guest must program the ACIA through this object.
 *
 * COST, measured with test_mc6850 (CPU time, -O2, on the development VM
 * shared with a dozen other jobs, so an upper figure): 50 to 95 ns per E
 * tick with TX CLK = RX CLK = 5/8 of E, idle or with characters going
 * both ways through the helpers. An E tick with no serial clock edge in
 * it costs no evaluation, so the figure scales with the clock ratio. At
 * an Atari's 800 kHz E that is 40 to 76 ms of host time per emulated
 * second, 4 to 8% of a core. test_mc6850 prints the figure for the
 * machine it runs on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_MC6850_H
#define RETROCHIPS_MC6850_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsMc6850 RetrochipsMc6850;

typedef struct {
    uint8_t txd;            /* Tx Data level */
    uint8_t rts_n;          /* /RTS level */
    uint8_t irq_pull;       /* 1 = /IRQ pulled low */
} RetrochipsMc6850Pins;

/* flags returned with a character collected from Tx Data */
enum {
    RETROCHIPS_MC6850_FE = 1,       /* first stop bit was spacing */
    RETROCHIPS_MC6850_PE = 2,       /* parity did not match the format */
    RETROCHIPS_MC6850_BREAK = 4,    /* every bit spacing */
};

RetrochipsMc6850 *retrochips_mc6850_new(void);
void retrochips_mc6850_free(RetrochipsMc6850 *a);
/* power-on reset: held in reset until a master reset is written */
void retrochips_mc6850_reset(RetrochipsMc6850 *a);

/* TX CLK = E * tx / den, RX CLK = E * rx / den; tx, rx <= den */
void retrochips_mc6850_set_clocks(RetrochipsMc6850 *a, uint32_t tx, uint32_t rx,
                                  uint32_t den);

void retrochips_mc6850_tick(RetrochipsMc6850 *a, uint64_t n);    /* n E cycles */
uint64_t retrochips_mc6850_ticks(const RetrochipsMc6850 *a);

/* rs: 0 = control (write) / status (read), 1 = transmit / receive data.
 * Each is one E cycle (one tick). */
uint8_t retrochips_mc6850_read(RetrochipsMc6850 *a, int rs);
void retrochips_mc6850_write(RetrochipsMc6850 *a, int rs, uint8_t val);
uint8_t retrochips_mc6850_peek(RetrochipsMc6850 *a, int rs);

void retrochips_mc6850_set_rxd(RetrochipsMc6850 *a, int level);
void retrochips_mc6850_set_modem(RetrochipsMc6850 *a, int cts_n, int dcd_n);
void retrochips_mc6850_get_pins(RetrochipsMc6850 *a, RetrochipsMc6850Pins *p);
int retrochips_mc6850_irq(RetrochipsMc6850 *a);

/* Queue a byte for Rx Data. Returns 1, or 0 when the queue (256) is full. */
int retrochips_mc6850_rx_put(RetrochipsMc6850 *a, uint8_t byte);
/* Queue a break: Rx Data spacing for `chars` character times, then marking. */
int retrochips_mc6850_rx_break(RetrochipsMc6850 *a, unsigned chars);
/* Bytes (and breaks) queued and not yet completely on the line. */
unsigned retrochips_mc6850_rx_pending(const RetrochipsMc6850 *a);
/* The next character seen on Tx Data: 1 and *byte, *flags set, or 0. */
int retrochips_mc6850_tx_get(RetrochipsMc6850 *a, uint8_t *byte, unsigned *flags);

/*
 * E cycles per character on the transmitter at the format and divide
 * ratio last written: (start + data + parity + stop bits) x divide x
 * den / tx, rounded up. 0 if TX CLK is stopped or the chip is in reset.
 */
uint64_t retrochips_mc6850_char_ticks(const RetrochipsMc6850 *a);

#ifdef __cplusplus
}
#endif
#endif
