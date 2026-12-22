/*
 * retrochips_ns16550.h - the retrochips 16550 UART (rtl/ns16550/ns16550.sv),
 * verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE XIN CYCLE. The model has no clock of its own: the host
 * says how many cycles of the UART's crystal (1.8432 MHz on a PC) have
 * passed and calls retrochips_ns16550_tick(). The baud generator divides
 * them by the divisor latch into the 16x clock; the transmitter runs on
 * that, and so does the receiver unless retrochips_ns16550_set_rclk()
 * says the board drives RCLK from something else.
 *
 * A REGISTER ACCESS IS NOT A TICK. The 16550's bus is asynchronous to
 * XIN, so read and write take no XIN time; the access is complete when
 * the call returns, side effects included (a read of RBR pops the FIFO,
 * of LSR clears the errors, of MSR the deltas, of IIR a THRE it reports).
 * peek() returns the same value with no side effect.
 *
 * PINS. SIN and the modem inputs are levels at the pins (active low as on
 * the package: 0 on cts_n is CTS asserted). A change is let through the
 * chip's synchronisers before the call returns, without advancing XIN.
 * The outputs are read back with get_pins(); all are push-pull.
 *
 * THE SERIAL HELPERS put bytes on SIN and collect them from SOUT through
 * those same pins, at the rate and format the guest has programmed, so a
 * host can connect a chardev without timing bits itself:
 *   sin_put() queues a byte; the shim drives start, data (LSB first),
 *     parity and stop bits on SIN, sixteen receiver clocks a bit, in the
 *     format in LCR when the byte starts. Bytes queued back to back go
 *     out back to back, as a terminal line would carry them.
 *   sout_get() returns the next character the shim saw on SOUT, sampled
 *     mid-bit like a receiving UART would, with FE/PE/BREAK flags.
 * Both read the format from the writes they see (a shadow of LCR), so
 * the guest must program the UART through this object.
 *
 * COST, measured with test_ns16550 (CPU time, -O2, the development VM
 * at a load of about 22 on 12 cores, so an upper figure): 90 to 150 ns
 * per XIN cycle with the line idle, 110 to 190 ns with characters going
 * both ways through the helpers. A PC's 1.8432 MHz crystal therefore
 * costs roughly 0.2 s of host time per emulated second, a fifth of a
 * core, whether or not anything is sent. A character is char_ticks()
 * XIN cycles: 160 at 115200 baud (divisor 1, 8N1), about 18 us of host
 * time; 1920 at 9600 baud (divisor 12), about 0.2 ms. test_ns16550
 * prints the figure for the machine it runs on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_NS16550_H
#define RETROCHIPS_NS16550_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsNs16550 RetrochipsNs16550;

typedef struct {
    uint8_t sout;           /* SOUT level */
    uint8_t dtr_n, rts_n, out1_n, out2_n;
    uint8_t intr;           /* 1 = INTR high (asserted) */
    uint8_t txrdy_n, rxrdy_n;
    uint8_t baudout_n;
} RetrochipsNs16550Pins;

/* flags returned with a character collected from SOUT */
enum {
    RETROCHIPS_NS16550_FE = 1,      /* stop bit was spacing */
    RETROCHIPS_NS16550_PE = 2,      /* parity did not match LCR */
    RETROCHIPS_NS16550_BREAK = 4,   /* all bits spacing: a break */
};

RetrochipsNs16550 *retrochips_ns16550_new(void);
void retrochips_ns16550_free(RetrochipsNs16550 *u);
/* MR: registers to their reset values; the divisor latches are kept. */
void retrochips_ns16550_reset(RetrochipsNs16550 *u);

void retrochips_ns16550_tick(RetrochipsNs16550 *u, uint64_t n);   /* n XIN cycles */
uint64_t retrochips_ns16550_ticks(const RetrochipsNs16550 *u);

/* addr is A2..A0, 0..7; DLAB selects the divisor latches as on the part */
uint8_t retrochips_ns16550_read(RetrochipsNs16550 *u, int addr);
void retrochips_ns16550_write(RetrochipsNs16550 *u, int addr, uint8_t val);
uint8_t retrochips_ns16550_peek(RetrochipsNs16550 *u, int addr);

void retrochips_ns16550_set_sin(RetrochipsNs16550 *u, int level);
void retrochips_ns16550_set_modem(RetrochipsNs16550 *u, int cts_n, int dsr_n,
                                  int dcd_n, int ri_n);
void retrochips_ns16550_get_pins(RetrochipsNs16550 *u, RetrochipsNs16550Pins *p);
int retrochips_ns16550_intr(RetrochipsNs16550 *u);

/*
 * The receiver clock. 0 (the default): RCLK is wired to /BAUDOUT, as on
 * every PC serial card. k > 0: RCLK is a separate clock of XIN / k.
 */
void retrochips_ns16550_set_rclk(RetrochipsNs16550 *u, unsigned k);

/* Queue a byte for SIN. Returns 1, or 0 when the queue (256) is full. */
int retrochips_ns16550_sin_put(RetrochipsNs16550 *u, uint8_t byte);
/* Queue a break: SIN spacing for `chars` character times, then marking. */
int retrochips_ns16550_sin_break(RetrochipsNs16550 *u, unsigned chars);
/* Bytes (and breaks) queued and not yet completely on the line. */
unsigned retrochips_ns16550_sin_pending(const RetrochipsNs16550 *u);
/* The next character seen on SOUT: 1 and *byte, *flags set, or 0. */
int retrochips_ns16550_sout_get(RetrochipsNs16550 *u, uint8_t *byte, unsigned *flags);

/*
 * XIN cycles per character at the divisor and format last written:
 * (start + data + parity + stop bits) x 16 x divisor. A host can tick
 * this much at a time while a line is busy, and use it to pace a
 * chardev.
 */
uint64_t retrochips_ns16550_char_ticks(const RetrochipsNs16550 *u);

#ifdef __cplusplus
}
#endif
#endif
