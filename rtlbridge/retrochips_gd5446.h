/*
 * retrochips_gd5446.h - the retrochips CL-GD5446 (rtl/gd5446/gd5446.sv),
 * verilated, as a C object an emulator can drive.
 *
 * ONE TICK IS ONE CLOCK OF THE CORE, WITH THE PIXEL CLOCK ENABLED: the
 * display advances a pixel a tick, the BitBLT engine a lane or a memory
 * access a tick, the host port a lane a tick. The model has no clock of
 * its own; the host says how many have passed (retrochips_gd5446_run), or
 * asks for a whole frame (retrochips_gd5446_run_frame). A pixel clock of
 * 25 MHz is 25 million ticks a second of emulated time; a host that wants
 * the display to keep up with real time runs one frame per display
 * update instead and lets the guest's frame rate be the host's.
 *
 * AN ACCESS TAKES TICKS. The chip's host port is a request held until an
 * acknowledge: a register access costs six or so ticks (one a byte lane),
 * a memory access a few more, and a write to a BitBLT register while a
 * buffered set waits is held until the engine takes it (the chip's PCI
 * retry). The ticks an access spent are in retrochips_gd5446_ticks(), so a
 * host can subtract them from its budget. A read of GR31 while the engine
 * is busy runs `poll_boost` extra ticks (default 64) so a guest that spins
 * on the busy bit makes progress; set it to 0 for exactness.
 *
 * ADDRESS SPACES, as the core's h_space (the board's bridge decodes them,
 * the chip's BARs do not):
 *   RETROCHIPS_GD5446_IO      I/O ports 3B0h-3DFh (addr = the port)
 *   RETROCHIPS_GD5446_MEM     BAR0: 32 Mbytes, apertures in bits 23:22,
 *                             the system-to-screen half in bit 24
 *   RETROCHIPS_GD5446_REGS    BAR1: VGA registers +00h-1Fh, BitBLT MMIO +100h
 *   RETROCHIPS_GD5446_CFG     PCI configuration space
 *   RETROCHIPS_GD5446_LEGACY  A0000h-BFFFFh (addr = offset from A0000h)
 * Values are PCI little-endian: a 16-bit write of 0x1206 to port 3C4h is
 * index 06h, data 12h.
 *
 * THE FRAME BUFFER is the shim's: 4 Mbytes answered in the same tick, as
 * the chip's DRAM (retrochips_gd5446_vram gives a host its address, for a
 * display or a debugger; writing it behind the chip's back is a board
 * fault the real card could not have).
 *
 * TWO WAYS TO A PICTURE. retrochips_gd5446_run_frame() clocks the display
 * pipeline through a whole frame and hands back the pixels the RTL made
 * (pix_de/pix_rgb collected into 0x00RRGGBB). retrochips_gd5446_render()
 * builds the same picture in C from the chip's register state and frame
 * buffer -- the CRTC geometry, the pixel format, the palette, the cursor
 * -- without clocking anything, for a host that cannot afford a million
 * ticks a frame. test_gd5446 compares the two on a test pattern.
 *
 * COST, measured by test_gd5446 on this VM (prints the figure): see
 * rtlbridge/README.md.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RETROCHIPS_GD5446_H
#define RETROCHIPS_GD5446_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RetrochipsGd5446 RetrochipsGd5446;

enum {
    RETROCHIPS_GD5446_IO = 0,
    RETROCHIPS_GD5446_MEM = 1,
    RETROCHIPS_GD5446_REGS = 2,
    RETROCHIPS_GD5446_CFG = 3,
    RETROCHIPS_GD5446_LEGACY = 4,
};

RetrochipsGd5446 *retrochips_gd5446_new(void);
void retrochips_gd5446_free(RetrochipsGd5446 *g);
void retrochips_gd5446_reset(RetrochipsGd5446 *g);

void retrochips_gd5446_run(RetrochipsGd5446 *g, uint64_t ticks);
uint64_t retrochips_gd5446_ticks(const RetrochipsGd5446 *g);

/* size is 1, 2 or 4; addr need not be aligned beyond the size */
uint32_t retrochips_gd5446_read(RetrochipsGd5446 *g, int space, uint32_t addr, int size);
void retrochips_gd5446_write(RetrochipsGd5446 *g, int space, uint32_t addr, int size, uint32_t val);
void retrochips_gd5446_set_poll_boost(RetrochipsGd5446 *g, unsigned ticks);

/* the frame buffer: 4 Mbytes */
uint8_t *retrochips_gd5446_vram(RetrochipsGd5446 *g, size_t *size);

/* INTR# as a level (1 = asserted), the BitBLT engine's busy bit */
int retrochips_gd5446_intr(RetrochipsGd5446 *g);
int retrochips_gd5446_blt_busy(RetrochipsGd5446 *g);

/*
 * The clock synthesiser as programmed: the pixel clock in Hz from the
 * VCLK selected by MISC[3:2] (14.31818 MHz x N / D / (P + 1), or MCLK
 * when SR1F[6]), and the frame geometry from the CRTC. Returns 0 when the
 * CRTC is not timing (CR17[7] = 0).
 */
int retrochips_gd5446_mode(RetrochipsGd5446 *g, int *width, int *height, int *bpp,
                           uint32_t *pixel_clock_hz, uint32_t *frame_ticks);

/*
 * Run until the display pipeline has finished the next whole frame (at
 * most max_ticks). Returns 1 and sets *pixels (valid until the next call),
 * *w, *h; 0 if no frame completed.
 */
int retrochips_gd5446_run_frame(RetrochipsGd5446 *g, uint64_t max_ticks,
                                const uint32_t **pixels, int *w, int *h);

/*
 * The picture from the register state and the frame buffer, in C. `out`
 * must hold width x height pixels of the current mode (retrochips_gd5446_mode).
 * Returns the number of pixels written, 0 if the display is off.
 */
int retrochips_gd5446_render(RetrochipsGd5446 *g, uint32_t *out, int max_pixels);

/* FIFO underruns the display has counted (a 16-bit free-running count) */
unsigned retrochips_gd5446_underruns(RetrochipsGd5446 *g);

/*
 * The render for a host that holds the chip inside a bigger model (a
 * card's RTL with the GD5446 instantiated): the same picture from the
 * register state handed over as pointers into that model. `pal` and
 * `pal_x` are the 18-bit palette words as the RTL keeps them (R in
 * 17:12, G in 11:6, B in 5:0); `cur_x`/`cur_y` the 11-bit positions.
 */
typedef struct {
    const uint8_t *cr;          /* 64 */
    const uint8_t *sr;          /* 32 */
    uint8_t misc, hdr, pixmask;
    unsigned cur_x, cur_y;
    const uint32_t *pal;        /* 256 */
    const uint32_t *pal_x;      /* 16 */
    const uint8_t *vram;        /* 4 Mbytes */
} RetrochipsGd5446State;

int retrochips_gd5446_mode_state(const RetrochipsGd5446State *st, int *width, int *height, int *bpp,
                                 uint32_t *pixel_clock_hz, uint32_t *frame_ticks);
int retrochips_gd5446_render_state(const RetrochipsGd5446State *st, uint32_t *out, int max_pixels);

#ifdef __cplusplus
}
#endif
#endif
