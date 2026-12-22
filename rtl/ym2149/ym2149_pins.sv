// ym2149_pins.sv - pad layer for the 40-pin DIP YM2149.
//
// Pin numbers from the "PIN LAYOUT" drawing on page 2 of the Yamaha data
// sheet (catalog LSI-2121492), EXTRACTED with tools/dip_ocr.py through
// tools/dip_supplies.py (tools/pins/ym2149.sh): all 40 pins found, each
// once but N.C on pins 2 and 5. The table is in doc/ym2149.md. The
// overbars on /A9, /SEL and /RESET were read from the rendering.
//
// Pad drive types (YM pp. 3-4, 9; GI p. 5-19):
//   DA7..DA0      three-state: driven only in the read mode of a selected
//                 chip ("Inactive mode: DA7..DA0 has high impedance")
//   IOA7..IOA0,
//   IOB7..IOB0    bidirectional per port (R7 B6, B7), each pin with an
//                 internal pull-up of 60..600 kohm (YM p. 9, Ru), so an
//                 input port reads 1s with nothing connected; the pull-up
//                 is named here, a board model supplies it (tri1 below)
//   A8            input with a pull-up (YM p. 9, Ru)
//   /A9           input with a pull-down (YM p. 9, RD)
//   /RESET, /SEL  inputs with pull-ups (YM p. 9, Ru)
//   CLOCK, BDIR, BC2, BC1  inputs
//   ANALOG A/B/C  analogue outputs, up to 1 V peak-peak over a DC level
//                 of about 2 V (YM pp. 8-9). Not digital: the 5-bit level
//                 each D/A converter is given is exported in their place
//                 (doc/ym2149.md has the curve).
//
// This file has no logic: every decision is in ym2149_bus/ym2149.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ym2149_pins #(
    parameter bit         AY     = 1'b0,
    parameter logic [3:0] UPPER  = 4'h0,
    parameter int         SETTLE = 3
) (
    input  var logic       clk,           // core clock, not a package pin
    // pin  1 VSS (GND), pin 40 VCC (+5 V): supplies
    // pin  2 N.C, pin 5 N.C: not connected
    output var logic [4:0] ANALOG_B_LVL,  // pin  3 ANALOG CHANNEL B (the DAC input)
    output var logic [4:0] ANALOG_A_LVL,  // pin  4 ANALOG CHANNEL A (the DAC input)
    inout  tri1      [7:0] IOB,           // pins 13..6 (IOB0 = pin 13, IOB7 = pin 6), pull-ups
    inout  tri1      [7:0] IOA,           // pins 21..14 (IOA0 = pin 21, IOA7 = pin 14), pull-ups
    input  var logic       CLOCK,         // pin 22
    input  tri1            RESET_n,       // pin 23 /RESET, pull-up
    input  tri0            A9_n,          // pin 24 /A9, pull-down
    input  tri1            A8,            // pin 25 A8, pull-up
    input  tri1            SEL_n,         // pin 26 /SEL, pull-up (TEST 2 on the AY-3-8910)
    input  var logic       BDIR,          // pin 27
    input  var logic       BC2,           // pin 28
    input  var logic       BC1,           // pin 29
    inout  tri       [7:0] DA,            // pins 37..30 (DA0 = pin 37, DA7 = pin 30)
    output var logic [4:0] ANALOG_C_LVL   // pin 38 ANALOG CHANNEL C (the DAC input)
    // pin 39 TEST1: a test output, "Do not connect to anything"
);
    logic [7:0] da_out, ioa_out, ioa_oe, iob_out, iob_oe;
    logic       da_oe;

    ym2149_bus #(.AY(AY), .UPPER(UPPER), .SETTLE(SETTLE)) u (
        .clk, .clock(CLOCK), .reset_n(RESET_n), .sel_n(SEL_n),
        .bdir(BDIR), .bc2(BC2), .bc1(BC1), .a8(A8), .a9_n(A9_n),
        .da_in(DA), .da_out, .da_oe,
        .ioa_in(IOA), .ioa_out, .ioa_oe, .iob_in(IOB), .iob_out, .iob_oe,
        .lvl_a(ANALOG_A_LVL), .lvl_b(ANALOG_B_LVL), .lvl_c(ANALOG_C_LVL)
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign DA[i]  = da_oe      ? da_out[i]  : 1'bz;
        assign IOA[i] = ioa_oe[i]  ? ioa_out[i] : 1'bz;
        assign IOB[i] = iob_oe[i]  ? iob_out[i] : 1'bz;
    end
endmodule

`default_nettype wire
