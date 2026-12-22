// via6522_pins.sv - pad layer for a 40-pin DIP 6522.
//
// Pin numbers from the R6522 data sheet's "Pin Configuration" drawing
// (Rockwell document 29000 D47, Oct 1978), EXTRACTED with
// tools/dip_ocr.py, not typed: all 40 pins found, each exactly once.
// The table and the extraction's repairs are in doc/via6522.md.
//
// Pad drive types, from the same data sheet's pin descriptions:
//   PA7..0   push-pull outputs when the DDR bit is 1, inputs otherwise
//   PB7..0   push-pull outputs when the DDR bit is 1, inputs otherwise
//   CA2, CB1, CB2  outputs only in the modes that make them outputs
//   CA1      input only
//   /IRQ     open drain (NMOS part); the board supplies the pull-up
//   D7..0    driven only during PHI2 high on a selected read
//
// This file has no logic: every decision is in via6522_bus/via6522.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module via6522_pins (
    input  var logic clk,      // core clock, not a package pin
    // pin  1 VSS, pin 20 VCC: supplies
    inout  tri   [7:0] PA,     // pins 2..9   (PA0 = pin 2)
    inout  tri   [7:0] PB,     // pins 10..17 (PB0 = pin 10)
    inout  tri         CB1,    // pin 18
    inout  tri         CB2,    // pin 19
    output tri         IRQ_n,  // pin 21, open drain
    input  var logic   RW,     // pin 22
    input  var logic   CS2_n,  // pin 23
    input  var logic   CS1,    // pin 24
    input  var logic   PHI2,   // pin 25
    inout  tri   [7:0] D,      // pins 33..26 (D0 = pin 33, D7 = pin 26)
    input  var logic   RES_n,  // pin 34
    input  var logic [3:0] RS, // pins 38..35 (RS0 = pin 38, RS3 = pin 35)
    inout  tri         CA2,    // pin 39
    input  var logic   CA1     // pin 40
);
    logic [7:0] d_out, pa_out, pa_oe, pb_out, pb_oe;
    logic       d_oe, ca2_out, ca2_oe, cb1_out, cb1_oe, cb2_out, cb2_oe;
    logic       irq_pull;

    via6522_bus u (
        .clk, .res_n(RES_n), .phi2(PHI2), .cs1(CS1), .cs2_n(CS2_n), .rw(RW),
        .rs(RS), .d_in(D), .d_out, .d_oe,
        .pa_in(PA), .pa_out, .pa_oe, .ca1(CA1), .ca2_in(CA2), .ca2_out, .ca2_oe,
        .pb_in(PB), .pb_out, .pb_oe, .cb1_in(CB1), .cb1_out, .cb1_oe,
        .cb2_in(CB2), .cb2_out, .cb2_oe, .irq_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign PA[i] = pa_oe[i] ? pa_out[i] : 1'bz;
        assign PB[i] = pb_oe[i] ? pb_out[i] : 1'bz;
        assign D[i]  = d_oe     ? d_out[i]  : 1'bz;
    end
    assign CA2   = ca2_oe ? ca2_out : 1'bz;
    assign CB1   = cb1_oe ? cb1_out : 1'bz;
    assign CB2   = cb2_oe ? cb2_out : 1'bz;
    assign IRQ_n = irq_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
