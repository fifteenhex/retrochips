// mc146818_pins.sv - pad layer for the 24-pin DIP MC146818.
//
// Pin numbers from the "PIN ASSIGNMENT" drawing on page 3-699 of the
// Motorola data sheet ADI-856-R1, EXTRACTED with tools/dip_names.py (the
// text layer has the names; the numbers follow the package's order and
// were checked against the rendering). All 24 pins found. The table is
// in doc/mc146818.md.
//
// Pad drive types, from the same data sheet (pp. 3-701, 3-708):
//   AD7..0  three-state: driven only on a selected read's data phase
//   /IRQ    open drain ("When no interrupt conditions are present, the
//           IRQ level is in the high-impedance state ... one pull up at
//           the processor"); the board supplies the pull-up
//   SQW     push-pull output (VOH/VOL at 1.0 mA), held low when disabled
//   CKOUT   push-pull output
//   AS, DS, R/W, /CE, /RESET, PS, CKFS, OSC1: inputs
//
// This file has no logic: every decision is in mc146818_bus/mc146818.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc146818_pins (
    input  var logic   clk,      // core clock, not a package pin
    input  var logic   por,      // power-on reset, not a package pin
    // pin  1 NC, pin 16 NC: not connected
    input  var logic   OSC1,     // pin 2
    // pin  3 OSC2: the crystal amplifier output; nothing digital
    inout  tri   [7:0] AD,       // pins 4..11 (AD0 = pin 4, AD7 = pin 11)
    // pin 12 VSS, pin 24 VDD: supplies
    input  var logic   CE_n,     // pin 13
    input  var logic   AS,       // pin 14
    input  var logic   RW,       // pin 15 (R/W, or /WR on an Intel bus)
    input  var logic   DS,       // pin 17 (DS, or /RD on an Intel bus)
    input  var logic   RESET_n,  // pin 18
    output tri         IRQ_n,    // pin 19, open drain
    input  var logic   CKFS,     // pin 20
    output var logic   CKOUT,    // pin 21
    input  var logic   PS,       // pin 22
    output var logic   SQW       // pin 23
);
    logic [7:0] ad_out;
    logic       ad_oe, irq_pull;

    mc146818_bus u (
        .clk, .por, .osc1(OSC1), .reset_n(RESET_n), .ps(PS), .ckfs(CKFS),
        .as(AS), .ds(DS), .rw(RW), .ce_n(CE_n), .ad_in(AD),
        .ad_out, .ad_oe, .irq_pull, .sqw(SQW), .ckout(CKOUT)
    );

    for (genvar i = 0; i < 8; i++) begin : g_ad
        assign AD[i] = ad_oe ? ad_out[i] : 1'bz;
    end
    assign IRQ_n = irq_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
