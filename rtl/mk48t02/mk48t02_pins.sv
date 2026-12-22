// mk48t02_pins.sv - pad layer for the 24-pin DIP MK48T02.
//
// Pin numbers from Figure 1, "PIN CONNECTIONS", page 1 of the SGS-Thomson
// MK48T02/12(B) data sheet of June 1988, EXTRACTED with tools/dip_sub.py
// (tools/pins/mk48t02.sh): all 24 pins found, A0..A10 and DQ0..DQ7 each
// once. The 1987 Thomson-Mostek data sheet's Figure 1 draws the same
// assignment. The table is in doc/mk48t02.md. E, G and W carry overbars
// in the drawing: all three are active low.
//
// Pad drive types (same data sheet, truth table p. 1, pp. 3-4):
//   DQ7..0  three-state: driven on a read (E low, G low, W high), high
//           impedance otherwise, and always below VPFD or on battery
//   A10..0, E, G, W: inputs
// There is no other output: the part has no interrupt pin and no clock
// output; the 32.768 kHz crystal and the lithium cell are inside the
// "top hat" and have no pins.
//
// Not package pins: the core clock, the power-on reset (the battery
// going in), the oscillator's enable, and the internal Vcc monitor and
// battery check, which a board model drives from its supply model.
//
// This file has no logic: every decision is in mk48t02_bus/mk48t02.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mk48t02_pins (
    input  var logic        clk,      // core clock, not a package pin
    input  var logic        por,      // battery connected, not a package pin
    input  var logic        osc_en,   // internal 32.768 kHz oscillator
    input  var logic        vcc_ok,   // internal Vcc monitor (above VPFD)
    input  var logic        bat_ok,   // internal battery check
    input  var logic [7:0]  A_lo,     // pins 8..1: A0 = pin 8 .. A7 = pin 1
    input  var logic        A8,       // pin 23
    input  var logic        A9,       // pin 22
    input  var logic        A10,      // pin 19
    inout  tri   [2:0]      DQ_lo,    // pins 9, 10, 11: DQ0, DQ1, DQ2
    // pin 12 GND, pin 24 VCC: supplies
    inout  tri   [7:3]      DQ_hi,    // pins 13..17: DQ3 = pin 13 .. DQ7 = pin 17
    input  var logic        E_n,      // pin 18
    input  var logic        G_n,      // pin 20
    input  var logic        W_n       // pin 21
);
    logic [7:0] dq_out;
    logic       dq_oe;

    mk48t02_bus #(.ABITS(11)) u (
        .clk, .por, .osc_en, .vcc_ok, .bat_ok,
        .e_n(E_n), .g_n(G_n), .w_n(W_n),
        .a({A10, A9, A8, A_lo}), .dq_in({DQ_hi, DQ_lo}),
        .dq_out, .dq_oe
    );

    for (genvar i = 0; i < 3; i++) begin : g_dql
        assign DQ_lo[i] = dq_oe ? dq_out[i] : 1'bz;
    end
    for (genvar i = 3; i < 8; i++) begin : g_dqh
        assign DQ_hi[i] = dq_oe ? dq_out[i] : 1'bz;
    end
endmodule

`default_nettype wire
