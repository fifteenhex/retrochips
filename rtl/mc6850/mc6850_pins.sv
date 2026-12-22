// mc6850_pins.sv - pad layer for the 24-pin MC6850 (P, L and S suffix
// packages: one pin assignment for all three).
//
// Pin numbers from Figure 9 (the expanded block diagram, data sheet
// p.3-498), EXTRACTED with tools/fig_pins.py and cross-checked against
// the pin-assignment drawing on p.3-494: all 24 pins found, each exactly
// once. The table and the extraction's repairs are in doc/mc6850.md.
//
// Pad drive types, from the data sheet (p.3-495 DC characteristics,
// p.3-499, p.3-500):
//   D7..0    three-state, driven only while E is high on a selected read
//   /IRQ     open drain, NO internal pull-up; the board supplies it
//   Tx Data, /RTS  push-pull outputs (Load A, p.3-497)
//   E, R/W, CS0, CS1, /CS2, RS, Rx Data, Rx CLK, Tx CLK, /CTS, /DCD
//            high-impedance inputs
//
// This file has no logic: every decision is in mc6850_bus/mc6850.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6850_pins (
    input  var logic clk,      // core clock, not a package pin
    input  var logic por,      // power-on reset, not a package pin
    // pin  1 VSS, pin 12 VCC: supplies
    input  var logic   RX_DATA, // pin 2
    input  var logic   RX_CLK,  // pin 3
    input  var logic   TX_CLK,  // pin 4
    output var logic   RTS_n,   // pin 5
    output var logic   TX_DATA, // pin 6
    output tri         IRQ_n,   // pin 7, open drain
    input  var logic   CS0,     // pin 8
    input  var logic   CS2_n,   // pin 9
    input  var logic   CS1,     // pin 10
    input  var logic   RS,      // pin 11
    input  var logic   RW,      // pin 13
    input  var logic   E,       // pin 14
    inout  tri   [7:0] D,       // pins 22..15 (D0 = pin 22, D7 = pin 15)
    input  var logic   DCD_n,   // pin 23
    input  var logic   CTS_n    // pin 24
);
    logic [7:0] d_out;
    logic       d_oe, irq_pull;

    mc6850_bus u (
        .clk, .por, .e(E), .cs0(CS0), .cs1(CS1), .cs2_n(CS2_n), .rw(RW),
        .rs(RS), .d_in(D), .d_out, .d_oe,
        .tx_clk(TX_CLK), .rx_clk(RX_CLK), .rxd(RX_DATA), .txd(TX_DATA),
        .cts_n(CTS_n), .dcd_n(DCD_n), .rts_n(RTS_n), .irq_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    assign IRQ_n = irq_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
