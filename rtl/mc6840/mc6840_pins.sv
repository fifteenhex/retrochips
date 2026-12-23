// mc6840_pins.sv - pad layer for the 28-pin MC6840 DIP.
//
// Pin numbers from Figure 5-13 of the user's manual (p.5-14), which draws
// the part as its package with names in pin order, EXTRACTED with
// tools/dip_scan_order.py (tools/pins/mc6840.sh): all 28 pins found, each
// exactly once. Figures 5-3 (p.5-7) and 2-2 (p.2-2), which print the
// numbers, agree pin for pin; Figure 2-1 (p.2-1) agrees but for printing
// R/W as 19 (D6's number). The table is in doc/mc6840.md.
//
// Pad drive types, from the manual:
//   D7..0    three-state, driven only while E is high on a selected read
//            (Figure 2-5, p.2-6)
//   /IRQ     open drain, "should be pulled up to +5 volts" (p.2-9): the
//            board supplies the pull-up
//   O1..O3   outputs; "electrically low" when masked by CRx7 (p.3-4).
//            Their drive type is not stated: push-pull assumed.
//   E, /RESET, CS1, /CS0, R/W, RS0..RS2, /C1../C3, /G1../G3  inputs
//
// This file has no logic: every decision is in mc6840_bus/mc6840.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6840_pins (
    input  var logic clk,       // core clock, not a package pin
    // pin  1 VSS, pin 14 VCC: supplies
    input  var logic   G2_n,    // pin 2
    output var logic   O2,      // pin 3
    input  var logic   C2_n,    // pin 4
    input  var logic   G3_n,    // pin 5
    output var logic   O3,      // pin 6
    input  var logic   C3_n,    // pin 7
    input  var logic   RESET_n, // pin 8
    output tri         IRQ_n,   // pin 9, open drain
    input  var logic   RS0,     // pin 10
    input  var logic   RS1,     // pin 11
    input  var logic   RS2,     // pin 12
    input  var logic   RW,      // pin 13
    input  var logic   CS0_n,   // pin 15
    input  var logic   CS1,     // pin 16
    input  var logic   E,       // pin 17
    inout  tri   [7:0] D,       // pins 25..18 (D0 = pin 25, D7 = pin 18)
    input  var logic   G1_n,    // pin 26
    output var logic   O1,      // pin 27
    input  var logic   C1_n     // pin 28
);
    logic [7:0] d_out;
    logic       d_oe, irq_pull;
    logic [2:0] o;

    mc6840_bus u (
        .clk, .e(E), .reset_n(RESET_n), .cs0_n(CS0_n), .cs1(CS1), .rw(RW),
        .rs({RS2, RS1, RS0}), .d_in(D), .d_out, .d_oe,
        .c_n({C3_n, C2_n, C1_n}), .g_n({G3_n, G2_n, G1_n}), .o, .irq_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    assign {O3, O2, O1} = o;
    assign IRQ_n = irq_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
