// i8042_pins.sv - pad layer for a 40-pin DIP 8042 keyboard controller.
//
// Pin numbers from the W83C42 data sheet's "Pin Configuration" drawing
// (Winbond, July 1994, p. 2), EXTRACTED with tools/dip_rows.py, not
// typed: all 40 pins found, each exactly once (doc/i8042.md, "Pin
// table"). Names are the W83C42's. Where Intel's UPI-41A/8042 uses the
// same pin for something else (UPI-41A User's Manual table 2-1) it is
// noted; none of those is used by the keyboard firmware.
//
// Pad types:
//   D7..D0    three-state, driven while /CS and /RD are low (UPI p. 2-15)
//   P27..P20  quasi-bidirectional (UPI p. 2-15): a 0 is driven hard, a 1
//             is a weak internal pull-up (50k) after a short strong
//             pulse. Modelled as open drain: 0 driven, 1 released, with
//             the pull-up named in each pin's comment. A board puts
//             open-collector buffers between P26/P27/P22/P23 and the
//             connector lines (the W83C42 application circuits, pp.
//             12-13, use a 7407).
//   P17..P10  quasi-bidirectional, used here only as inputs (the
//             firmware writes 1s): never driven.
//   T0, T1, XIN, /RESET, /CS, /RD, /WR, A2  inputs
//
// This file has no logic: every decision is in i8042_bus/i8042.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8042_pins (
    input  var logic clk,        // core clock, not a package pin
    input  var logic T0,         // pin 1, keyboard clock in
    input  var logic XIN,        // pin 2, crystal / oscillator in
    // pin 3 XOUT: the crystal's other end. Not modelled: drive XIN from
    //   an oscillator.
    input  var logic RESET_n,    // pin 4, /RESET
    // pin 5 VDD (W83C42); SS, single step, on the UPI-41A
    input  var logic CS_n,       // pin 6, /CS
    // pin 7 VSS (W83C42); EA, external access, on the UPI-41A
    input  var logic RD_n,       // pin 8, /RD
    input  var logic A2,         // pin 9, A2 (A0 on the UPI-41A)
    input  var logic WR_n,       // pin 10, /WR
    // pin 11 NC (W83C42); SYNC, an instruction-cycle output, on the
    //   UPI-41A
    inout  tri   [7:0] D,        // pins 12..19 (D0 = pin 12)
    // pin 20 VSS
    inout  tri   [3:0] P2L,      // pins 21..24: P20 /RC, P21 GATE A20,
                                 //   P22 aux data out, P23 aux clock out
    // pin 25 VDD (W83C42); PROG on the UPI-41A
    // pin 26 NC (W83C42); VDD, the RAM standby supply, on the UPI-41A
    inout  tri   [7:0] P1,       // pins 27..34 (P10 = pin 27): P10 kbd
                                 //   data in, P11 aux data in, P17 inhibit
    inout  tri   [3:0] P2H,      // pins 35..38: P24 IRQ1, P25 IRQ12,
                                 //   P26 kbd clock out, P27 kbd data out
    input  var logic T1          // pin 39, auxiliary clock in
    // pin 40 VDD
);
    logic [7:0] d_out, p2;
    logic       d_oe;

    i8042_bus u (
        .clk, .reset_n(RESET_n), .xin(XIN),
        .cs_n(CS_n), .rd_n(RD_n), .wr_n(WR_n), .a0(A2),
        .d_in(D), .d_out, .d_oe,
        .t0(T0), .t1(T1), .p1(P1), .p2
    );

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    // quasi-bidirectional: 0 driven, 1 left to the internal pull-up
    for (genvar i = 0; i < 4; i++) begin : g_p2
        assign P2L[i] = p2[i]     ? 1'bz : 1'b0;
        assign P2H[i] = p2[i + 4] ? 1'bz : 1'b0;
    end
endmodule

`default_nettype wire
