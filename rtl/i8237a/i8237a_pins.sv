// i8237a_pins.sv - pad layer for the 40-pin DIP 8237A.
//
// Pin numbers from Figure 2, "Pin Configuration", p. 2-88 of the 1983
// Intel Microprocessors and Peripherals Handbook, EXTRACTED with
// tools/dip_scan_set.py, not typed: all 40 found, each once, numbered by
// position and checked against the printed numbers (tools/pins/i8237a.sh,
// doc/i8237a.md). Overbars read from the drawing: /IOR, /IOW, /MEMR,
// /MEMW, /CS and /EOP. DACK0-3 and DREQ0-3 carry none: their sense is
// programmed (p. 2-93).
//
// Drive types (Table 1, pp. 2-89, 2-90):
//   DB7..0   bidirectional three-state: driven during a register read and
//            in an Active cycle (A15..A8 in S1, a memory-to-memory byte)
//   A3..A0   bidirectional three-state: inputs in the Idle cycle, address
//            outputs in an Active cycle
//   A7..A4   three-state outputs, enabled only during a DMA service
//   /IOR, /IOW  bidirectional three-state: inputs in the Idle cycle,
//            outputs in an Active cycle
//   /MEMR, /MEMW  three-state outputs
//   /EOP     bidirectional, active low; "should be tied high with a
//            pull-up resistor if it is not used" (p. 2-89), so the chip
//            pulls it low and lets go: open drain here (doc: unverified)
//   HRQ, AEN, ADSTB, DACK3..0: outputs
//   CLK, /CS, RESET, READY, HLDA, DREQ3..0: inputs
//   pin 5: "an input that should always be at a logic high level. An
//            internal pull-up resistor will establish a logic high when
//            the pin is left floating" (p. 2-97 note 11); taken, unused
//
// CLK (pin 12) is the chip's clock; the core runs on `clk` and takes one
// CLK per `clk_en`, which the board makes from it, so `clk` and `clk_en`
// are not package pins.
//
// This file has no logic: every decision is in i8237a_bus/i8237a.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8237a_pins (
    input  var logic       clk,      // core clock, not a package pin
    input  var logic       clk_en,   // one per CLK period (pin 12), not a pin
    inout  tri             IOR_n,    // pin 1
    inout  tri             IOW_n,    // pin 2
    output tri             MEMR_n,   // pin 3, three-state
    output tri             MEMW_n,   // pin 4, three-state
    input  tri1            PIN5,     // pin 5, internal pull-up (p. 2-97 note 11)
    input  var logic       READY,    // pin 6
    input  var logic       HLDA,     // pin 7
    output var logic       ADSTB,    // pin 8
    output var logic       AEN,      // pin 9
    output var logic       HRQ,      // pin 10
    input  var logic       CS_n,     // pin 11
    // pin 12 CLK: see clk_en
    input  var logic       RESET,    // pin 13
    output var logic       DACK2,    // pin 14
    output var logic       DACK3,    // pin 15
    input  var logic       DREQ3,    // pin 16
    input  var logic       DREQ2,    // pin 17
    input  var logic       DREQ1,    // pin 18
    input  var logic       DREQ0,    // pin 19
    // pin 20 VSS (GND): supply
    inout  tri   [7:5]     DB_hi,    // pins 21..23: DB7 = pin 21, DB5 = pin 23
    output var logic       DACK1,    // pin 24
    output var logic       DACK0,    // pin 25
    inout  tri   [4:0]     DB_lo,    // pins 26..30: DB4 = pin 26, DB0 = pin 30
    // pin 31 VCC (+5 V): supply
    inout  tri   [3:0]     A_lo,     // pins 32..35: A0 = pin 32, A3 = pin 35
    inout  tri             EOP_n,    // pin 36, pulled low or let go
    output tri   [7:4]     A_hi      // pins 37..40: A4 = pin 37, A7 = pin 40
);
    logic [7:0] d_out, a_out;
    logic [3:0] dack;
    logic       d_oe, a_oe, ctl_oe, ior_o, iow_o, memr, memw, eop_pull;

    i8237a_bus u (
        .clk, .clk_en, .reset(RESET),
        .cs_n(CS_n), .ior_n_in(IOR_n), .iow_n_in(IOW_n),
        .ior_n_out(ior_o), .iow_n_out(iow_o), .memr_n(memr), .memw_n(memw), .ctl_oe,
        .a_in(A_lo), .a_out, .a_oe,
        .d_in({DB_hi, DB_lo}), .d_out, .d_oe,
        .dreq({DREQ3, DREQ2, DREQ1, DREQ0}), .dack, .hrq(HRQ), .hlda(HLDA),
        .ready(READY), .aen(AEN), .adstb(ADSTB), .eop_n(EOP_n), .eop_pull
    );

    assign {DACK3, DACK2, DACK1, DACK0} = dack;

    assign IOR_n  = ctl_oe ? ior_o : 1'bz;
    assign IOW_n  = ctl_oe ? iow_o : 1'bz;
    assign MEMR_n = ctl_oe ? memr  : 1'bz;
    assign MEMW_n = ctl_oe ? memw  : 1'bz;
    for (genvar i = 0; i < 5; i++) begin : g_dlo
        assign DB_lo[i] = d_oe ? d_out[i] : 1'bz;
    end
    for (genvar i = 5; i < 8; i++) begin : g_dhi
        assign DB_hi[i] = d_oe ? d_out[i] : 1'bz;
    end
    for (genvar i = 0; i < 4; i++) begin : g_alo
        assign A_lo[i] = a_oe ? a_out[i] : 1'bz;
    end
    for (genvar i = 4; i < 8; i++) begin : g_ahi
        assign A_hi[i] = a_oe ? a_out[i] : 1'bz;
    end
    assign EOP_n = eop_pull ? 1'b0 : 1'bz;

    logic unused;
    assign unused = PIN5;
endmodule

`default_nettype wire
