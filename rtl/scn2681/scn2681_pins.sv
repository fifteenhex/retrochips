// scn2681_pins.sv - pad layer for the 40-pin SCN2681 DIP (SCN2681AC1I40 /
// SCN2681AC1N40, p. 2-190).
//
// Pin numbers from the 40-pin DIP drawing on p. 2-189, EXTRACTED with
// tools/dip_boxed.py (the drawing is a scan with no text layer, its numbers
// in boxes): all 40 pins found, each exactly once. The table and the
// repairs are in doc/scn2681.md; tools/pins/scn2681.sh re-runs it.
//
// Pad drive types, from the pin description (pp. 2-190, 2-191), OPCR
// (p. 2-200) and the DC characteristics (p. 2-202):
//   D7..D0    three-state, driven only on a selected read
//   INTRN     open drain, no internal pull-up ("Active low, open drain")
//   OP7..OP4  push-pull as port bits; OPEN DRAIN ("open collector") when
//             OPCR[7..4] gives them a TxRDY/RxRDY/FFULL function
//   OP3       push-pull; open drain as the counter/timer output (OPCR[3:2] = 01)
//   OP2..OP0, TxDA, TxDB  push-pull
//   every other signal pin a TTL input; X1/CLK an oscillator or clock
//   input (4.0 V high, p. 2-202), X2 the crystal's other side
//
// This file has no logic: every decision is in scn2681_bus/scn2681.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681_pins (
    input  var logic clk,          // core clock, not a package pin
    input  var logic A0,           // pin  1
    input  var logic IP3,          // pin  2
    input  var logic A1,           // pin  3
    input  var logic IP1,          // pin  4
    input  var logic A2,           // pin  5
    input  var logic A3,           // pin  6
    input  var logic IP0,          // pin  7
    input  var logic WRN,          // pin  8
    input  var logic RDN,          // pin  9
    input  var logic RXDB,         // pin 10
    output var logic TXDB,         // pin 11
    output tri       OP1,          // pin 12
    output tri       OP3,          // pin 13
    output tri       OP5,          // pin 14
    output tri       OP7,          // pin 15
    inout  tri       D1,           // pin 16
    inout  tri       D3,           // pin 17
    inout  tri       D5,           // pin 18
    inout  tri       D7,           // pin 19
    // pin 20 GND: supply
    output tri       INTRN,        // pin 21, open drain
    inout  tri       D6,           // pin 22
    inout  tri       D4,           // pin 23
    inout  tri       D2,           // pin 24
    inout  tri       D0,           // pin 25
    output tri       OP6,          // pin 26
    output tri       OP4,          // pin 27
    output tri       OP2,          // pin 28
    output tri       OP0,          // pin 29
    output var logic TXDA,         // pin 30
    input  var logic RXDA,         // pin 31
    input  var logic X1_CLK,       // pin 32
    // pin 33 X2: the crystal's other side; with an external clock it is
    // driven in antiphase (Figure 5, p. 2-205). No logic.
    input  var logic RESET,        // pin 34, active high
    input  var logic CEN,          // pin 35
    input  var logic IP2,          // pin 36
    input  var logic IP6,          // pin 37
    input  var logic IP5,          // pin 38
    input  var logic IP4           // pin 39
    // pin 40 VCC: supply
);
    logic [7:0] d_out, op, op_od;
    logic       d_oe, intr_pull;
    wire  [7:0] d_in = {D7, D6, D5, D4, D3, D2, D1, D0};

    scn2681_bus u (
        .clk, .reset(RESET), .x1(X1_CLK), .cen_n(CEN), .rdn(RDN), .wrn(WRN),
        .a({A3, A2, A1, A0}), .d_in, .d_out, .d_oe,
        .rxda(RXDA), .rxdb(RXDB), .txda(TXDA), .txdb(TXDB),
        .ip({IP6, IP5, IP4, IP3, IP2, IP1, IP0}), .op, .op_od, .intr_pull
    );

    assign D0 = d_oe ? d_out[0] : 1'bz;
    assign D1 = d_oe ? d_out[1] : 1'bz;
    assign D2 = d_oe ? d_out[2] : 1'bz;
    assign D3 = d_oe ? d_out[3] : 1'bz;
    assign D4 = d_oe ? d_out[4] : 1'bz;
    assign D5 = d_oe ? d_out[5] : 1'bz;
    assign D6 = d_oe ? d_out[6] : 1'bz;
    assign D7 = d_oe ? d_out[7] : 1'bz;

    // an OP pin in an open-drain function drives only its low level
    assign OP0 = op_od[0] && op[0] ? 1'bz : op[0];
    assign OP1 = op_od[1] && op[1] ? 1'bz : op[1];
    assign OP2 = op_od[2] && op[2] ? 1'bz : op[2];
    assign OP3 = op_od[3] && op[3] ? 1'bz : op[3];
    assign OP4 = op_od[4] && op[4] ? 1'bz : op[4];
    assign OP5 = op_od[5] && op[5] ? 1'bz : op[5];
    assign OP6 = op_od[6] && op[6] ? 1'bz : op[6];
    assign OP7 = op_od[7] && op[7] ? 1'bz : op[7];

    assign INTRN = intr_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
