// i8259a_pins.sv - pad layer for the 28-pin DIP 8259A.
//
// Pin numbers from Table 1, "Pin Description" (p. 2-121), EXTRACTED with
// tools/pin_desc.py from its Symbol and Pin No. columns, not typed: 28 of
// 28 pins, each once, and they agree with Figure 2, the pin
// configuration drawing on p. 2-120 (whose own text layer is too
// damaged to extract). The command is tools/pins/i8259a.sh and the table
// is in doc/i8259a.md.
//
// Pad types (Table 1, p. 2-121; pp. 2-123, 2-133, 2-134):
//   D7..D0    three-state, bidirectional (p. 2-123): driven on a read and
//             on an INTA pulse this chip answers
//   CAS2..0   outputs on a master, inputs on a slave (p. 2-121): driven
//             only when this chip is a master
//   SP/EN     input SP (1 = master) when not buffered; output EN, low
//             while D7..D0 are driven, in buffered mode (p. 2-121, 2-133)
//   INT       output, driven both ways (VOH(INT), p. 2-134)
//   IR7..IR0  inputs with an internal pull-up: Figure 9 (p. 2-131) draws
//             a resistor from the IR pin to the supply and IIR is
//             -300 uA at 0 V (p. 2-134). Named here as tri1.
//   /CS, /WR, /RD, /INTA, A0: inputs. Table 1 types /WR as "O"; it is an
//             input (Figure 1 and the text, p. 2-123), a misprint.
//
// This file has no logic: every decision is in i8259a_bus/i8259a.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8259a_pins (
    input  var logic       clk,      // core clock, not a package pin
    input  var logic       rst,      // power-on, not a package pin
    input  var logic       CS_n,     // pin 1  /CS
    input  var logic       WR_n,     // pin 2  /WR
    input  var logic       RD_n,     // pin 3  /RD
    inout  tri   [7:0]     D,        // pins 4..11: D7 = pin 4, D0 = pin 11
    inout  tri   [1:0]     CAS_lo,   // pins 12, 13: CAS0, CAS1
    // pin 14 GND
    inout  tri             CAS2,     // pin 15
    inout  tri             SP_EN_n,  // pin 16 /SP / /EN
    output var logic       INT,      // pin 17
    input  tri1  [7:0]     IR,       // pins 18..25: IR0 = pin 18, IR7 = pin 25 (pull-ups)
    input  var logic       INTA_n,   // pin 26 /INTA
    input  var logic       A0        // pin 27
    // pin 28 VCC
);
    logic [7:0] d_out;
    logic       d_oe;
    logic [2:0] cas_out;
    logic       cas_oe, en_out, en_oe;

    i8259a_bus u (
        .clk, .rst,
        .cs_n(CS_n), .wr_n(WR_n), .rd_n(RD_n), .a0(A0),
        .d_in(D), .d_out, .d_oe,
        .inta_n(INTA_n),
        .ir(IR), .intr(INT),
        .cas_in({CAS2, CAS_lo}), .cas_out, .cas_oe,
        .sp_en_in(SP_EN_n), .sp_en_out(en_out), .sp_en_oe(en_oe)
    );

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    assign CAS_lo[0] = cas_oe ? cas_out[0] : 1'bz;
    assign CAS_lo[1] = cas_oe ? cas_out[1] : 1'bz;
    assign CAS2      = cas_oe ? cas_out[2] : 1'bz;
    assign SP_EN_n   = en_oe  ? en_out     : 1'bz;
endmodule

`default_nettype wire
