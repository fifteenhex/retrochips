// i82072_pins.sv - pad layer for the 40-pin DIP Intel 82072.
//
// Pin numbers from the data sheet's Table 1, "82072 Pin Description"
// (290122-002 pp. 3-33..3-35), EXTRACTED with tools/pin_desc.py, not
// typed: all 40 found, each once (tools/pins/i82072.sh, doc/i82072.md).
// Active-low names (/DACK, /RD, /WR, /CS) were read off the rendered
// table and pinout, whose overbars the text layer does not carry. The
// 44-pin PLCC is not modelled.
//
// Drive types, from the same table and the D.C. characteristics (p. 3-67,
// VOH and VOL for every output, a float leakage for the data bus only):
//   DB7..DB0  three-state, driven only during a read of this chip
//   DRQ, INT, WE, MFM, MOTOR, HDSEL, DS1, DS0, WRDATA, HDL, STP, DIR,
//   VCO/LD: push-pull outputs, always driven. The drive cable needs the
//   open-collector buffers of Figure 8 (p. 3-44), which are the board's.
//   everything else: inputs. X1 takes the 24 MHz clock (or a crystal with
//   X2, p. 3-37); X2 is left open with a clock on X1 and carries nothing
//   here.
//
// This file has no logic: every decision is in i82072_bus/i82072.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82072_pins (
    input  var logic   clk,          // core clock, not a package pin
    input  var logic   DACK_n,       // pin 1
    input  var logic   RD_n,         // pin 2
    input  var logic   WR_n,         // pin 3
    input  var logic   CS_n,         // pin 4
    input  var logic   A0,           // pin 5
    inout  tri   [7:0] DB,           // pins 6..13 (DB0 = pin 6, DB7 = pin 13)
    output var logic   DRQ,          // pin 14
    input  var logic   TC,           // pin 15
    input  var logic   IDX,          // pin 16
    output var logic   INT,          // pin 17
    input  var logic   RESET,        // pin 18
    input  var logic   X1,           // pin 19
    input  var logic   X2,           // pin 20 (crystal; unused with a clock on X1)
    // pin 21 VSS: supply
    input  var logic   DW,           // pin 22
    input  var logic   RDDATA,       // pin 23
    output var logic   VCO_LD,       // pin 24
    // pin 25 VSS: supply
    // pin 26 AVSS: the data separator's ground
    output var logic   WE,           // pin 27
    output var logic   MFM,          // pin 28
    output var logic   MOTOR,        // pin 29
    output var logic   HDSEL,        // pin 30
    output var logic   DS1,          // pin 31
    output var logic   DS0,          // pin 32
    output var logic   WRDATA,       // pin 33
    input  var logic   TRK0,         // pin 34
    input  var logic   WP,           // pin 35
    input  var logic   RDY,          // pin 36
    output var logic   HDL,          // pin 37
    output var logic   STP,          // pin 38
    output var logic   DIR           // pin 39
    // pin 40 VCC: supply
);
    logic [7:0] d_out;
    logic       d_oe;
    logic [1:0] ds;

    i82072_bus u (
        .clk, .reset(RESET), .x1(X1),
        .cs_n(CS_n), .rd_n(RD_n), .wr_n(WR_n), .a0(A0), .dack_n(DACK_n), .tc(TC),
        .d_in(DB), .d_out, .d_oe, .drq(DRQ), .intr(INT),
        .idx(IDX), .trk0(TRK0), .wp(WP), .rdy(RDY), .rddata(RDDATA), .dw(DW),
        .ds, .hdsel(HDSEL), .motor(MOTOR), .hdl(HDL), .stp(STP), .dir(DIR),
        .we(WE), .wrdata(WRDATA), .mfm(MFM), .vco_ld(VCO_LD)
    );
    assign DS1 = ds[1];
    assign DS0 = ds[0];

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign DB[i] = d_oe ? d_out[i] : 1'bz;
    end

    wire unused = &{1'b0, X2};
endmodule

`default_nettype wire
