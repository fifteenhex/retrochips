// wd1772_pins.sv - pad layer for the 28-pin DIP WD1772 / WD1770.
//
// Pin numbers from the "PIN DESIGNATION" drawing on page 43 of the
// WD1770/1772 data sheet (1984 Storage Management Products handbook),
// EXTRACTED from the scan with tools/dip_scan.py (tools/pins/wd1772.sh):
// all 28 pins found, each once. The table is in doc/wd1772.md. The
// overbars on /CS, /MR, /RD, /TR00, /IP, /WPRT and /DDEN, and the one over
// the W of R/W, were found in the picture by the tool and confirmed by
// looking at the rendering.
//
// Pad drive types (pp. 44-46, 60):
//   DAL7..DAL0   three-state: "output drivers when /CS and R/W = 1 are
//                active or act as input receivers when /CS and R/W = 0"
//                (p. 46); each drives one TTL load
//   /MR, /TR00, /IP, /WPRT, /DDEN
//                inputs with an internal pull-up (p. 44; Rpu 100..1700 uA,
//                p. 61); named here as tri1, a board model supplies it
//   /CS, R/W, A0, A1, CLK, /RD   inputs
//   INTRQ, DRQ, STEP, DIRC, MO, WG, WD   outputs, always driven (p. 44;
//                no open-drain output is described)
//
// This file has no logic: every decision is in wd1772_bus/wd1772.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd1772_pins #(
    parameter bit WD1770 = 1'b0
) (
    input  var logic       clk,       // core clock, not a package pin
    input  var logic       CS_n,      // pin  1 /CS
    input  var logic       RW,        // pin  2 R/W (W active low)
    input  var logic       A0,        // pin  3
    input  var logic       A1,        // pin  4
    inout  tri       [7:0] DAL,       // pins 12..5 (DAL0 = pin 5, DAL7 = pin 12)
    input  tri1            MR_n,      // pin 13 /MR, pull-up
    // pin 14 GND, pin 15 VCC (+5 V): supplies
    output var logic       STEP,      // pin 16
    output var logic       DIRC,      // pin 17
    input  var logic       CLK,       // pin 18, 8 MHz
    input  var logic       RD_n,      // pin 19 /RD, raw read data
    output var logic       MO,        // pin 20 motor on
    output var logic       WG,        // pin 21 write gate
    output var logic       WD,        // pin 22 write data
    input  tri1            TR00_n,    // pin 23 /TR00, pull-up
    input  tri1            IP_n,      // pin 24 /IP, pull-up
    input  tri1            WPRT_n,    // pin 25 /WPRT, pull-up
    input  tri1            DDEN_n,    // pin 26 /DDEN, pull-up (open = FM)
    output var logic       DRQ,       // pin 27
    output var logic       INTRQ      // pin 28
);
    logic [7:0] dal_out;
    logic       dal_oe;

    wd1772_bus #(.WD1770(WD1770)) u (
        .clk, .clk_pin(CLK), .mr_n(MR_n), .cs_n(CS_n), .rw(RW), .a({A1, A0}),
        .dal_in(DAL), .dal_out, .dal_oe, .drq(DRQ), .intrq(INTRQ),
        .rd_n(RD_n), .ip_n(IP_n), .tr00_n(TR00_n), .wprt_n(WPRT_n), .dden_n(DDEN_n),
        .step(STEP), .dirc(DIRC), .mo(MO), .wg(WG), .wd(WD)
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign DAL[i] = dal_oe ? dal_out[i] : 1'bz;
    end
endmodule

`default_nettype wire
