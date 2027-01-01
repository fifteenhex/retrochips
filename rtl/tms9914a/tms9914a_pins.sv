// tms9914a_pins.sv - pad layer for the 40-pin TMS9914A (DIP, "JL"/"N").
//
// Pin numbers from the Terminal Assignments and Functions table (data
// manual pp.2-13, 2-14), EXTRACTED with tools/pin_desc.py and checked
// against the pin-assignment drawing on the same page with
// tools/dip_names.py: all 40 pins found, each exactly once, the two
// agreeing. tools/pins/tms9914a.sh re-runs both; doc/tms9914a.md has the
// table and the repairs the garbled text layer needed.
//
// Pad drive types, from the manual (p.2-13, 2-14: "p/p = push/pull
// output, o/d = open drain output with internal pull up"):
//   D0..D7 (MPU side)   three-state, driven while a read lasts
//   INT                 open drain, NO pull-up; the board supplies it
//   ACCRQ, TR, TE, CONT push-pull outputs
//   DIO1..8, DAV, NDAC, NRFD, ATN, EOI, SRQ
//                       push-pull I/O, three-state here (direction from
//                       TE and CONT as the transceivers have it; see
//                       tms9914a_bus.sv, unverified)
//   REN, IFC            open drain with internal pull-up (tri1)
//   CE, WE, DBIN, RS0..2, ACCGR, RESET, CLK   inputs
//
// The cable side is negative logic: a low pin is a TRUE line. This
// file has no logic: every decision is in tms9914a_bus/tms9914a.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module tms9914a_pins (
    input  var logic clk,       // core clock, not a package pin
    // pin 20 VSS, pin 40 VCC: supplies
    output var logic   ACCRQ_n, // pin 1
    input  var logic   ACCGR_n, // pin 2
    input  var logic   CE_n,    // pin 3
    input  var logic   WE_n,    // pin 4
    input  var logic   DBIN,    // pin 5
    input  var logic   RS0,     // pin 6
    input  var logic   RS1,     // pin 7
    input  var logic   RS2,     // pin 8
    output tri         INT_n,   // pin 9, open drain, no pull-up
    inout  tri   [7:0] D,       // pins 17..10 (D0 = pin 17, D7 = pin 10; D0 is the MSB)
    input  var logic   CLK,     // pin 18 (phi)
    input  var logic   RESET_n, // pin 19
    output var logic   TE,      // pin 21
    inout  tri1        REN_n,   // pin 22, open drain, pull-up
    inout  tri1        IFC_n,   // pin 23, open drain, pull-up
    inout  tri         NDAC_n,  // pin 24
    inout  tri         NRFD_n,  // pin 25
    inout  tri         DAV_n,   // pin 26
    inout  tri         EOI_n,   // pin 27
    inout  tri         ATN_n,   // pin 28
    inout  tri         SRQ_n,   // pin 29
    output var logic   CONT_n,  // pin 30
    inout  tri   [7:0] DIO_n,   // pins 38..31 (DIO1 = pin 38, DIO8 = pin 31)
    output var logic   TR       // pin 39
);
    logic [7:0] d_out, dio_o;
    logic       d_oe, int_pull, dio_oe;
    logic       dav_o, dav_oe, ndac_o, ndac_oe, nrfd_o, nrfd_oe, atn_o, atn_oe,
                eoi_o, eoi_oe, srq_o, srq_oe, ren_pull, ifc_pull;

    tms9914a_bus u (
        .clk, .reset_n(RESET_n), .phi(CLK), .ce_n(CE_n), .we_n(WE_n), .dbin(DBIN),
        .rs({RS2, RS1, RS0}), .accgr_n(ACCGR_n), .accrq_n(ACCRQ_n),
        .d_in(D), .d_out, .d_oe, .int_pull, .tr(TR),
        .te(TE), .cont_n(CONT_n),
        .dio_in(DIO_n), .dio_o, .dio_oe,
        .dav_in(DAV_n), .dav_o, .dav_oe,
        .ndac_in(NDAC_n), .ndac_o, .ndac_oe,
        .nrfd_in(NRFD_n), .nrfd_o, .nrfd_oe,
        .atn_in(ATN_n), .atn_o, .atn_oe,
        .eoi_in(EOI_n), .eoi_o, .eoi_oe,
        .srq_in(SRQ_n), .srq_o, .srq_oe,
        .ren_in(REN_n), .ren_pull, .ifc_in(IFC_n), .ifc_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign D[i]     = d_oe   ? d_out[i] : 1'bz;
        assign DIO_n[i] = dio_oe ? dio_o[i] : 1'bz;
    end
    assign INT_n  = int_pull ? 1'b0 : 1'bz;
    assign REN_n  = ren_pull ? 1'b0 : 1'bz;
    assign IFC_n  = ifc_pull ? 1'b0 : 1'bz;
    assign DAV_n  = dav_oe  ? dav_o  : 1'bz;
    assign NDAC_n = ndac_oe ? ndac_o : 1'bz;
    assign NRFD_n = nrfd_oe ? nrfd_o : 1'bz;
    assign ATN_n  = atn_oe  ? atn_o  : 1'bz;
    assign EOI_n  = eoi_oe  ? eoi_o  : 1'bz;
    assign SRQ_n  = srq_oe  ? srq_o  : 1'bz;
endmodule

`default_nettype wire
