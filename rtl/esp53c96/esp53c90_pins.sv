// esp53c90_pins.sv - pad layer for the 68-pin PLCC NCR 53C90 (and 53C90A,
// which has the same pinout; build with REGSET = 1).
//
// Pin numbers from figure 2, p. 2, of the NCR 53C90A/53C90B data sheet
// (1991), "NCR 53C90 and 53C90A Pin Configurations", EXTRACTED with
// tools/qfp_seq.py, not typed: all 68 found, each once
// (tools/pins/esp53c90.sh, doc/esp53c90.md). They agree pin for pin with
// the original 53C90's own pin description tables (1988 data book
// pp. 25-27). The drawing marks an active-low signal with a trailing
// "/"; C/DO, I/OO, C/DI and I/OI carry their slash inside the name and
// are active low too (53C90 p. 27, 53C90A table 2).
//
// Drive types (53C90 pp. 25-27, 53C90A tables 1-4, pp. 4-6), SINGLE-ENDED
// MODE (DIFFM low):
//   SDO7-0/, SDOP/, SELO/, BSYO/, REQO/, ACKO/, MSGO/, C/DO, I/OO, ATNO/,
//   RSTO/:   48 mA open drain; the cable's terminators are the pull-ups.
//            On the board each is tied to its SDI or *I/ partner.
//   SDI7-0/, SDIP/: Schmitt inputs in this mode (bidirectional only in
//            differential mode); SELI/ .. RSTI/: Schmitt inputs
//   DB7-0:   three-state, driven only during a read of the chip, with a
//            pull-up in each pad ("12.5K ohm minimum", p. 25)
//   INT/:    open drain
//   DREQ, RESETO, IGS, TGS: outputs (the 53C90A's DREQ can be put in high
//            impedance by config 2 bit 4: a gap, doc/esp53c90.md)
//   A3-A0, CS/, RD/, WR/, DACK/, RESET, CLK, DIFFM: inputs
//
// DIFFM high (differential mode) turns SDI into a bidirectional bus and
// SDO into transceiver enables (p. 28); that mode is not modelled and the
// pin is only taken. CLK is the chip's clock; the core runs on `clk` and
// takes one CLK per `clk_en`, which the board makes from it (one clock
// enable per CLK period), so `clk` and `clk_en` are not package pins.
//
// This file has no logic: every decision is in esp53c90_bus/esp53c96.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c90_pins #(
    parameter int unsigned REGSET = 0
) (
    input  var logic       clk,      // core clock, not a package pin
    input  var logic       clk_en,   // one per CLK period (pin 51), not a pin
    inout  tri1  [3:0]     DB_lo,    // pins 68..65: DB3 = pin 68, DB0 = pin 65 (pull-ups)
    inout  tri1  [7:4]     DB_hi,    // pins 4..1:   DB7 = pin 4,  DB4 = pin 1  (pull-ups)
    input  var logic       DIFFM,    // pin 5 (single-ended only: see above)
    inout  tri   [7:0]     SDI_n,    // pins 13..6: SDI7/ = pin 13, SDI0/ = pin 6
    inout  tri             SDIP_n,   // pin 14
    // pin 15 VDD, pin 16 VSS: supplies
    output tri   [3:0]     SDO_lo_n, // pins 20..17: SDO3/ = pin 20, SDO0/ = pin 17, open drain
    // pin 21 VSS: supply
    output tri   [7:4]     SDO_hi_n, // pins 25..22: SDO7/ = pin 25, SDO4/ = pin 22, open drain
    output tri             SDOP_n,   // pin 26, open drain
    // pin 27 VSS: supply
    output tri             SELO_n,   // pin 28, open drain
    output tri             BSYO_n,   // pin 29, open drain
    output tri             REQO_n,   // pin 30, open drain
    output tri             ACKO_n,   // pin 31, open drain
    // pin 32 VSS: supply
    output tri             MSGO_n,   // pin 33, open drain
    output tri             CDO_n,    // pin 34 (C/DO), open drain
    output tri             IOO_n,    // pin 35 (I/OO), open drain
    output tri             ATNO_n,   // pin 36, open drain
    output tri             RSTO_n,   // pin 37, open drain
    // pin 38 VSS: supply
    input  var logic       SELI_n,   // pin 39
    input  var logic       BSYI_n,   // pin 40
    input  var logic       REQI_n,   // pin 41
    input  var logic       ACKI_n,   // pin 42
    input  var logic       MSGI_n,   // pin 43
    input  var logic       CDI_n,    // pin 44 (C/DI)
    input  var logic       IOI_n,    // pin 45 (I/OI)
    input  var logic       ATNI_n,   // pin 46
    input  var logic       RSTI_n,   // pin 47
    // pin 48 VDD: supply
    output var logic       TGS,      // pin 49
    output var logic       IGS,      // pin 50
    // pin 51 CLK: as clk_en, above
    input  var logic       DACK_n,   // pin 52
    output var logic       DREQ,     // pin 53
    input  var logic       WR_n,     // pin 54
    input  var logic       RD_n,     // pin 55
    input  var logic       CS_n,     // pin 56
    input  var logic [3:0] A,        // pins 60..57: A3 = pin 60, A0 = pin 57
    output tri             INT_n,    // pin 61, open drain
    output var logic       RESETO,   // pin 62
    input  var logic       RESET     // pin 63
    // pin 64 VSS: supply
);
    logic [7:0] d_out, db_pull;
    logic       d_oe, int_pull, dbp_pull, bsy_pull, sel_pull, atn_pull, req_pull,
                ack_pull, cd_pull, io_pull, msg_pull, rst_pull;

    esp53c90_bus #(.REGSET(REGSET)) u (
        .clk, .clk_en, .reset(RESET),
        .cs_n(CS_n), .rd_n(RD_n), .wr_n(WR_n), .a(A),
        .d_in({DB_hi, DB_lo}), .d_out, .d_oe,
        .dack_n(DACK_n), .drq(DREQ), .int_pull, .reseto(RESETO), .igs(IGS), .tgs(TGS),
        .db_n(SDI_n), .dbp_n(SDIP_n), .bsy_n(BSYI_n), .sel_n(SELI_n), .atn_n(ATNI_n),
        .req_n(REQI_n), .ack_n(ACKI_n), .cd_n(CDI_n), .io_n(IOI_n), .msg_n(MSGI_n),
        .rst_n(RSTI_n),
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull
    );

    for (genvar i = 0; i < 4; i++) begin : g_d
        assign DB_lo[i]     = d_oe ? d_out[i] : 1'bz;
        assign DB_hi[i + 4] = d_oe ? d_out[i + 4] : 1'bz;
    end
    // open drain: pull low or let go
    for (genvar i = 0; i < 4; i++) begin : g_sdo
        assign SDO_lo_n[i]     = db_pull[i] ? 1'b0 : 1'bz;
        assign SDO_hi_n[i + 4] = db_pull[i + 4] ? 1'b0 : 1'bz;
    end
    assign SDOP_n = dbp_pull ? 1'b0 : 1'bz;
    assign SELO_n = sel_pull ? 1'b0 : 1'bz;
    assign BSYO_n = bsy_pull ? 1'b0 : 1'bz;
    assign REQO_n = req_pull ? 1'b0 : 1'bz;
    assign ACKO_n = ack_pull ? 1'b0 : 1'bz;
    assign MSGO_n = msg_pull ? 1'b0 : 1'bz;
    assign CDO_n  = cd_pull  ? 1'b0 : 1'bz;
    assign IOO_n  = io_pull  ? 1'b0 : 1'bz;
    assign ATNO_n = atn_pull ? 1'b0 : 1'bz;
    assign RSTO_n = rst_pull ? 1'b0 : 1'bz;
    assign INT_n  = int_pull ? 1'b0 : 1'bz;

    wire unused_diffm = DIFFM;
endmodule

`default_nettype wire
