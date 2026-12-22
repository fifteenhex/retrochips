// ncr53c710_pins.sv - pad layer for the 160-pin QFP 53C710.
//
// Pin numbers from figure 1-2 of the NCR 53C710 Data Manual (June 1992,
// p. 1-4), EXTRACTED with tools/qfp_glyphs.py (tools/pins/ncr53c710.sh):
// all 160 numbers found once each. The table, what the tool read and what
// the rendering shows where the two differ, is in doc/ncr53c710.md.
//
// Pad types, from the Electrical Specifications Manual (June 1992, DC
// characteristics, pp. 1-3) and table 3-1 of the data manual:
//   inputs              BG/, BOFF/, RESET/, CS/, BS, BIG_LIT/, BCLK, SCLK
//   push-pull outputs   SDIR7-0, SDIRP, BSYDIR, SELDIR, RSTDIR, TGS, IGS,
//                       FETCH/, IRQ/, SLACK/, MASTER/
//   tri-state outputs   A31-6, FC2-0, SC1-0, UPS0-TT0/, CBREQ/-TT1/, BR/
//   bidirectional       A5-0, D31-0, DP3-0, DS/-DLE, AS/-TS/, R_W/, SIZ1-0,
//                       BERR/-TEA/, HALT/-TIP/, BGACK/-BB/, CBACK/-TBI/,
//                       STERM/-TA/
//   SCSI, open drain    SD7-0/, SDP/, BSY/, SEL/, RST/, REQ/, ACK/, ATN/,
//   (48 mA, single      MSG/, C/D, I/O; RST/ has an internal 10K pull-up
//   ended)              (p. 3). TolerANT active negation (CTEST0 EAN)
//                       is not modelled: doc, gaps.
//
// This file has no logic: every decision is in ncr53c710_bus/ncr53c710.
// Supplies: VSS pins 2 9 15 22 31 46 54 61 69 75 82 96 109 113 118 123
// 128 136 143 149 156; VDD pins 6 19 39 49 64 79 99 139 153.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr53c710_pins #(
    parameter int unsigned STO_TICKS = 6250000
) (
    input  var logic   clk,          // core clock, not a package pin
    // A31..A6: 24,23,21,20,18,17,16,14,13,12,11,10,8,7,5,4,3,1,160,159,
    // 158,157,155,154,152,151; A5..A0: 150,148,147,146,145,144
    inout  tri   [31:0] A,
    // D31..D0: 42,43,44,45,47,48,50,51,53,55,56,57,58,59,60,62,
    //          65,66,67,68,70,71,72,73,76,77,78,80,81,83,84,85
    inout  tri   [31:0] D,
    inout  tri         DP3_ABRT_n,   // pin 52
    inout  tri   [2:0] DP,           // DP2 pin 63, DP1 pin 74, DP0 pin 86
    inout  tri         AS_n,         // pin 25  AS/-TS/
    inout  tri   [1:0] SIZ,          // SIZ1 pin 26, SIZ0 pin 27
    output tri   [2:0] FC,           // FC2-TM2 28, FC1-TM1 29, FC0-TM0 30
    inout  tri         R_W_n,        // pin 32
    output tri         CBREQ_n,      // pin 33  CBREQ/-TT1/
    output tri         UPS0,         // pin 34  UPS0-TT0/
    inout  tri         CBACK_n,      // pin 35  CBACK/-TBI/
    inout  tri         STERM_n,      // pin 36  STERM/-TA/
    inout  tri         BERR_n,       // pin 37  BERR/-TEA/
    output var logic   MASTER_n,     // pin 38
    inout  tri         HALT_n,       // pin 40  HALT/-TIP/
    input  var logic   BCLK,         // pin 41
    inout  tri         DS_n,         // pin 87  DS/-DLE
    output tri   [1:0] SC,           // SC0 pin 88, SC1 pin 89
    input  var logic   BIG_LIT_n,    // pin 90
    input  var logic   BS,           // pin 91
    output var logic   SLACK_n,      // pin 92
    input  var logic   CS_n,         // pin 93
    input  var logic   RESET_n,      // pin 94
    input  var logic   BOFF_n,       // pin 95 (not modelled: doc, gaps)
    output var logic   FETCH_n,      // pin 97
    inout  tri         BGACK_n,      // pin 98  BGACK/-BB/
    input  var logic   BG_n,         // pin 100
    output tri         BR_n,         // pin 101
    input  var logic   SCLK,         // pin 102
    output var logic   TGS,          // pin 103
    output var logic   IGS,          // pin 104
    output var logic   IRQ_n,        // pin 105
    output var logic   SELDIR,       // pin 106
    output var logic   RSTDIR,       // pin 107
    output var logic   BSYDIR,       // pin 108
    inout  tri         IO_n,         // pin 110  I/O
    inout  tri         REQ_n,        // pin 111
    inout  tri         CD_n,         // pin 112  C/D
    inout  tri         SEL_n,        // pin 114
    inout  tri         MSG_n,        // pin 115
    inout  tri1        RST_n,        // pin 116 (internal 10K pull-up)
    inout  tri         ACK_n,        // pin 117
    inout  tri         BSY_n,        // pin 119
    inout  tri         ATN_n,        // pin 120
    inout  tri         SDP_n,        // pin 121
    // SD7/..SD0/: 122,124,125,126,127,129,130,131
    inout  tri   [7:0] SD_n,
    output var logic   SDIRP,        // pin 132
    // SDIR7..SDIR0: 133,134,135,137,138,140,141,142
    output var logic [7:0] SDIR
);
    logic [31:0] a_out, d_out;
    logic        a_oe, d_oe, dp_oe, ctl_oe, mst_oe;
    logic [3:0]  dp_out;
    logic [1:0]  siz_out, sc_v;
    logic [2:0]  fc_v;
    logic        as_n_out, ds_n_out, rw_out, sterm_n_out, sterm_oe;
    logic        br_n, bgack_n_out, bgack_oe, cback_n_out, cback_oe, cbreq_n, ups0_v;
    logic [7:0]  db_pull;
    logic        dbp_pull, bsy_pull, sel_pull, atn_pull, req_pull, ack_pull;
    logic        cd_pull, io_pull, msg_pull, rst_pull;

    ncr53c710_bus #(.STO_TICKS(STO_TICKS)) u (
        .clk, .bclk(BCLK), .sclk(SCLK), .reset_n(RESET_n), .big_lit(BIG_LIT_n), .bs(BS),
        .a_in(A), .a_out, .a_oe, .d_in(D), .d_out, .d_oe,
        .dp_in({DP3_ABRT_n, DP}), .dp_out, .dp_oe,
        .siz_in(SIZ), .siz_out, .ctl_oe,
        .as_n_in(AS_n), .as_n_out, .ds_n_out, .rw_in(R_W_n), .rw_out,
        .cs_n(CS_n), .slack_n(SLACK_n),
        .sterm_n_in(STERM_n), .sterm_n_out, .sterm_oe,
        .berr_n_in(BERR_n), .halt_n_in(HALT_n),
        .br_n, .bg_n(BG_n), .boff_n(BOFF_n), .bgack_n_in(BGACK_n), .bgack_n_out, .bgack_oe,
        .master_n(MASTER_n), .fetch_n(FETCH_n), .irq_n(IRQ_n),
        .cback_n_out, .cback_oe, .cbreq_n, .fc(fc_v), .sc(sc_v), .ups0(ups0_v), .mst_oe,
        .db_n(SD_n), .dbp_n(SDP_n), .bsy_n(BSY_n), .sel_n(SEL_n), .atn_n(ATN_n),
        .req_n(REQ_n), .ack_n(ACK_n), .cd_n(CD_n), .io_n(IO_n), .msg_n(MSG_n),
        .rst_n(RST_n),
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull, .ack_pull,
        .cd_pull, .io_pull, .msg_pull, .rst_pull,
        .sdir(SDIR), .sdirp(SDIRP), .bsydir(BSYDIR), .seldir(SELDIR), .rstdir(RSTDIR),
        .igs(IGS), .tgs(TGS)
    );

    // host bus: tri-state and bidirectional pads
    for (genvar i = 0; i < 32; i++) begin : g_ad
        assign A[i] = a_oe ? a_out[i] : 1'bz;
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    for (genvar i = 0; i < 3; i++) begin : g_dp
        assign DP[i] = dp_oe ? dp_out[i] : 1'bz;
        assign FC[i] = mst_oe ? fc_v[i] : 1'bz;
    end
    assign DP3_ABRT_n = dp_oe ? dp_out[3] : 1'bz;
    assign SIZ     = ctl_oe ? siz_out : 2'bzz;
    assign AS_n    = ctl_oe ? as_n_out : 1'bz;
    assign DS_n    = ctl_oe ? ds_n_out : 1'bz;
    assign R_W_n   = ctl_oe ? rw_out : 1'bz;
    assign STERM_n = sterm_oe ? sterm_n_out : 1'bz;
    assign BGACK_n = bgack_oe ? bgack_n_out : 1'bz;
    assign CBACK_n = cback_oe ? cback_n_out : 1'bz;
    assign CBREQ_n = mst_oe ? cbreq_n : 1'bz;
    assign UPS0    = mst_oe ? ups0_v : 1'bz;
    assign SC      = mst_oe ? sc_v : 2'bzz;
    assign BR_n    = br_n;
    assign BERR_n  = 1'bz;          // the chip never ends a slave cycle with BERR/ here
    assign HALT_n  = 1'bz;          // TIP/ is Bus Mode 2: not modelled

    // SCSI: open drain
    for (genvar i = 0; i < 8; i++) begin : g_sd
        assign SD_n[i] = db_pull[i] ? 1'b0 : 1'bz;
    end
    assign SDP_n = dbp_pull ? 1'b0 : 1'bz;
    assign BSY_n = bsy_pull ? 1'b0 : 1'bz;
    assign SEL_n = sel_pull ? 1'b0 : 1'bz;
    assign ATN_n = atn_pull ? 1'b0 : 1'bz;
    assign REQ_n = req_pull ? 1'b0 : 1'bz;
    assign ACK_n = ack_pull ? 1'b0 : 1'bz;
    assign CD_n  = cd_pull  ? 1'b0 : 1'bz;
    assign IO_n  = io_pull  ? 1'b0 : 1'bz;
    assign MSG_n = msg_pull ? 1'b0 : 1'bz;
    assign RST_n = rst_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
