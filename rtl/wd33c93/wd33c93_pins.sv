// wd33c93_pins.sv - pad layer for the 40-pin DIP WD33C93A / WD33C93B.
//
// Pin numbers from the drawing on page 4 of the WD33C93A data sheet
// (1991 print), EXTRACTED with tools/dip_pins.py, not typed: all 40
// found (tools/pins/wd33c93.sh, doc/wd33c93.md "Pin table"). Overbars
// were read off the drawing rendered at 300 dpi; the B chapter's DIP
// drawing (B p.3) has every signal on the same pin.
//
// Drive types, from the pin descriptions (pp.5-6, B pp.3-5):
//   SCSI pins (/SD7../SD0, /SDP, /BSY, /SEL, /ATN, /ACK, /REQ, /MSG,
//   /C/D, /I/O): open drain, 48 mA (p.6: "All pins have open-drain
//   output drivers"); the board's terminators pull them up
//   D7..D0: three-state, driven only during a read
//   /DRQ: open drain in the DMA modes, an input in WD bus mode (p.5,
//   B p.4: a pull-up is required)
//   /DACK: an input, or the open-drain /RCS in WD bus mode (p.5)
//   /RE, /WE: inputs, or three-state outputs in WD bus mode (p.5)
//   INTRQ: an output
//   CLK, A0, ALE, /CS, /MR: inputs
// The DIP has no DP (host data parity, pin 11 of the 44-pin package
// only, p.5): the core's DP input is tied high, so host parity cannot be
// checked here and EHP must be left clear on a DIP.
//
// This file has no logic: every decision is in wd33c93_bus / wd33c93.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd33c93_pins #(
    parameter bit         WD33C93B  = 1'b0,
    parameter bit         MUXBUS    = 1'b0,
    parameter int unsigned MICROCODE = 0
) (
    input  var logic   clk,      // core clock, not a package pin
    input  var logic   rst,      // power-on, not a package pin
    inout  tri         IO_n,     // pin 1  /I/O
    inout  tri         MSG_n,    // pin 2  /MSG
    // pin 3 GND: supply
    inout  tri         CD_n,     // pin 4  /C/D
    inout  tri         BSY_n,    // pin 5  /BSY
    inout  tri         SEL_n,    // pin 6  /SEL
    input  var logic   CLK,      // pin 7
    inout  tri         DRQ_n,    // pin 8  /DRQ
    inout  tri         DACK_n,   // pin 9  /DACK (/RCS)
    output var logic   INTRQ,    // pin 10
    inout  tri   [7:0] D,        // pins 11..18 (D0 = pin 11, D7 = pin 18)
    input  var logic   A0,       // pin 19
    // pin 20 GND: supply
    input  var logic   CS_n,     // pin 21 /CS
    inout  tri         WE_n,     // pin 22 /WE
    inout  tri         RE_n,     // pin 23 /RE
    input  var logic   ALE,      // pin 24
    inout  tri         SDP_n,    // pin 25 /SDP
    inout  tri   [7:0] SD_n,     // pins 26, 27, 29..34: /SD0, /SD1, /SD2../SD7
    // pin 28 GND: supply (between /SD1 and /SD2)
    // pin 35 GND: supply
    input  var logic   MR_n,     // pin 36 /MR
    inout  tri         ATN_n,    // pin 37 /ATN
    inout  tri         ACK_n,    // pin 38 /ACK
    inout  tri         REQ_n     // pin 39 /REQ
    // pin 40 VCC: supply
);
    logic [7:0] d_out, db_pull;
    logic       d_oe, dp_out, drq_pull, re_oe, we_oe, rcs_pull;
    logic       dbp_pull, bsy_pull, sel_pull, atn_pull, req_pull, ack_pull,
                cd_pull, io_pull, msg_pull;

    wd33c93_bus #(.WD33C93B(WD33C93B), .MUXBUS(MUXBUS), .MICROCODE(MICROCODE)) u (
        .clk, .rst, .clk_pin(CLK), .mr_n(MR_n),
        .cs_n(CS_n), .re_n(RE_n), .we_n(WE_n), .a0(A0), .ale(ALE),
        .d_in(D), .dp_in(1'b1), .d_out, .dp_out, .d_oe,
        .dack_n(DACK_n), .drq_pull, .intrq(INTRQ),
        .re_oe, .we_oe, .rcs_pull,
        .db_n(SD_n), .dbp_n(SDP_n), .bsy_n(BSY_n), .sel_n(SEL_n), .atn_n(ATN_n),
        .req_n(REQ_n), .ack_n(ACK_n), .cd_n(CD_n), .io_n(IO_n), .msg_n(MSG_n),
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull, .ack_pull,
        .cd_pull, .io_pull, .msg_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign D[i]    = d_oe ? d_out[i] : 1'bz;
        assign SD_n[i] = db_pull[i] ? 1'b0 : 1'bz;
    end
    assign SDP_n  = dbp_pull ? 1'b0 : 1'bz;
    assign BSY_n  = bsy_pull ? 1'b0 : 1'bz;
    assign SEL_n  = sel_pull ? 1'b0 : 1'bz;
    assign ATN_n  = atn_pull ? 1'b0 : 1'bz;
    assign ACK_n  = ack_pull ? 1'b0 : 1'bz;
    assign REQ_n  = req_pull ? 1'b0 : 1'bz;
    assign CD_n   = cd_pull  ? 1'b0 : 1'bz;
    assign IO_n   = io_pull  ? 1'b0 : 1'bz;
    assign MSG_n  = msg_pull ? 1'b0 : 1'bz;
    assign DRQ_n  = drq_pull ? 1'b0 : 1'bz;
    assign DACK_n = rcs_pull ? 1'b0 : 1'bz;
    // WD bus mode would drive /RE and /WE; never (a gap)
    assign RE_n   = re_oe ? 1'b1 : 1'bz;
    assign WE_n   = we_oe ? 1'b1 : 1'bz;
    wire unused = dp_out;
endmodule

`default_nettype wire
