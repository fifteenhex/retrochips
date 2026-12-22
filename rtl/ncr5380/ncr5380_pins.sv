// ncr5380_pins.sv - pad layer for the 40-pin DIP NCR 5380.
//
// Pin numbers from the pinout drawing on p. 3 of the NCR 5380 SCSI
// Interface Chip Design Manual (May 1985), EXTRACTED with
// tools/dip_names.py, not typed: all 40 found, each once
// (tools/pins/ncr5380.sh, doc/ncr5380.md). The overbars the text layer
// drops were read off the rendered drawing; every SCSI pin is active low
// and so are /CS, /IOR, /IOW, /DACK, /EOP and /RESET.
//
// Drive types (pp. 6-8, 9):
//   DB7..0, DBP, BSY, SEL, ATN, ACK, RST, I/O, C/D, MSG, REQ:
//            bidirectional open collector, 48 mA (p. 8); the cable's
//            terminators are the pull-ups
//   D7..0    three-state, driven only during a read of the chip
//   DRQ, IRQ, READY: outputs, always driven (p. 9: VOH and VOL given
//            for "all other pins")
//   everything else: inputs
//
// The CMOS 53C80 (48-pin DIP or 44-pin PLCC, p. 55) has the same signals
// on other pins, five grounds and four NC pins; it adds a 30 uA pull-up
// on RST (p. 54). It needs its own pad layer; see the doc.
//
// This file has no logic: every decision is in ncr5380_bus/ncr5380.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr5380_pins (
    input  var logic       clk,      // core clock, not a package pin
    input  var logic       tick,     // the delay counters' time base, not a pin
    inout  tri             D0,       // pin 1
    inout  tri   [7:0]     DB_n,     // pins 9..2 (DB0 = pin 9, DB7 = pin 2), open collector
    inout  tri             DBP_n,    // pin 10, open collector
    // pin 11 GND: supply
    inout  tri             SEL_n,    // pin 12, open collector
    inout  tri             BSY_n,    // pin 13, open collector
    inout  tri             ACK_n,    // pin 14, open collector
    inout  tri             ATN_n,    // pin 15, open collector
    inout  tri             RST_n,    // pin 16, open collector
    inout  tri             IO_n,     // pin 17, open collector
    inout  tri             CD_n,     // pin 18, open collector
    inout  tri             MSG_n,    // pin 19, open collector
    inout  tri             REQ_n,    // pin 20, open collector
    input  var logic       CS_n,     // pin 21
    output var logic       DRQ,      // pin 22
    output var logic       IRQ,      // pin 23
    input  var logic       IOR_n,    // pin 24
    output var logic       READY,    // pin 25
    input  var logic       DACK_n,   // pin 26
    input  var logic       EOP_n,    // pin 27
    input  var logic       RESET_n,  // pin 28
    input  var logic       IOW_n,    // pin 29
    input  var logic       A0,       // pin 30
    // pin 31 VDD: supply
    input  var logic       A1,       // pin 32
    input  var logic       A2,       // pin 33
    inout  tri   [7:1]     D         // pins 34..40 (D7 = pin 34, D1 = pin 40)
);
    logic [7:0] d_out, db_pull;
    logic       d_oe, dbp_pull, bsy_pull, sel_pull, atn_pull, req_pull, ack_pull,
                cd_pull, io_pull, msg_pull, rst_pull;

    ncr5380_bus u (
        .clk, .tick, .reset_n(RESET_n),
        .cs_n(CS_n), .ior_n(IOR_n), .iow_n(IOW_n), .a({A2, A1, A0}),
        .d_in({D, D0}), .d_out, .d_oe,
        .dack_n(DACK_n), .eop_n(EOP_n), .drq(DRQ), .ready(READY), .irq(IRQ),
        .db_n(DB_n), .dbp_n(DBP_n), .bsy_n(BSY_n), .sel_n(SEL_n), .atn_n(ATN_n),
        .req_n(REQ_n), .ack_n(ACK_n), .cd_n(CD_n), .io_n(IO_n), .msg_n(MSG_n),
        .rst_n(RST_n),
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull
    );

    assign D0 = d_oe ? d_out[0] : 1'bz;
    for (genvar i = 1; i < 8; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    // open collector: pull low or let go
    for (genvar i = 0; i < 8; i++) begin : g_db
        assign DB_n[i] = db_pull[i] ? 1'b0 : 1'bz;
    end
    assign DBP_n = dbp_pull ? 1'b0 : 1'bz;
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
