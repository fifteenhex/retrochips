// z85c30_pins.sv - pad layer for the 40-pin DIP Z85C30.
//
// Pin numbers from Zilog's "Z85C30 DIP Pin Assignments" (figure 2 of
// the Z80C30/Z85C30 product specification, page 2-4 of the 1995 Serial
// Communications Controllers data book), EXTRACTED with tools/dip_ocr.py
// (tools/pins/z85c30.sh): all 40 pins, each once, with eight words read
// from the rendering and pin 1 numbered from the pin it faces. The table,
// every reading and the cross-check against AMD's drawing are in
// doc/z85c30.md. The 44-pin PLCC is not extracted.
//
// Pad drive types, from the Am85C30 Technical Manual (1992), section
// 1.5 (pp. 1-8 to 1-10):
//   D7..D0          three-state; driven while /CE and /RD are low, or
//                   during an interrupt acknowledge with /RD low
//   /INT            open drain, needs a pull-up
//   IEO             push-pull output
//   /INTACK, IEI    inputs; the manual says the part malfunctions if
//                   either is left floating, so the board must pull up
//   TxD, /RTS, /DTR//REQ   outputs
//   /TRxC, /SYNC    inputs or outputs, under program control
//   /W//REQ         push-pull in Request mode; open drain in Wait mode,
//                   which the core does not model (doc/z85c30.md, gaps),
//                   so in Wait mode the pad floats
//   /RTxC, RxD, /CTS, /DCD, PCLK   inputs
//
// This file has no logic: every decision is in z85c30_bus/z85c30.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module z85c30_pins (
    input  var logic clk,      // core clock, not a package pin
    input  var logic por,      // FPGA reset, not a package pin
    // pin 9 +5V, pin 31 GND: supplies
    inout  tri   [7:0] D,      // D0 40, D1 1, D2 39, D3 2, D4 38, D5 3, D6 37, D7 4
    output tri         INT_n,  // pin 5, open drain
    output tri         IEO,    // pin 6
    input  var logic   IEI,    // pin 7
    input  var logic   INTACK_n, // pin 8
    inout  tri         W_REQA_n, // pin 10
    inout  tri         SYNCA_n,  // pin 11
    input  var logic   RTxCA_n,  // pin 12
    input  var logic   RxDA,     // pin 13
    inout  tri         TRxCA_n,  // pin 14
    output tri         TxDA,     // pin 15
    output tri         DTR_REQA_n, // pin 16
    output tri         RTSA_n,   // pin 17
    input  var logic   CTSA_n,   // pin 18
    input  var logic   DCDA_n,   // pin 19
    input  var logic   PCLK,     // pin 20
    input  var logic   DCDB_n,   // pin 21
    input  var logic   CTSB_n,   // pin 22
    output tri         RTSB_n,   // pin 23
    output tri         DTR_REQB_n, // pin 24
    output tri         TxDB,     // pin 25
    inout  tri         TRxCB_n,  // pin 26
    input  var logic   RxDB,     // pin 27
    input  var logic   RTxCB_n,  // pin 28
    inout  tri         SYNCB_n,  // pin 29
    inout  tri         W_REQB_n, // pin 30
    input  var logic   D_C,      // pin 32, D//C
    input  var logic   CE_n,     // pin 33
    input  var logic   A_B,      // pin 34, A//B
    input  var logic   WR_n,     // pin 35
    input  var logic   RD_n      // pin 36
);
    logic [7:0] d_out;
    logic       d_oe, ieo, int_pull;
    logic [1:0] txd, rts_n, dtr_req_n, trxc_out, trxc_oe, sync_n_out, sync_n_oe,
                wreq_n_out, wreq_oe;

    // [1] = channel A, [0] = channel B, as in the core
    z85c30_bus u (
        .clk, .por, .ce_n(CE_n), .rd_n(RD_n), .wr_n(WR_n), .ab(A_B), .dc(D_C),
        .d_in(D), .d_out, .d_oe, .intack_n(INTACK_n), .iei(IEI), .ieo, .int_pull,
        .pclk(PCLK), .rtxc({RTxCA_n, RTxCB_n}), .rxd({RxDA, RxDB}),
        .txd, .rts_n, .cts_n({CTSA_n, CTSB_n}), .dtr_req_n,
        .dcd_n({DCDA_n, DCDB_n}), .trxc_in({TRxCA_n, TRxCB_n}), .trxc_out, .trxc_oe,
        .sync_n_in({SYNCA_n, SYNCB_n}), .sync_n_out, .sync_n_oe, .wreq_n_out, .wreq_oe
    );

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    assign INT_n      = int_pull ? 1'b0 : 1'bz;
    assign IEO        = ieo;
    assign TxDA       = txd[1];
    assign TxDB       = txd[0];
    assign RTSA_n     = rts_n[1];
    assign RTSB_n     = rts_n[0];
    assign DTR_REQA_n = dtr_req_n[1];
    assign DTR_REQB_n = dtr_req_n[0];
    assign TRxCA_n    = trxc_oe[1]   ? trxc_out[1]   : 1'bz;
    assign TRxCB_n    = trxc_oe[0]   ? trxc_out[0]   : 1'bz;
    assign SYNCA_n    = sync_n_oe[1] ? sync_n_out[1] : 1'bz;
    assign SYNCB_n    = sync_n_oe[0] ? sync_n_out[0] : 1'bz;
    assign W_REQA_n   = wreq_oe[1]   ? wreq_n_out[1] : 1'bz;
    assign W_REQB_n   = wreq_oe[0]   ? wreq_n_out[0] : 1'bz;
endmodule

`default_nettype wire
