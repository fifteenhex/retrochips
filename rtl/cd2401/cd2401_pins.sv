// cd2401_pins.sv - pad layer for the CL-CD2401 in its 100-pin MQFP.
//
// Pin numbers EXTRACTED from the data sheet's text (Intel 227-04631-0,
// section 3.1, the package drawing) with tools/txt_qfp.py
// (tools/pins/cd2401.sh): all 100 pins, each once, the runs of names
// paired with the runs of numbers by Table 1, which agrees on 48 of 50
// readings. The two that disagree are A[0] and A[7]: Table 1 gives
// "A[0-7] 71-78" ascending, the drawing A[7] at 71 and A[0] at 78. The
// drawing is followed here; doc/cd2401.md has the table and lists this
// as unverified.
//
// Drive types, Table 1:
//   A/D[15:0]          I/O, three-state: driven during a read or an
//                      acknowledge the chip answers
//   A[7:0]             I/O: inputs as a slave; outputs only as a DMA
//                      master (a gap), so never driven
//   AS*, DS*, R/W*, SIZ[1:0]   I/O (TS): inputs as a slave, never driven
//   DTACK*             I/O, open drain: pulled low to end a slave cycle
//   IREQ*[3:1]         I/O, open drain, external pull-ups (5.2.4)
//   BR*, BGACK*        open drain, DMA only: never pulled
//   BGOUT*             output: BGIN* passed on, as there is no bus request
//   IACKOUT*           output
//   ADLD*, AEN*        O (TS), DMA only: float (pulled up on the board, 5.6)
//   DATEN*, DATDIR*    O (TS): driven during slave cycles, float otherwise
//   BUSCLK             output
//   TXD, RTS*, TXCOUT/DTR*   outputs; RXCOUT outputs (a gap: driven low)
//   CS*, CLK, RESET*, TEST, BYTESWAP, IACKIN*, BERR*, RXD, CTS*, DSR*,
//   CD*, TXCIN, RXCIN  inputs
// TEST high (outputs high-impedance) and BYTESWAP high (the Intel map)
// are gaps; BERR* matters only to the DMA master.
//
// This file has no logic: every decision is in cd2401_bus/cd2401.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module cd2401_pins (
    input  var logic clk,        // core clock, not a package pin
    input  var logic por,        // FPGA reset, not a package pin
    // VDD 8, 45, 79, 96; GND 2, 20, 62, 70, 82, 99: supplies
    input  var logic CS_n,       // pin 1
    inout  tri       SIZ0,       // pin 3
    inout  tri       SIZ1,       // pin 4
    input  var logic CLK,        // pin 5
    output tri       BUSCLK,     // pin 6
    output tri       BR_n,       // pin 7, open drain
    input  var logic BGIN_n,     // pin 9
    output tri       BGOUT_n,    // pin 10
    input  var logic CD1_n,      // pin 11
    inout  tri       BGACK_n,    // pin 12, open drain
    inout  tri       RW_n,       // pin 13, R/W*
    inout  tri       AS_n,       // pin 14
    inout  tri       DS_n,       // pin 15
    inout  tri       DTACK_n,    // pin 16, open drain
    input  var logic IACKIN_n,   // pin 17
    input  var logic CD2_n,      // pin 18
    output tri       IACKOUT_n,  // pin 19
    inout  tri       IREQ1_n,    // pin 21, open drain
    input  var logic CD3_n,      // pin 22
    inout  tri       IREQ2_n,    // pin 23, open drain
    inout  tri       IREQ3_n,    // pin 24, open drain
    output tri       RXCOUT0,    // pin 25
    input  var logic RESET_n,    // pin 26
    output tri       DATDIR_n,   // pin 27
    output tri       DATEN_n,    // pin 28
    output tri       ADLD_n,     // pin 29
    output tri       AEN_n,      // pin 30
    input  var logic BYTESWAP,   // pin 31
    output tri       RXCOUT1,    // pin 32
    input  var logic TEST,       // pin 33
    input  var logic RXD0,       // pin 34
    input  var logic RXD1,       // pin 35
    input  var logic RXD2,       // pin 36
    output tri       RXCOUT2,    // pin 37
    input  var logic RXD3,       // pin 38
    output tri       TXD0,       // pin 39
    output tri       TXD1,       // pin 40
    output tri       TXD2,       // pin 41
    output tri       TXD3,       // pin 42
    input  var logic RXCIN0,     // pin 43
    input  var logic TXCIN0,     // pin 44
    input  var logic RXCIN1,     // pin 46
    output tri       RXCOUT3,    // pin 47
    input  var logic TXCIN1,     // pin 48
    input  var logic RXCIN2,     // pin 49
    input  var logic TXCIN2,     // pin 50
    input  var logic RXCIN3,     // pin 51
    input  var logic TXCIN3,     // pin 52
    input  var logic DSR0_n,     // pin 53
    input  var logic CTS0_n,     // pin 54
    output tri       DTR0_n,     // pin 55, TXCOUT/DTR*[0]
    output tri       RTS0_n,     // pin 56
    input  var logic DSR1_n,     // pin 57
    input  var logic CTS1_n,     // pin 58
    output tri       DTR1_n,     // pin 59
    output tri       RTS1_n,     // pin 60
    input  var logic DSR2_n,     // pin 61
    input  var logic CTS2_n,     // pin 63
    output tri       DTR2_n,     // pin 64
    output tri       RTS2_n,     // pin 65
    input  var logic DSR3_n,     // pin 66
    input  var logic CTS3_n,     // pin 67
    output tri       DTR3_n,     // pin 68
    output tri       RTS3_n,     // pin 69
    inout  tri [7:0] A,          // A7 71, A6 72, A5 73, A4 74, A3 75, A2 76, A1 77, A0 78
    inout  tri [15:0] AD,        // AD15 80, AD14 81, AD13 83, AD12 84, AD11 86 .. AD2 95,
                                 // AD1 97, AD0 98
    input  var logic CD0_n,      // pin 85
    input  var logic BERR_n      // pin 100
);
    logic [15:0] ad_out;
    logic        ad_oe, dtack_pull, daten_n, daten_oe, datdir_n, datdir_oe;
    logic        iackout_n, bgout_n, busclk;
    logic [3:1]  ireq_pull;
    logic [3:0]  txd, rts_n, dtr_n;

    cd2401_bus u (
        .clk, .por, .clk_pin(CLK), .reset_n(RESET_n), .busclk,
        .cs_n(CS_n), .ds_n(DS_n), .rw(RW_n), .siz({SIZ1, SIZ0}), .a(A), .ad_in(AD),
        .ad_out, .ad_oe, .dtack_pull, .daten_n, .daten_oe, .datdir_n, .datdir_oe,
        .iackin_n(IACKIN_n), .iackout_n, .ireq_pull, .bgin_n(BGIN_n), .bgout_n,
        .rxd({RXD3, RXD2, RXD1, RXD0}), .txd,
        .cts_n({CTS3_n, CTS2_n, CTS1_n, CTS0_n}),
        .dcd_n({CD3_n, CD2_n, CD1_n, CD0_n}),
        .dsr_n({DSR3_n, DSR2_n, DSR1_n, DSR0_n}),
        .txcin({TXCIN3, TXCIN2, TXCIN1, TXCIN0}),
        .rxcin({RXCIN3, RXCIN2, RXCIN1, RXCIN0}),
        .rts_n, .dtr_n
    );

    for (genvar i = 0; i < 16; i++) begin : g_ad
        assign AD[i] = ad_oe ? ad_out[i] : 1'bz;
    end
    assign A         = 8'bzzzzzzzz;
    assign SIZ0      = 1'bz;
    assign SIZ1      = 1'bz;
    assign RW_n      = 1'bz;
    assign AS_n      = 1'bz;
    assign DS_n      = 1'bz;
    assign DTACK_n   = dtack_pull ? 1'b0 : 1'bz;
    assign IREQ1_n   = ireq_pull[1] ? 1'b0 : 1'bz;
    assign IREQ2_n   = ireq_pull[2] ? 1'b0 : 1'bz;
    assign IREQ3_n   = ireq_pull[3] ? 1'b0 : 1'bz;
    assign BR_n      = 1'bz;
    assign BGACK_n   = 1'bz;
    assign ADLD_n    = 1'bz;
    assign AEN_n     = 1'bz;
    assign DATEN_n   = daten_oe ? daten_n : 1'bz;
    assign DATDIR_n  = datdir_oe ? datdir_n : 1'bz;
    assign BGOUT_n   = bgout_n;
    assign IACKOUT_n = iackout_n;
    assign BUSCLK    = busclk;
    assign {TXD3, TXD2, TXD1, TXD0}         = txd;
    assign {RTS3_n, RTS2_n, RTS1_n, RTS0_n} = rts_n;
    assign {DTR3_n, DTR2_n, DTR1_n, DTR0_n} = dtr_n;
    assign {RXCOUT3, RXCOUT2, RXCOUT1, RXCOUT0} = 4'b0000;

    wire unused = TEST ^ BYTESWAP ^ BERR_n;
endmodule

`default_nettype wire
