// ns16550_pins.sv - pad layer for the 40-pin DIP PC16550D / NS16550A.
//
// Pin numbers from the PC16550D data sheet's Pin Functions table
// (SNLS378C pp.4-7), EXTRACTED with tools/pin_list.py, not typed: all 40
// found, each once (tools/pins/ns16550.sh, doc/ns16550.md). Active-low
// names were read off the package drawing on p.3, whose overbars the
// text layer does not carry.
//
// Drive types, from the same pin descriptions:
//   D7..D0   three-state, driven only during a read of this chip
//   SOUT, /BAUDOUT, XOUT, DDIS, /TXRDY, /RXRDY, INTR, /RTS, /DTR,
//   /OUT1, /OUT2: push-pull outputs, always driven ("O" in the table;
//   INTR goes high and is reset low, p.5)
//   everything else: inputs. MR has a Schmitt trigger (p.5).
//
// This file has no logic: every decision is in ns16550_bus/ns16550.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ns16550_pins (
    input  var logic   clk,      // core clock, not a package pin
    inout  tri   [7:0] D,        // pins 1..8 (D0 = pin 1, D7 = pin 8)
    input  var logic   RCLK,     // pin 9
    input  var logic   SIN,      // pin 10
    output var logic   SOUT,     // pin 11
    input  var logic   CS0,      // pin 12
    input  var logic   CS1,      // pin 13
    input  var logic   CS2_n,    // pin 14
    output var logic   BAUDOUT_n,// pin 15
    input  var logic   XIN,      // pin 16
    output var logic   XOUT,     // pin 17
    input  var logic   WR_n,     // pin 18
    input  var logic   WR,       // pin 19
    // pin 20 VSS: supply
    input  var logic   RD_n,     // pin 21
    input  var logic   RD,       // pin 22
    output var logic   DDIS,     // pin 23
    output var logic   TXRDY_n,  // pin 24
    input  var logic   ADS_n,    // pin 25
    input  var logic [2:0] A,    // pins 28..26 (A0 = pin 28, A2 = pin 26)
    output var logic   RXRDY_n,  // pin 29
    output var logic   INTR,     // pin 30
    output var logic   OUT2_n,   // pin 31
    output var logic   RTS_n,    // pin 32
    output var logic   DTR_n,    // pin 33
    output var logic   OUT1_n,   // pin 34
    input  var logic   MR,       // pin 35
    input  var logic   CTS_n,    // pin 36
    input  var logic   DSR_n,    // pin 37
    input  var logic   DCD_n,    // pin 38
    input  var logic   RI_n      // pin 39
    // pin 40 VDD: supply
);
    logic [7:0] d_out;
    logic       d_oe;

    ns16550_bus u (
        .clk, .mr(MR), .xin(XIN), .xout(XOUT), .rclk(RCLK), .baudout_n(BAUDOUT_n),
        .cs0(CS0), .cs1(CS1), .cs2_n(CS2_n), .ads_n(ADS_n), .a(A),
        .rd(RD), .rd_n(RD_n), .wr(WR), .wr_n(WR_n),
        .d_in(D), .d_out, .d_oe, .ddis(DDIS),
        .sin(SIN), .sout(SOUT), .cts_n(CTS_n), .dsr_n(DSR_n), .dcd_n(DCD_n), .ri_n(RI_n),
        .dtr_n(DTR_n), .rts_n(RTS_n), .out1_n(OUT1_n), .out2_n(OUT2_n),
        .intr(INTR), .txrdy_n(TXRDY_n), .rxrdy_n(RXRDY_n)
    );

    for (genvar i = 0; i < 8; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
endmodule

`default_nettype wire
