// i82596_pins.sv - pad layer for the 82596CA in its 132-pin PGA.
//
// Pin positions from "82596CA PGA Cross Reference by Pin Name", page 1-65
// of the 82596CA data sheet (Intel 1996 Networking databook), EXTRACTED
// with tools/pga_xref.py (tools/pins/i82596.sh), not typed: all 132
// positions found, each once, and they fill the three outer rings of a
// 14 x 14 grid exactly; the 82596DX table (290219-006 p. 7) puts its
// pins on the same 132 positions. The table and the OCR repairs are in
// doc/i82596.md.
//
// Drive types, from the pin descriptions (pp. 1-66 to 1-69):
//   D31-0, DP3-0  tri-state; driven during the data phase of a write
//   A31-2         tri-state; floated after reset, when the bus is not
//                 acquired, and at once on AHOLD
//   BE3-0, W/R, ADS, BLAST, LOCK  tri-state; floated when the bus is
//                 not acquired (and during BOFF)
//   HOLD, PCHK, INT, TxD, RTS, LPBK  always driven
// Nothing here is open drain.
//
// Supplies (the table's columns; the pin description says 17 of each,
// the table lists 16 VCC and 18 VSS):
//   VCC B6 B7 B10 C13 E2 E13 F2 G13 H2 H13 J13 K2 L13 N7 N8 N10
//   VSS A6 A7 A8 A10 E1 E14 F1 G14 H1 H14 J1 J14 K1 L14 P6 P7 P8 P10
//
// This file has no logic: the bus cycle is i82596_bus.sv.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_pins (
    input  var logic        clk,       // core clock, not a package pin
    input  var logic        CLK,       // J3
    input  var logic        RESET,     // B13
    input  var logic        LE_BE_n,   // B14 LE/BE
    input  var logic        PORT_n,    // M2
    input  var logic        CA,        // P3
    output tri              INT,       // N3 INT/INT
    // D31..D0:
    //   D31 B9, D30 C9, D29 A9, D28 C8, D27 B8, D26 A5, D25 C7, D24 B5
    //   D23 C6, D22 A4, D21 B4, D20 A3, D19 C5, D18 A2, D17 C4, D16 B3
    //   D15 A1, D14 C3, D13 B1, D12 B2, D11 D3, D10 E3, D9 C2, D8 D2, D7 F3
    //   D6 C1, D5 D1, D4 G1, D3 G3, D2 G2, D1 H3, D0 J2
    inout  tri   [31:0]     D,
    // DP3..DP0: DP3 K3, DP2 L1, DP1 L3, DP0 L2
    inout  tri   [3:0]      DP,
    output tri              PCHK_n,    // P1
    // A31..A2:
    //   A31 C14, A30 D12, A29 D13, A28 E12, A27 D14, A26 F13, A25 F12
    //   A24 F14, A23 G12, A22 K14, A21 H12, A20 M14, A19 K13, A18 J12
    //   A17 N14, A16 K12, A15 P14, A14 M13, A13 N13, A12 L12, A11 P13
    //   A10 M12, A9 N12, A8 M11, A7 P12, A6 N11, A5 P11, A4 M10, A3 M9
    //   A2 N9
    output tri   [31:2]     A,
    // BE3..BE0: BE3 P9, BE2 M8, BE1 P5, BE0 M7
    output tri   [3:0]      BE_n,
    output tri              W_R_n,     // N4 W/R
    output tri              ADS_n,     // M5
    output tri              BLAST_n,   // N2
    output tri              LOCK_n,    // M4
    input  var logic        RDY_n,     // M3 READY
    input  var logic        BRDY_n,    // M1
    input  var logic        BOFF_n,    // N6
    input  var logic        AHOLD,     // N5
    input  var logic        BS16_n,    // N1
    output tri              HOLD,      // P2
    input  var logic        HLDA,      // M6
    input  var logic        BREQ,      // P4
    input  var logic        TxC,       // C12
    input  var logic        RxC,       // B11
    input  var logic        RxD,       // B12
    input  var logic        CRS_n,     // A14
    input  var logic        CDT_n,     // A13
    input  var logic        CTS_n,     // C11
    output tri              TxD,       // A11
    output tri              RTS_n,     // C10
    output tri              LPBK_n     // A12
);
    logic [31:0] d_out;
    logic [3:0]  dp_out, be_n;
    logic [31:2] a;
    logic        d_oe, a_oe, ctl_oe, w_r, ads_n, blast_n, lock_n, pchk_n, hold;
    logic        int_o, txd, rts_n, lpbk_n;

    // TxC, RxC and RxD carry overbars in the table (both data sheets) but
    // the pin descriptions give them as plain levels: data on TxC's
    // falling edge, RxD sampled on RxC's falling edge, RxD high when idle
    // (290219-006 pp. 12-13). The pins are passed as the descriptions
    // read them.
    i82596_bus u (
        .clk, .CLK, .RESET, .LE_BE_n, .PORT_n, .CA, .INT(int_o),
        .d_in(D), .d_out, .d_oe, .dp_in(DP), .dp_out, .PCHK_n(pchk_n),
        .a, .a_oe, .be_n, .w_r, .ads_n, .blast_n, .lock_n, .ctl_oe,
        .RDY_n, .BRDY_n, .BOFF_n, .AHOLD, .BS16_n, .HOLD(hold), .HLDA, .BREQ,
        .TxC, .RxC, .RxD, .CRS_n, .CDT_n, .CTS_n,
        .TxD(txd), .RTS_n(rts_n), .LPBK_n(lpbk_n));

    for (genvar i = 0; i < 32; i++) begin : g_d
        assign D[i] = d_oe ? d_out[i] : 1'bz;
    end
    for (genvar i = 0; i < 4; i++) begin : g_dp
        assign DP[i]   = d_oe ? dp_out[i] : 1'bz;
        assign BE_n[i] = ctl_oe ? be_n[i] : 1'bz;
    end
    for (genvar i = 2; i < 32; i++) begin : g_a
        assign A[i] = a_oe ? a[i] : 1'bz;
    end
    assign W_R_n   = ctl_oe ? w_r : 1'bz;
    assign ADS_n   = ctl_oe ? ads_n : 1'bz;
    assign BLAST_n = ctl_oe ? blast_n : 1'bz;
    assign LOCK_n  = ctl_oe ? lock_n : 1'bz;
    assign PCHK_n  = pchk_n;
    assign HOLD    = hold;
    assign INT     = int_o;
    assign TxD     = txd;
    assign RTS_n   = rts_n;
    assign LPBK_n  = lpbk_n;
endmodule

`default_nettype wire
