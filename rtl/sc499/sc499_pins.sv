// sc499_pins.sv - pad layer for the SC-499 board's AT-bus edge connector J1.
//
// A board has no package; its pins are the 62-pin I/O channel connector.
// The signal-to-pin pairs are EXTRACTED from Table 3.0 (sheet 13) of
// Apollo's 008845 specification with tools/col_pairs.py
// (tools/pins/sc499.sh, doc/sc499.md): 27 entries, each once. The supplies
// are from its Table 1.0 (sheet 8). Archive's own Table 1-2 (Information
// Guide p. 7) gives the same pairs but lists neither AEN nor IRQ2.
//
// Drive types [S 12 sec. 7.1]: "All signals to the host are standard
// tri-state TTL levels". D7..D0 are driven only while a read cycle of the
// board is active; IRQ "is tri-stated when IEN is cleared" [S 22, G 12];
// DRQ is driven while jumpered (the document gives no tri-state for it).
//
// The DMA channel (pairs DRQ1-/DACK1 .. DRQ3-/DACK3) and the interrupt
// level (IRQ2..IRQ7) are jumpers [S 9 Table 2.0]: DMA_CH and IRQ_LEVEL
// here, 1 and 5 as Apollo sets them. An unjumpered DRQ or IRQ line is not
// connected (left floating). The base address jumpers A3..A9 are BASE.
//
// This file has no logic: every decision is in sc499_bus/sc499.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module sc499_pins #(
    parameter logic [9:0] BASE      = 10'h200,
    parameter int unsigned DMA_CH   = 1,
    parameter int unsigned IRQ_LEVEL = 5
) (
    input  var logic       clk,       // core clock, not a connector pin
    input  var logic       tick,      // 1 us enable, not a pin
    // B01, B10, B31 GND; B03, B29 +5 V; B09 +12 V: supplies (Table 1.0)
    inout  tri   [7:0]     D,         // A09..A02 (D0 = A09, D7 = A02)
    input  var logic       AEN,       // A11
    input  var logic [9:0] SA,        // A31..A22 (SA0 = A31, SA9 = A22);
                                      // SA19..SA10 on A12..A21 are not decoded
    input  var logic       RESET_DRV, // B02
    output tri             DRQ1,      // B18
    output tri             DRQ2,      // B06
    output tri             DRQ3,      // B16
    input  var logic       DACK1_n,   // B17
    input  var logic       DACK2_n,   // B26
    input  var logic       DACK3_n,   // B15
    input  var logic       IOW_n,     // B13
    input  var logic       IOR_n,     // B14
    output tri             IRQ2,      // B04
    output tri             IRQ3,      // B25
    output tri             IRQ4,      // B24
    output tri             IRQ5,      // B23
    output tri             IRQ6,      // B22
    output tri             IRQ7,      // B21
    input  var logic       TC,        // B27
    // B30 OSC (14.31818 MHz): the board's use of it is not documented, and
    // this model runs on clk and tick

    // the drive side (the QIC-36 connector J2/J3 is not modelled)
    output var logic       cmd_valid,
    output var logic [7:0] cmd_byte,
    input  var logic       cmd_ready,
    output var logic       rsp_ready,
    input  var logic       rsp_valid,
    input  var logic [2:0] rsp_code,
    input  var logic       di_valid,
    input  var logic [7:0] di_byte,
    output var logic       di_ready,
    output var logic       do_valid,
    output var logic [7:0] do_byte,
    input  var logic       do_ready,
    input  var logic       cart_in,
    input  var logic       wprot,
    input  var logic       at_bot,
    output var logic       drv_reset
);
    logic [7:0] d_out;
    logic       d_oe, drq, irq, irq_oe;

    wire dack_n = (DMA_CH == 1) ? DACK1_n : (DMA_CH == 2) ? DACK2_n : DACK3_n;

    sc499_bus #(.BASE(BASE)) u (
        .clk, .tick, .reset_drv(RESET_DRV),
        .aen(AEN), .sa(SA), .ior_n(IOR_n), .iow_n(IOW_n),
        .d_in(D), .d_out, .d_oe,
        .dack_n, .tc(TC), .drq, .irq, .irq_oe,
        .cmd_valid, .cmd_byte, .cmd_ready, .rsp_ready, .rsp_valid, .rsp_code,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .cart_in, .wprot, .at_bot, .drv_reset
    );

    assign D = d_oe ? d_out : 8'bz;

    assign DRQ1 = (DMA_CH == 1) ? drq : 1'bz;
    assign DRQ2 = (DMA_CH == 2) ? drq : 1'bz;
    assign DRQ3 = (DMA_CH == 3) ? drq : 1'bz;

    assign IRQ2 = (IRQ_LEVEL == 2 && irq_oe) ? irq : 1'bz;
    assign IRQ3 = (IRQ_LEVEL == 3 && irq_oe) ? irq : 1'bz;
    assign IRQ4 = (IRQ_LEVEL == 4 && irq_oe) ? irq : 1'bz;
    assign IRQ5 = (IRQ_LEVEL == 5 && irq_oe) ? irq : 1'bz;
    assign IRQ6 = (IRQ_LEVEL == 6 && irq_oe) ? irq : 1'bz;
    assign IRQ7 = (IRQ_LEVEL == 7 && irq_oe) ? irq : 1'bz;
endmodule

`default_nettype wire
