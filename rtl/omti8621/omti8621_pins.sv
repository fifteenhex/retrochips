// omti8621_pins.sv - the OMTI 8621's AT-bus edge connector, as far as the
// fixed-disk interface modelled here uses it.
//
// The board has no package: its "pins" are the IBM AT I/O channel's two
// edge connectors. Their positions are from the reference's own pin
// assignment, pp. 3-1..3-3 (62-pin connector sides A and B, 36-pin
// connector sides C and D). That document is a scan with no text layer,
// so the positions were READ off the rendered pages, not extracted; and
// it gives the whole channel, not which signals this board connects. The
// ones below are those the fixed-disk interface's description names
// (pp. 2-3, 4-2..4-4) or that an AT I/O cycle needs (pp. 3-4..3-7).
//
// Drive types: SD15..0 three-state, driven only during a read of the
// board; -I/O CS16 open collector or three-state (p. 3-7: "should be
// driven with an open collector or tri-state driver"), modelled as open
// collector; IRQ14 and the DMA request are outputs (the reference does
// not give their driver; doc/omti8621.md, unverified).
//
// Not connected here (doc: gaps): the floppy section's own ports, IRQ6,
// DRQ2 / -DACK2 and T/C (B27); I/O CH RDY (A10), CLK (B20) and OSC (B30),
// which the fixed-disk interface's description does not use.
//
// This file has no logic: every decision is in omti8621_bus/omti8621.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621_pins (
    input  var logic         clk,        // core clock, not a connector pin
    input  var logic         tick,       // the delays' time base, not a pin
    // 62-pin connector
    inout  tri   [7:0]       SD_lo,      // SD7..SD0: A2..A9 (SD7 = A2, SD0 = A9)
    input  var logic         AEN,        // A11
    input  var logic [9:0]   SA,         // SA9..SA0: A22..A31 (SA9 = A22, SA0 = A31)
    input  var logic         RESET_DRV,  // B2
    input  var logic         IOW_n,      // B13
    input  var logic         IOR_n,      // B14
    // the DMA channel: DRQ3/-DACK3 (B16/B15) by pp. 4-2 and 4-3, DRQ7/-DACK7
    // (D15/D14) by p. 4-4; the reference contradicts itself (doc)
    output var logic         DRQ,
    input  var logic         DACK_n,
    // 36-pin connector
    input  var logic         SBHE_n,     // C1
    inout  tri   [15:8]      SD_hi,      // SD15..SD8: C18..C11 (SD8 = C11, SD15 = C18)
    inout  tri               IOCS16_n,   // D2, open collector
    output var logic         IRQ14,      // D7
    // board straps, not connector pins
    input  var logic         W5,         // installed = 1 (p. 2-3)
    input  var logic         W6,
    input  var logic         W22,
    input  var logic [7:0]   JUMPERS,    // what the CONFIGURATION port reads

    // the controller side (omti8621.sv's host port)
    output var logic         cmd_valid,
    output var logic [2:0]   cmd_id,
    output var logic [2:0]   cmd_lun,
    output var logic [127:0] cmd_cdb,
    output var logic [4:0]   cmd_len,
    input  var logic         cmd_ack,
    output var logic         rsp_ready,
    input  var logic         rsp_valid,
    input  var logic [1:0]   rsp_dir,
    input  var logic [31:0]  rsp_len,
    input  var logic [7:0]   rsp_status,
    input  var logic         di_valid,
    input  var logic [7:0]   di_byte,
    output var logic         di_ready,
    output var logic         do_valid,
    output var logic [7:0]   do_byte,
    input  var logic         do_ready,
    output var logic         busy,
    output var logic         bus_reset
);
    logic [15:0] sd_out;
    logic [1:0]  sd_oe;
    logic        iocs16_pull;

    omti8621_bus u (
        .clk, .tick, .reset_drv(RESET_DRV),
        .sa(SA), .aen(AEN), .ior_n(IOR_n), .iow_n(IOW_n), .sbhe_n(SBHE_n),
        .dack_n(DACK_n), .sd_in({SD_hi, SD_lo}), .sd_out, .sd_oe,
        .iocs16_pull, .irq14(IRQ14), .drq(DRQ),
        .w5(W5), .w6(W6), .w22(W22), .jumpers(JUMPERS),
        .cmd_valid, .cmd_id, .cmd_lun, .cmd_cdb, .cmd_len, .cmd_ack,
        .rsp_ready, .rsp_valid, .rsp_dir, .rsp_len, .rsp_status,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .busy, .bus_reset
    );

    for (genvar i = 0; i < 8; i++) begin : g_sd
        assign SD_lo[i]     = sd_oe[0] ? sd_out[i] : 1'bz;
        assign SD_hi[i + 8] = sd_oe[1] ? sd_out[i + 8] : 1'bz;
    end
    // open collector: pull low or let go
    assign IOCS16_n = iocs16_pull ? 1'b0 : 1'bz;
endmodule

`default_nettype wire
