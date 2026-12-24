// esp_scsi_bus.sv - the 53C96 and a scsi_target on one SCSI bus, with the
// held-access window in front of the chip's DMA port: esp53c96_scsi_bus
// with PDMA = 1, under the port list it had before the chip's own DMA
// port was split out, which macchips' Quadra and smol68k instantiate.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp_scsi_bus #(
    parameter int unsigned PDMA_TIMEOUT = 0,
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5,
    parameter bit          SEQ_LIVE = 1'b0     // esp53c96.sv
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         clk_en,      // the 53C96 CLK
    input  var logic         tgt_tick,    // the target's delay tick

    // 53C96 CPU port
    input  var logic         cs,
    input  var logic         rw,
    input  var logic [3:0]   rs,
    input  var logic [7:0]   din,
    output var logic [7:0]   dout,
    output var logic         dout_oe,
    // 53C96 pseudo-DMA port
    input  var logic         preq,
    input  var logic         prw,
    input  var logic [1:0]   psiz,
    input  var logic [31:0]  pdin,
    output var logic [31:0]  pdout,
    output var logic         pack,
    output var logic         perr,
    output var logic         irq,
    output var logic         drq,

    // target host side
    input  var logic [7:0]   id_mask,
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
    output var logic         bus_reset,

    // the bus: anything else pulling, and the lines as they stand
    // (order: DB7..0, DBP, BSY, SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST)
    input  var logic [17:0]  ext_pull,
    output var logic [17:0]  line_n
);

    esp53c96_scsi_bus #(
        .PDMA(1'b1), .PDMA_TIMEOUT(PDMA_TIMEOUT), .SETTLE(SETTLE), .DESKEW(DESKEW),
        .SEQ_LIVE(SEQ_LIVE)
    ) u (
        .clk, .rst, .clk_en, .tgt_tick,
        .cs, .rw, .rs, .din, .dout, .dout_oe,
        .preq, .prw, .psiz, .pdin, .pdout, .pack, .perr,
        .dack(1'b0), .dack_rw(1'b0), .dack_n(2'd0), .dack_din(16'd0),
        .dack_dout(), .dack_k(), .dack_ready(), .dack_ok(),
        .irq, .drq, .reseto(),
        .id_mask, .cmd_valid, .cmd_id, .cmd_lun, .cmd_cdb, .cmd_len, .cmd_ack,
        .rsp_ready, .rsp_valid, .rsp_dir, .rsp_len, .rsp_status,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .busy, .bus_reset, .ext_pull, .line_n
    );
endmodule

`default_nettype wire
