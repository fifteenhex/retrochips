// ncr5380_scsi_bus.sv - the 5380 and a scsi_target on one SCSI bus, as a
// board puts them: every line is the wired-OR of what each device pulls,
// plus `ext_pull` for anything else on the cable (a testbench uses it to
// play a third device or to assert RST).
//
// No logic of its own beyond the wired-OR. The chip's own DMA port is
// brought out as it is: a machine's pseudo-DMA (the Mac's, the Sun-3's)
// or a DMA controller (the Atari's) sits in front of it in that
// machine's repository.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr5380_scsi_bus #(
    parameter bit          NCR53C80 = 1'b0,
    parameter int unsigned BUS_FREE = 32,
    parameter int unsigned SETTLE   = 32,
    parameter int unsigned DESKEW   = 5,
    parameter int unsigned TGT_SETTLE = 32,
    parameter int unsigned TGT_DESKEW = 5
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         tick,        // the 5380's delay tick
    input  var logic         tgt_tick,    // the target's delay tick

    // 5380 CPU port
    input  var logic         cs,
    input  var logic         rd,
    input  var logic [2:0]   a,
    input  var logic [7:0]   din,
    output var logic [7:0]   dout,
    output var logic         dout_oe,
    // 5380 DMA port
    input  var logic         dack,
    input  var logic         dma_rd,
    input  var logic         dma_wr,
    input  var logic [7:0]   dma_din,
    output var logic [7:0]   dma_dout,
    input  var logic         eop,
    output var logic         drq,
    output var logic         ready,
    output var logic         irq,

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

    logic [7:0] c_db, t_db;
    logic c_dbp, c_bsy, c_sel, c_atn, c_req, c_ack, c_cd, c_io, c_msg, c_rst;
    logic t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst;

    wire [17:0] c_all = {c_db, c_dbp, c_bsy, c_sel, c_atn, c_req, c_ack, c_cd, c_io, c_msg, c_rst};
    wire [17:0] t_all = {t_db, t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst};
    assign line_n = ~(c_all | t_all | ext_pull);

    wire [7:0] db_n = line_n[17:10];
    wire dbp_n = line_n[9], bsy_n = line_n[8], sel_n = line_n[7], atn_n = line_n[6],
         req_n = line_n[5], ack_n = line_n[4], cd_n = line_n[3], io_n = line_n[2],
         msg_n = line_n[1], rst_n = line_n[0];

    ncr5380 #(
        .NCR53C80(NCR53C80), .BUS_FREE(BUS_FREE), .SETTLE(SETTLE), .DESKEW(DESKEW)
    ) u_chip (
        .clk, .rst, .tick,
        .cs, .rd, .a, .din, .dout, .dout_oe,
        .dack, .dma_rd, .dma_wr, .dma_din, .dma_dout, .eop, .drq, .ready, .irq,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull(c_db), .dbp_pull(c_dbp), .bsy_pull(c_bsy), .sel_pull(c_sel),
        .atn_pull(c_atn), .req_pull(c_req), .ack_pull(c_ack), .cd_pull(c_cd),
        .io_pull(c_io), .msg_pull(c_msg), .rst_pull(c_rst)
    );

    scsi_target #(.SETTLE(TGT_SETTLE), .DESKEW(TGT_DESKEW)) u_tgt (
        .clk, .rst, .tick(tgt_tick), .id_mask,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull(t_db), .dbp_pull(t_dbp), .bsy_pull(t_bsy), .sel_pull(t_sel),
        .atn_pull(t_atn), .req_pull(t_req), .ack_pull(t_ack), .cd_pull(t_cd),
        .io_pull(t_io), .msg_pull(t_msg), .rst_pull(t_rst),
        .cmd_valid, .cmd_id, .cmd_lun, .cmd_cdb, .cmd_len, .cmd_ack,
        .rsp_ready, .rsp_valid, .rsp_dir, .rsp_len, .rsp_status,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .busy, .bus_reset
    );

endmodule

`default_nettype wire
