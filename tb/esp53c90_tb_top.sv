// esp53c90_tb_top.sv - the 53C90 on its own pins (esp53c90_bus.sv) and
// a scsi_target on one wired-OR SCSI bus: the ports tb_esp53c90.cpp is
// written against. A test top only; the bus is wired as
// esp53c96_scsi_bus.sv wires it, with `ext_pull` for a third device.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c90_tb_top #(
    parameter int unsigned REGSET = 0,
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5
) (
    input  var logic         clk,
    input  var logic         clk_en,
    input  var logic         tgt_tick,
    input  var logic         reset,
    input  var logic         cs_n,
    input  var logic         rd_n,
    input  var logic         wr_n,
    input  var logic [3:0]   a,
    input  var logic [7:0]   d_in,
    output var logic [7:0]   d_out,
    output var logic         d_oe,
    input  var logic         dack_n,
    output var logic         drq,
    output var logic         int_pull,
    output var logic         reseto,
    output var logic         igs,
    output var logic         tgs,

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

    // (order: DB7..0, DBP, BSY, SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST)
    input  var logic [17:0]  ext_pull,
    output var logic [17:0]  line_n
);
    logic [7:0] e_db, t_db;
    logic e_dbp, e_bsy, e_sel, e_atn, e_req, e_ack, e_cd, e_io, e_msg, e_rst;
    logic t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst;

    wire [17:0] e_all = {e_db, e_dbp, e_bsy, e_sel, e_atn, e_req, e_ack, e_cd, e_io, e_msg, e_rst};
    wire [17:0] t_all = {t_db, t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst};
    assign line_n = ~(e_all | t_all | ext_pull);

    wire [7:0] db_n = line_n[17:10];
    wire dbp_n = line_n[9], bsy_n = line_n[8], sel_n = line_n[7], atn_n = line_n[6],
         req_n = line_n[5], ack_n = line_n[4], cd_n = line_n[3], io_n = line_n[2],
         msg_n = line_n[1], rst_n = line_n[0];

    esp53c90_bus #(.REGSET(REGSET)) u_esp (
        .clk, .clk_en, .reset, .cs_n, .rd_n, .wr_n, .a, .d_in, .d_out, .d_oe,
        .dack_n, .drq, .int_pull, .reseto, .igs, .tgs,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull(e_db), .dbp_pull(e_dbp), .bsy_pull(e_bsy), .sel_pull(e_sel),
        .atn_pull(e_atn), .req_pull(e_req), .ack_pull(e_ack), .cd_pull(e_cd),
        .io_pull(e_io), .msg_pull(e_msg), .rst_pull(e_rst)
    );

    scsi_target #(.SETTLE(SETTLE), .DESKEW(DESKEW)) u_tgt (
        .clk, .rst(reset), .tick(tgt_tick), .id_mask,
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
