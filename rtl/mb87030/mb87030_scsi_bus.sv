// mb87030_scsi_bus.sv - the MB87030 SPC and a SCSI target
// (rtl/scsi/scsi_target.sv) on one bus: what a machine with an MB87030
// and a host-played disk builds, and what tb_mb87030_scsi_bus drives.
//
// The bus is the wired-OR of everyone's pulls, as line levels: 0 =
// asserted. `ext_pull` is anyone else on the cable (a card's own drivers,
// such as the 98265A's WRAP register); `line_n` is the cable as it stands
// (DB7..0, DBP, BSY, SEL, ATN, REQ, ACK, C/D, I/O, MSG, RST).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mb87030_scsi_bus #(
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         clk_en,
    input  var logic         tgt_tick,
    input  var logic         hrst,
    // the SPC's MPU side
    input  var logic         rd,
    input  var logic         wr,
    input  var logic [3:0]   a,
    input  var logic [7:0]   din,
    output var logic [7:0]   dout,
    output var logic         intr,
    output var logic         dreq,
    input  var logic         dack,
    input  var logic [7:0]   dack_din,
    output var logic [7:0]   dack_dout,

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

    input  var logic [17:0]  ext_pull,
    output var logic [17:0]  line_n
);

    logic [7:0] s_db, t_db;
    logic s_dbp, s_bsy, s_sel, s_atn, s_ack, s_rst;
    logic t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst;

    wire [17:0] s_all = {s_db, s_dbp, s_bsy, s_sel, s_atn, 1'b0, s_ack, 1'b0, 1'b0, 1'b0, s_rst};
    wire [17:0] t_all = {t_db, t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst};
    assign line_n = ~(s_all | t_all | ext_pull);

    wire [7:0] db_n = line_n[17:10];
    wire dbp_n = line_n[9], bsy_n = line_n[8], sel_n = line_n[7], atn_n = line_n[6],
         req_n = line_n[5], ack_n = line_n[4], cd_n = line_n[3], io_n = line_n[2],
         msg_n = line_n[1], rst_n = line_n[0];

    mb87030 #(.DESKEW(DESKEW)) u_spc (
        .clk, .rst, .clk_en, .hrst,
        .rd, .wr, .a, .din, .dout, .intr, .dreq, .dack, .dack_din, .dack_dout,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n, .msg_n, .rst_n,
        .db_pull(s_db), .dbp_pull(s_dbp), .bsy_pull(s_bsy), .sel_pull(s_sel),
        .atn_pull(s_atn), .ack_pull(s_ack), .rst_pull(s_rst)
    );

    scsi_target #(.SETTLE(SETTLE), .DESKEW(DESKEW)) u_tgt (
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
