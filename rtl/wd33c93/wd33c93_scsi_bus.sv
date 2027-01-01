// wd33c93_scsi_bus.sv - the WD33C93 and a scsi_target on one SCSI bus, as
// a board puts them: every line is the wired-OR of what each device
// pulls, plus `ext_*` pulls for anything else on the cable (a testbench
// or an emulator uses them to play a third device or to assert RST,
// which the WD33C93 has no pin for: p.4, and the MVME147 manual p.5-9).
//
// It has no logic of its own beyond the wired-OR. The chip's host and
// DMA ports are the core's (wd33c93.sv); a machine's DMA controller
// drives the DMA port from outside.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd33c93_scsi_bus #(
    parameter bit          WD33C93B  = 1'b0,
    parameter bit          MUXBUS    = 1'b0,
    parameter int unsigned MICROCODE = 0,
    parameter int unsigned SR_DLY    = 500,
    parameter int unsigned SETTLE    = 32,
    parameter int unsigned DESKEW    = 5,
    // the target's latency from SEL released to its first REQ, in tgt_tick
    // units, added to SETTLE (scsi_target.sv; 0 = as before)
    parameter int unsigned SEL_REQ_DLY = 0
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         clk_en,      // the WD33C93 CLK
    input  var logic         tgt_tick,    // the target's delay tick
    input  var logic         mr,

    // WD33C93 host port
    input  var logic         cs,
    input  var logic         rw,
    input  var logic         a0,
    input  var logic [7:0]   din,
    input  var logic         dp_in,
    output var logic [7:0]   dout,
    output var logic         dout_oe,
    output var logic         dp_out,
    input  var logic         ale,
    // WD33C93 DMA port
    output var logic         drq,
    input  var logic         dack,
    input  var logic         dack_rw,
    input  var logic [7:0]   dack_din,
    output var logic [7:0]   dack_dout,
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

    logic [7:0] w_db, t_db;
    logic w_dbp, w_bsy, w_sel, w_atn, w_req, w_ack, w_cd, w_io, w_msg;
    logic t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst;

    wire [17:0] w_all = {w_db, w_dbp, w_bsy, w_sel, w_atn, w_req, w_ack, w_cd, w_io, w_msg, 1'b0};
    wire [17:0] t_all = {t_db, t_dbp, t_bsy, t_sel, t_atn, t_req, t_ack, t_cd, t_io, t_msg, t_rst};
    assign line_n = ~(w_all | t_all | ext_pull);

    wire [7:0] db_n = line_n[17:10];
    wire dbp_n = line_n[9], bsy_n = line_n[8], sel_n = line_n[7], atn_n = line_n[6],
         req_n = line_n[5], ack_n = line_n[4], cd_n = line_n[3], io_n = line_n[2],
         msg_n = line_n[1], rst_n = line_n[0];

    wd33c93 #(.WD33C93B(WD33C93B), .MUXBUS(MUXBUS), .MICROCODE(MICROCODE), .SR_DLY(SR_DLY)) u_wd (
        .clk, .rst, .clk_en, .mr,
        .cs, .rw, .a0, .din, .dp_in, .dout, .dout_oe, .dp_out, .ale,
        .drq, .dack, .dack_rw, .dack_din, .dack_dout, .irq,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n, .msg_n,
        .db_pull(w_db), .dbp_pull(w_dbp), .bsy_pull(w_bsy), .sel_pull(w_sel),
        .atn_pull(w_atn), .req_pull(w_req), .ack_pull(w_ack), .cd_pull(w_cd),
        .io_pull(w_io), .msg_pull(w_msg)
    );

    scsi_target #(.SETTLE(SETTLE), .DESKEW(DESKEW), .SEL_REQ_DLY(SEL_REQ_DLY)) u_tgt (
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
