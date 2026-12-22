// ncr53c710_scsi_bus.sv - the 53C710 and a scsi_target on one SCSI bus,
// as a board puts them: every line is the wired-OR of what each device
// pulls, plus `ext_*` pulls for anything else on the cable (a testbench
// uses them to play a third device: a reselecting target, a second
// initiator, a bus reset, a parity error).
//
// It has no logic of its own beyond the wired-OR. It is the top the
// pair's testbench builds, and it shows an integrator the wiring.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr53c710_scsi_bus #(
    parameter int unsigned STO_TICKS = 6250000,
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         sclk_en,
    input  var logic         bclk_en,
    input  var logic         big_lit,
    input  var logic         tgt_tick,

    // 53C710 slave port
    input  var logic         cs,
    input  var logic         rw,
    input  var logic [3:0]   a,
    input  var logic [3:0]   be,
    input  var logic [31:0]  din,
    output var logic [31:0]  dout,
    output var logic         dout_oe,
    // 53C710 memory port
    output var logic         mreq,
    output var logic         mwr,
    output var logic [31:0]  maddr,
    output var logic [1:0]   msiz,
    output var logic [31:0]  mwdata,
    output var logic         mfetch,
    input  var logic [31:0]  mrdata,
    input  var logic         mack,
    input  var logic         merr,
    input  var logic         mself,
    output var logic         irq,
    input  var logic         abrt_n,
    output var logic [2:0]   fc,
    output var logic [1:0]   sc,
    output var logic         ups0,
    output var logic         tt1,
    output var logic         zmode,
    output var logic         muxmode,
    output var logic         ea,
    output var logic [7:0]   sdir,
    output var logic         sdirp,
    output var logic         bsydir,
    output var logic         seldir,
    output var logic         rstdir,
    output var logic         igs,
    output var logic         tgs,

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

    ncr53c710 #(.STO_TICKS(STO_TICKS)) u_chip (
        .clk, .rst, .sclk_en, .bclk_en, .big_lit,
        .cs, .rw, .a, .be, .din, .dout, .dout_oe,
        .mreq, .mwr, .maddr, .msiz, .mwdata, .mfetch, .mrdata, .mack, .merr, .mself,
        .irq, .abrt_n, .fc, .sc, .ups0, .tt1, .zmode, .muxmode, .ea,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull(c_db), .dbp_pull(c_dbp), .bsy_pull(c_bsy), .sel_pull(c_sel),
        .atn_pull(c_atn), .req_pull(c_req), .ack_pull(c_ack), .cd_pull(c_cd),
        .io_pull(c_io), .msg_pull(c_msg), .rst_pull(c_rst),
        .sdir, .sdirp, .bsydir, .seldir, .rstdir, .igs, .tgs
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
