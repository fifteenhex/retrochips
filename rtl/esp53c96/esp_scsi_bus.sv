// esp_scsi_bus.sv - the 53C96 and a scsi_target on one SCSI bus, as the
// board puts them: every line is the wired-OR of what each device
// pulls, plus `ext_*` pulls for anything else on the cable (a testbench
// uses them to play a third device or to assert RST).
//
// It has no logic of its own beyond the wired-OR. It is the top that
// the pair's testbench builds, and it shows the integrator the wiring.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp_scsi_bus #(
    parameter int unsigned PDMA_TIMEOUT = 0,
    parameter int unsigned SETTLE = 32,
    parameter int unsigned DESKEW = 5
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

    esp53c96 #(.PDMA_TIMEOUT(PDMA_TIMEOUT)) u_esp (
        .clk, .rst, .clk_en,
        .cs, .rw, .rs, .din, .dout, .dout_oe,
        .preq, .prw, .psiz, .pdin, .pdout, .pack, .perr,
        .irq, .drq,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull(e_db), .dbp_pull(e_dbp), .bsy_pull(e_bsy), .sel_pull(e_sel),
        .atn_pull(e_atn), .req_pull(e_req), .ack_pull(e_ack), .cd_pull(e_cd),
        .io_pull(e_io), .msg_pull(e_msg), .rst_pull(e_rst)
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
