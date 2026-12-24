// esp53c96_tb_top.sv - the 53C96 with the held-access window in front of
// its DMA port: the ports tb_esp53c96.cpp was written against. A test
// top only; a board wires esp53c96 and esp53c96_pdma itself, or uses
// esp_scsi_bus.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c96_tb_top #(
    parameter int unsigned PDMA_TIMEOUT = 0,
    parameter bit          SEQ_LIVE = 1'b0
) (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,
    input  var logic        cs,
    input  var logic        rw,
    input  var logic [3:0]  rs,
    input  var logic [7:0]  din,
    output var logic [7:0]  dout,
    output var logic        dout_oe,
    input  var logic        preq,
    input  var logic        prw,
    input  var logic [1:0]  psiz,
    input  var logic [31:0] pdin,
    output var logic [31:0] pdout,
    output var logic        pack,
    output var logic        perr,
    output var logic        irq,
    output var logic        drq,
    input  var logic [7:0]  db_n,
    input  var logic        dbp_n,
    input  var logic        bsy_n,
    input  var logic        sel_n,
    input  var logic        atn_n,
    input  var logic        req_n,
    input  var logic        ack_n,
    input  var logic        cd_n,
    input  var logic        io_n,
    input  var logic        msg_n,
    input  var logic        rst_n,
    output var logic [7:0]  db_pull,
    output var logic        dbp_pull,
    output var logic        bsy_pull,
    output var logic        sel_pull,
    output var logic        atn_pull,
    output var logic        req_pull,
    output var logic        ack_pull,
    output var logic        cd_pull,
    output var logic        io_pull,
    output var logic        msg_pull,
    output var logic        rst_pull
);
    logic        dack, dack_rw, dack_ready, dack_ok;
    logic [1:0]  dack_n, dack_k;
    logic [15:0] dack_din, dack_dout;

    esp53c96 #(.SEQ_LIVE(SEQ_LIVE)) u_esp (
        .clk, .rst, .clk_en, .cs, .rw, .rs, .din, .dout, .dout_oe,
        .dack, .dack_rw, .dack_n, .dack_din, .dack_dout, .dack_k, .dack_ready, .dack_ok,
        .irq, .drq, .reseto(), .igs(),
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull
    );

    esp53c96_pdma #(.PDMA_TIMEOUT(PDMA_TIMEOUT)) u_win (
        .clk, .rst, .clk_en, .preq, .prw, .psiz, .pdin, .pdout, .pack, .perr,
        .dack, .dack_rw, .dack_n, .dack_din, .dack_dout, .dack_ready, .dack_ok,
        .irq, .drq
    );

    wire unused = ^dack_k;
endmodule

`default_nettype wire
