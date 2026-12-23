// i8237a_pair_tb_top.sv - two 8237As cascaded as a PC/AT's are: the
// ports tb_i8237a_pair.cpp is written against. A test top only.
//
// Controller 2 (`u2`, channels 4-7) is the one the processor sees: its
// HRQ is HOLD, the processor's HLDA is its HLDA. Controller 1 (`u1`,
// channels 0-3) hangs off controller 2's channel 0 (channel 4) in cascade
// mode: controller 1's HRQ is controller 2's DREQ0, and controller 2's
// DACK0 is controller 1's HLDA (p. 2-91, Figure 4). The DACK is taken as
// asserted (`dack_on`), which is what the AT's inverter makes of the
// active-low pin; the two chips share the processor's data bus, READY
// and the wired-OR /EOP, and each has its own chip select. Each keeps
// its own memory port: the board's job is to answer whichever asks.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8237a_pair_tb_top (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,

    input  var logic        cs1,
    input  var logic        cs2,
    input  var logic        rd,
    input  var logic        wr,
    input  var logic [3:0]  a,
    input  var logic [7:0]  din,
    output var logic [7:0]  dout,
    output var logic        dout_oe,

    input  var logic [3:0]  dreq1,      // channels 0-3
    input  var logic [3:1]  dreq2,      // channels 5-7
    output var logic [3:0]  dack1_on,
    output var logic [3:0]  dack2_on,
    output var logic        hrq,        // to the processor's HOLD
    input  var logic        hlda,
    input  var logic        ready,
    input  var logic        eop_ext,    // someone else pulling /EOP
    output var logic        eop,        // the /EOP line, asserted

    output var logic        mem1_req,
    output var logic        mem1_wr,
    output var logic        mem1_fly,
    output var logic [15:0] mem1_addr,
    output var logic [1:0]  mem1_ch,
    output var logic [7:0]  mem1_wdata,
    input  var logic [7:0]  mem1_rdata,
    input  var logic        mem1_done,
    output var logic        mem2_req,
    output var logic        mem2_wr,
    output var logic        mem2_fly,
    output var logic [15:0] mem2_addr,
    output var logic [1:0]  mem2_ch,
    output var logic [7:0]  mem2_wdata,
    input  var logic [7:0]  mem2_rdata,
    input  var logic        mem2_done,

    input  var logic [7:0]  dev_din,
    output var logic [7:0]  dev1_dout,
    output var logic [7:0]  dev2_dout,
    output var logic        dev_rd_stb,
    output var logic        dev_wr_stb,

    output var logic        aen1,
    output var logic        aen2,
    output var logic        hrq1,
    output var logic [4:0]  st1,
    output var logic [4:0]  st2
);
    logic [7:0] dout1, dout2;
    logic       oe1, oe2, epull1, epull2;
    logic       rs1, rs2, ws1, ws2;
    logic [3:0] dk1, dk2;

    assign eop = eop_ext || epull1 || epull2;

    i8237a u1 (
        .clk, .rst, .clk_en,
        .cs(cs1), .rd, .wr, .a, .din, .dout(dout1), .dout_oe(oe1),
        .dreq(dreq1), .dack(dk1), .dack_on(dack1_on), .hrq(hrq1),
        .hlda(dack2_on[0]), .ready, .eop_in(eop), .eop_pull(epull1),
        .mem_req(mem1_req), .mem_wr(mem1_wr), .mem_fly(mem1_fly), .mem_addr(mem1_addr),
        .mem_ch(mem1_ch), .mem_wdata(mem1_wdata), .mem_rdata(mem1_rdata),
        .mem_done(mem1_done), .mem_err(1'b0),
        .dev_din, .dev_dout(dev1_dout), .dev_rd_stb(rs1), .dev_wr_stb(ws1), .dev_tc(),
        .aen(aen1), .adstb(), .a_lo(), .adb_oe(), .adb_out(), .memr(), .memw(),
        .ior_out(), .iow_out(), .rdy_smp(), .st_out(st1)
    );

    i8237a u2 (
        .clk, .rst, .clk_en,
        .cs(cs2), .rd, .wr, .a, .din, .dout(dout2), .dout_oe(oe2),
        .dreq({dreq2, hrq1}), .dack(dk2), .dack_on(dack2_on), .hrq,
        .hlda, .ready, .eop_in(eop), .eop_pull(epull2),
        .mem_req(mem2_req), .mem_wr(mem2_wr), .mem_fly(mem2_fly), .mem_addr(mem2_addr),
        .mem_ch(mem2_ch), .mem_wdata(mem2_wdata), .mem_rdata(mem2_rdata),
        .mem_done(mem2_done), .mem_err(1'b0),
        .dev_din, .dev_dout(dev2_dout), .dev_rd_stb(rs2), .dev_wr_stb(ws2), .dev_tc(),
        .aen(aen2), .adstb(), .a_lo(), .adb_oe(), .adb_out(), .memr(), .memw(),
        .ior_out(), .iow_out(), .rdy_smp(), .st_out(st2)
    );

    assign dout       = oe1 ? dout1 : dout2;
    assign dout_oe    = oe1 || oe2;
    assign dev_rd_stb = rs1 || rs2;
    assign dev_wr_stb = ws1 || ws2;

    logic unused;
    assign unused = ^{dk1, dk2};
endmodule

`default_nettype wire
