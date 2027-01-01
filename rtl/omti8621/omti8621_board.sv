// omti8621_board.sv - the whole OMTI 8621 board on the AT bus: the
// fixed-disk interface (omti8621_bus) and the floppy section
// (omti8621_fd_bus) side by side. The two sections "share the same
// physical PCB board but are otherwise independent" (OMTI 8000 Series AT
// Reference p. 3-7; Technical Reference p. 5-6: full concurrent
// operation, a DMA transfer to the floppy at the same time as a
// programmed I/O transfer on the Winchester). What they share is the
// connector: SD7..0 (each drives it only for its own addresses), the
// address lines, -IOR and -IOW, RESET DRV, and T/C (the fixed disk does
// not use it; the DMA controller's terminal count reaches the floppy
// section alone). Each has its own DMA request and acknowledge and its
// own interrupt: IRQ14 and IRQ6.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621_board #(
    parameter int unsigned SEL_TICKS   = 2,
    parameter int unsigned REQ_TICKS   = 1,
    parameter int unsigned RESET_TICKS = 100,
    parameter int unsigned STEP_TICKS  = 1
) (
    input  var logic         clk,
    input  var logic         tick,
    input  var logic         reset_drv,

    // the AT bus
    input  var logic [9:0]   sa,
    input  var logic         aen,
    input  var logic         ior_n,
    input  var logic         iow_n,
    input  var logic         sbhe_n,
    input  var logic         tc,
    input  var logic [15:0]  sd_in,
    output var logic [15:0]  sd_out,
    output var logic [1:0]   sd_oe,
    output var logic         iocs16_pull,
    output var logic         irq14,
    output var logic         irq6,
    // the Winchester's DMA pair and the floppy's
    output var logic         drq,
    input  var logic         dack_n,
    output var logic         drq2,
    input  var logic         dack2_n,

    // board straps
    input  var logic         w5,
    input  var logic         w6,
    input  var logic         w22,
    input  var logic         w7,
    input  var logic [7:0]   jumpers,

    // fixed disk: the controller side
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

    // floppy: the drives and the image port
    input  var logic [1:0]   drv_present,
    input  var logic [1:0]   drv_wp,
    input  var logic [1:0]   drv_2s,
    input  var logic [1:0]   drv_dchg,
    output var logic [7:0]   dor,
    output var logic [7:0]   acr,
    output var logic [7:0]   dcr,
    output var logic         fd_cmd_valid,
    output var logic [2:0]   fd_op,
    output var logic [1:0]   fd_unit,
    output var logic         fd_mf,
    output var logic [1:0]   fd_rate,
    output var logic [7:0]   fd_cyl,
    output var logic         fd_head,
    output var logic [7:0]   fd_c,
    output var logic [7:0]   fd_h,
    output var logic [7:0]   fd_r,
    output var logic [7:0]   fd_n,
    output var logic [15:0]  fd_len,
    output var logic         fd_first,
    output var logic [7:0]   fd_fill,
    output var logic [7:0]   fd_sc,
    input  var logic         fd_cmd_ack,
    output var logic         fd_rsp_ready,
    input  var logic         fd_rsp_valid,
    input  var logic [2:0]   fd_rsp_code,
    input  var logic         fd_rsp_del,
    input  var logic         fd_rsp_wc,
    input  var logic         fd_rsp_bc,
    input  var logic [7:0]   fd_rsp_c,
    input  var logic [7:0]   fd_rsp_h,
    input  var logic [7:0]   fd_rsp_r,
    input  var logic [7:0]   fd_rsp_n,
    input  var logic         fd_di_valid,
    input  var logic [7:0]   fd_di_byte,
    output var logic         fd_di_ready,
    output var logic         fd_do_valid,
    output var logic [7:0]   fd_do_byte,
    input  var logic         fd_do_ready,
    output var logic         fd_busy
);
    logic [15:0] w_out;
    logic [1:0]  w_oe;
    logic [7:0]  f_out;
    logic        f_oe;

    omti8621_bus #(.SEL_TICKS(SEL_TICKS), .REQ_TICKS(REQ_TICKS), .RESET_TICKS(RESET_TICKS)) u_w (
        .clk, .tick, .reset_drv, .sa, .aen, .ior_n, .iow_n, .sbhe_n, .dack_n,
        .sd_in, .sd_out(w_out), .sd_oe(w_oe), .iocs16_pull, .irq14, .drq,
        .w5, .w6, .w22, .jumpers,
        .cmd_valid, .cmd_id, .cmd_lun, .cmd_cdb, .cmd_len, .cmd_ack,
        .rsp_ready, .rsp_valid, .rsp_dir, .rsp_len, .rsp_status,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .busy, .bus_reset
    );

    omti8621_fd_bus #(.STEP_TICKS(STEP_TICKS)) u_f (
        .clk, .tick, .reset_drv, .sa, .aen, .ior_n, .iow_n,
        .dack_n(dack2_n), .tc, .sd_in(sd_in[7:0]), .sd_out(f_out), .sd_oe(f_oe),
        .irq6, .drq2, .w7,
        .drv_present, .drv_wp, .drv_2s, .drv_dchg, .dor, .acr, .dcr,
        .fd_cmd_valid, .fd_op, .fd_unit, .fd_mf, .fd_rate, .fd_cyl, .fd_head,
        .fd_c, .fd_h, .fd_r, .fd_n, .fd_len, .fd_first, .fd_fill, .fd_sc,
        .fd_cmd_ack, .fd_rsp_ready, .fd_rsp_valid, .fd_rsp_code, .fd_rsp_del,
        .fd_rsp_wc, .fd_rsp_bc, .fd_rsp_c, .fd_rsp_h, .fd_rsp_r, .fd_rsp_n,
        .fd_di_valid, .fd_di_byte, .fd_di_ready, .fd_do_valid, .fd_do_byte, .fd_do_ready,
        .busy(fd_busy)
    );

    // the sections answer different addresses, so at most one drives SD
    assign sd_out = {w_out[15:8], f_oe ? f_out : w_out[7:0]};
    assign sd_oe  = {w_oe[1], w_oe[0] | f_oe};
endmodule

`default_nettype wire
