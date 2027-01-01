// omti8621_fd_bus.sv - the OMTI 8621's floppy section behind the AT bus
// I/O cycle.
//
// What the reference gives (OMTI 8000 Series AT Reference, 3001241 rev D):
// five registers at the floppy base W7 chooses (Table 2-1, p. 2-3: $3F0
// with the jumper in, $370 out; Table 4-3, p. 4-5: $3F2 $3F4 $3F5 $3F6
// $3F7), eight-bit cycles only (the Winchester is the 16-bit side, p. 3-7
// and Technical Reference p. 5-7, so there is no -I/O CS16 for it), a DMA
// channel (Technical Reference p. 5-7: "the floppy disk operates using a
// DMA channel"; channel 2 on the Apollo, Domain Engineering Handbook
// p. 12-23), IRQ6 (DEH p. 12-26), T/C from the DMA controller.
//
// The cycle handling is omti8621_bus's: a read is performed on the first
// clock its strobe is seen and held on SD7..0 for the rest of it; a write
// is performed after its strobe ends with the last clock's data; -DACK2
// with -IOR or -IOW is a DMA cycle, with T/C sampled on the same clock as
// the core acts. T/C is taken from the DMA cycle only.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621_fd_bus #(
    parameter int unsigned STEP_TICKS = 1
) (
    input  var logic         clk,
    input  var logic         tick,
    input  var logic         reset_drv,   // RESET DRV, active high

    input  var logic [9:0]   sa,          // SA9..SA0
    input  var logic         aen,
    input  var logic         ior_n,
    input  var logic         iow_n,
    input  var logic         dack_n,      // -DACK2
    input  var logic         tc,          // T/C
    input  var logic [7:0]   sd_in,
    output var logic [7:0]   sd_out,
    output var logic         sd_oe,
    output var logic         irq6,
    output var logic         drq2,

    input  var logic         w7,          // jumper installed = 1: $3F0, else $370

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
    output var logic         busy
);
    // SA9..SA3 of $3F0 is $7E, of $370 is $6E
    wire [6:0] base    = w7 ? 7'h7e : 7'h6e;
    wire       hit_raw = !aen && (sa[9:3] == base);

    // {hit, ior, iow, dack, tc, sa2..0, sd}: 1+1+1+1+1+3+8 = 16 bits
    logic [15:0] m1, m2;
    logic        rst_s1, rst_s2;
    always_ff @(posedge clk) begin
        m1     <= {hit_raw, !ior_n, !iow_n, !dack_n, tc, sa[2:0], sd_in};
        m2     <= m1;
        rst_s1 <= reset_drv;
        rst_s2 <= rst_s1;
    end
    wire        s_hit  = m2[15];
    wire        s_ior  = m2[14];
    wire        s_iow  = m2[13];
    wire        s_dack = m2[12];
    wire        s_tc   = m2[11];
    wire [2:0]  s_a    = m2[10:8];
    wire [7:0]  s_d    = m2[7:0];

    wire c_rd = s_hit && s_ior && !s_dack;
    wire c_wr = s_hit && s_iow && !s_dack;
    wire d_rd = s_dack && s_ior;
    wire d_wr = s_dack && s_iow;

    logic        c_rd_q, c_wr_q, d_rd_q, d_wr_q, w_tc;
    logic [2:0]  wa;
    logic [7:0]  wd, hold;
    logic        hold_oe;
    always_ff @(posedge clk) begin
        c_rd_q <= c_rd;
        c_wr_q <= c_wr;
        d_rd_q <= d_rd;
        d_wr_q <= d_wr;
        if (c_wr || d_wr) begin
            wa <= s_a;
            wd <= s_d;
            w_tc <= s_tc;
        end
    end

    wire rd_go   = (c_rd && !c_rd_q) || (d_rd && !d_rd_q);   // first clock
    wire c_wr_go = c_wr_q && !c_wr;                          // after the strobe
    wire d_wr_go = d_wr_q && !d_wr;

    logic [7:0] core_dout;
    logic       core_oe;

    omti8621_fd #(.STEP_TICKS(STEP_TICKS)) core (
        .clk, .rst(rst_s2), .tick,
        .cs(rd_go ? c_rd : c_wr_go),
        .addr(rd_go ? s_a : wa),
        .rd(rd_go), .wr(c_wr_go || d_wr_go),
        .din(wd), .dout(core_dout), .dout_oe(core_oe),
        .irq(irq6), .drq(drq2),
        .dack(rd_go ? d_rd : d_wr_go),
        .tc(rd_go ? s_tc : w_tc),
        .drv_present, .drv_wp, .drv_2s, .drv_dchg, .dor, .acr, .dcr,
        .fd_cmd_valid, .fd_op, .fd_unit, .fd_mf, .fd_rate, .fd_cyl, .fd_head,
        .fd_c, .fd_h, .fd_r, .fd_n, .fd_len, .fd_first, .fd_fill, .fd_sc,
        .fd_cmd_ack, .fd_rsp_ready, .fd_rsp_valid, .fd_rsp_code, .fd_rsp_del,
        .fd_rsp_wc, .fd_rsp_bc, .fd_rsp_c, .fd_rsp_h, .fd_rsp_r, .fd_rsp_n,
        .fd_di_valid, .fd_di_byte, .fd_di_ready, .fd_do_valid, .fd_do_byte, .fd_do_ready,
        .busy
    );

    always_ff @(posedge clk)
        if (rd_go) begin
            hold <= core_dout;
            hold_oe <= core_oe;
        end

    wire c_drive = c_rd_q && c_rd && hit_raw && !ior_n;
    wire d_drive = d_rd_q && d_rd && !dack_n && !ior_n;
    assign sd_out = hold;
    assign sd_oe  = (c_drive || d_drive) && hold_oe;
endmodule

`default_nettype wire
