// sc499_bus.sv - the SC-499 board behind its AT-bus pins: the address
// decode and the /IOR, /IOW and /DACK cycles, made into the core's
// one-clock strobes.
//
// The bus is asynchronous to the core clock. Every pin goes through the
// same two synchronising flops, so they stay aligned:
//
//   * the board answers base + 0..3 with AEN low ([S 20, G 12]: the
//     registers "occupy eight adjacent locations ... only four ... are
//     used"; that +4..+7 do not answer is not documented, doc/sc499.md);
//     BASE is the jumpers A3..A9 ([S 9 Table 2.0], 200 hex as Apollo
//     sets them);
//   * a READ (a register's, or a DMA byte's under /DACK) is performed on
//     the clock its strobe is first seen and the value held on D7..D0
//     for the rest of the strobe, so a byte leaves the drive side once;
//   * a WRITE is performed as its strobe ends, with the address and data
//     as they stood on its last clock;
//   * T/C counts with the /DACK cycle it comes with.
//
// D7..D0 are driven only while a read strobe is active; the raw /IOR is
// ANDed in so they turn off as the strobe ends rather than two clocks
// later.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module sc499_bus #(
    parameter logic [9:0]  BASE     = 10'h200,
    parameter int unsigned T_ACK    = 20,
    parameter int unsigned T_RDYOFF = 20,
    parameter int unsigned T_STAT   = 20,
    parameter int unsigned T_POC    = 100000
) (
    input  var logic       clk,
    input  var logic       tick,        // 1 us enable
    input  var logic       reset_drv,   // RESET DRV

    input  var logic       aen,
    input  var logic [9:0] sa,          // SA9..SA0
    input  var logic       ior_n,
    input  var logic       iow_n,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    input  var logic       dack_n,      // the jumpered /DACKn
    input  var logic       tc,          // T/C
    output var logic       drq,         // the jumpered DRQn
    output var logic       irq,         // the jumpered IRQn, when driven
    output var logic       irq_oe,

    // drive side, as the core's
    output var logic       cmd_valid,
    output var logic [7:0] cmd_byte,
    input  var logic       cmd_ready,
    output var logic       rsp_ready,
    input  var logic       rsp_valid,
    input  var logic [2:0] rsp_code,
    input  var logic       di_valid,
    input  var logic [7:0] di_byte,
    output var logic       di_ready,
    output var logic       do_valid,
    output var logic [7:0] do_byte,
    input  var logic       do_ready,
    input  var logic       cart_in,
    input  var logic       wprot,
    input  var logic       at_bot,
    output var logic       drv_reset
);
    // {aen, ior, iow, dack, tc, sa, d}, asserted = 1: 5 + 10 + 8 = 23 bits
    logic [22:0] m1, m2;
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {aen, !ior_n, !iow_n, !dack_n, tc, sa, d_in};
        m2     <= m1;
        rst_s1 <= reset_drv;
        rst_s2 <= rst_s1;
    end

    wire       s_aen  = m2[22];
    wire       s_ior  = m2[21];
    wire       s_iow  = m2[20];
    wire       s_dack = m2[19];
    wire       s_tc   = m2[18];
    wire [9:0] s_a    = m2[17:8];
    wire [7:0] s_d    = m2[7:0];

    wire s_cs = !s_aen && (s_a[9:2] == BASE[9:2]) && !s_dack;
    wire rd   = (s_cs || s_dack) && s_ior;
    wire wr   = (s_cs || s_dack) && s_iow;

    logic       rd_q, wr_q, w_dack, w_tc, hold_oe;
    logic [1:0] wa;
    logic [7:0] wd, hold;
    always_ff @(posedge clk) begin
        rd_q <= rd;
        wr_q <= wr;
        if (wr) begin
            wa     <= s_a[1:0];
            wd     <= s_d;
            w_dack <= s_dack;
            w_tc   <= s_tc;
        end
    end

    wire rd_go = rd && !rd_q;      // the read strobe's first clock
    wire wr_go = wr_q && !wr;      // the clock after a write strobe

    logic [7:0] core_dout;
    logic       core_oe;

    sc499 #(
        .T_ACK(T_ACK), .T_RDYOFF(T_RDYOFF), .T_STAT(T_STAT), .T_POC(T_POC)
    ) core (
        .clk, .rst(rst_s2), .tick,
        .cs((rd_go && !s_dack) || (wr_go && !w_dack)),
        .rd(rd_go), .wr(wr_go),
        .a(rd_go ? s_a[1:0] : wa), .din(wd),
        .dout(core_dout), .dout_oe(core_oe),
        .dack((rd_go && s_dack) || (wr_go && w_dack)),
        .tc(rd_go ? s_tc : (wr_go && w_tc)),
        .drq, .irq, .irq_oe,
        .cmd_valid, .cmd_byte, .cmd_ready, .rsp_ready, .rsp_valid, .rsp_code,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .cart_in, .wprot, .at_bot, .drv_reset
    );

    always_ff @(posedge clk)
        if (rd_go) begin
            hold    <= core_dout;
            hold_oe <= core_oe;
        end

    assign d_out = hold;
    assign d_oe  = rd_q && rd && hold_oe && !ior_n;
endmodule

`default_nettype wire
