// ncr5380_bus.sv - the 5380 core behind its real processor and DMA pins.
//
// The 5380's bus is asynchronous (SP-1051 pp. 6-7, timing pp. 26-32):
//
//   * a register is read while /CS and /IOR are both low, written by /CS
//     and /IOW, with A2..A0 choosing it (p. 10);
//   * /DACK with /IOR reads the Input Data Register, /DACK with /IOW
//     writes the Output Data Register, without /CS (pp. 6-7);
//   * /EOP counts only while /DACK and /IOR or /IOW are low with it
//     (p. 20), and otherwise only raises the EOP interrupt (p. 25);
//   * /RESET low for 200 ns clears the chip (p. 23).
//
// This wrapper runs the core on a fast clock. Every input pin goes
// through the same two synchronising flops, so they stay aligned:
//
//   * a register READ is performed on the clock its strobe is first seen
//     and the value is held on D7..D0 for the rest of the strobe, so a
//     read's side effects (port 7 clearing the interrupt) happen once;
//   * a register WRITE is performed as its strobe ends, with the address
//     and data as they stood on the last clock of it (the data set-up
//     and hold of p. 26 are about the trailing edge);
//   * a DMA read drives the Input Data Register for as long as /DACK and
//     /IOR are low, and a DMA write takes D7..D0 as /IOW ends; either is
//     one strobe to the core as the /IOR or /IOW ends, carrying /EOP if
//     /EOP was low at any time during it.
//
// D7..D0 are driven only while a read strobe is active; the raw pins are
// ANDed in so they turn off as the strobe ends rather than two clocks
// later. The core never sees /CS and /DACK together (p. 24: they must not
// be); if a board does it, the register access wins.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ncr5380_bus #(
    parameter bit          NCR53C80 = 1'b0,
    parameter int unsigned BUS_FREE = 32,
    parameter int unsigned SETTLE   = 32,
    parameter int unsigned DESKEW   = 5
) (
    input  var logic       clk,
    input  var logic       tick,
    input  var logic       reset_n,

    input  var logic       cs_n,
    input  var logic       ior_n,
    input  var logic       iow_n,
    input  var logic [2:0] a,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    input  var logic       dack_n,
    input  var logic       eop_n,
    output var logic       drq,
    output var logic       ready,
    output var logic       irq,

    input  var logic [7:0] db_n,
    input  var logic       dbp_n,
    input  var logic       bsy_n,
    input  var logic       sel_n,
    input  var logic       atn_n,
    input  var logic       req_n,
    input  var logic       ack_n,
    input  var logic       cd_n,
    input  var logic       io_n,
    input  var logic       msg_n,
    input  var logic       rst_n,
    output var logic [7:0] db_pull,
    output var logic       dbp_pull,
    output var logic       bsy_pull,
    output var logic       sel_pull,
    output var logic       atn_pull,
    output var logic       req_pull,
    output var logic       ack_pull,
    output var logic       cd_pull,
    output var logic       io_pull,
    output var logic       msg_pull,
    output var logic       rst_pull
);
    // {cs, ior, iow, dack, eop, a, d} asserted = 1: 5 + 3 + 8 = 16 bits
    logic [15:0] m1, m2;
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {!cs_n, !ior_n, !iow_n, !dack_n, !eop_n, a, d_in};
        m2     <= m1;
        rst_s1 <= !reset_n;
        rst_s2 <= rst_s1;
    end

    wire       s_cs   = m2[15];
    wire       s_ior  = m2[14];
    wire       s_iow  = m2[13];
    wire       s_dack = m2[12];
    wire       s_eop  = m2[11];
    wire [2:0] s_a    = m2[10:8];
    wire [7:0] s_d    = m2[7:0];

    wire c_rd = s_cs && s_ior;
    wire c_wr = s_cs && s_iow;
    wire d_rd = !s_cs && s_dack && s_ior;
    wire d_wr = !s_cs && s_dack && s_iow;

    logic       c_rd_q, c_wr_q, d_rd_q, d_wr_q, eop_seen;
    logic [2:0] wa;
    logic [7:0] wd, dwd, hold;
    always_ff @(posedge clk) begin
        c_rd_q <= c_rd;
        c_wr_q <= c_wr;
        d_rd_q <= d_rd;
        d_wr_q <= d_wr;
        if (c_wr) begin
            wa <= s_a;
            wd <= s_d;
        end
        if (d_wr)
            dwd <= s_d;
        // /EOP low at any time during a DMA strobe (p. 20)
        if ((d_rd_q && !d_rd) || (d_wr_q && !d_wr))
            eop_seen <= 1'b0;
        else if ((d_rd || d_wr) && s_eop)
            eop_seen <= 1'b1;
    end

    wire c_rd_go = c_rd && !c_rd_q;    // the read strobe's first clock
    wire c_wr_go = c_wr_q && !c_wr;    // the clock after a write strobe
    wire d_rd_go = d_rd_q && !d_rd;    // the clock after a DMA read
    wire d_wr_go = d_wr_q && !d_wr;    // the clock after a DMA write

    logic [7:0] core_dout, idr;

    ncr5380 #(
        .NCR53C80(NCR53C80), .BUS_FREE(BUS_FREE), .SETTLE(SETTLE), .DESKEW(DESKEW)
    ) core (
        .clk, .rst(rst_s2), .tick,
        .cs(c_rd_go || c_wr_go), .rd(c_rd_go), .a(c_rd_go ? s_a : wa), .din(wd),
        .dout(core_dout), .dout_oe(),
        // in normal mode the byte ends as /DACK rises, which the core
        // watches itself; the strobe is the end of /IOR or /IOW
        .dack(s_dack), .dma_rd(d_rd_go), .dma_wr(d_wr_go),
        .dma_din(dwd), .dma_dout(idr),
        .eop(s_eop || eop_seen), .drq, .ready, .irq,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull
    );

    always_ff @(posedge clk)
        if (c_rd_go)
            hold <= core_dout;

    wire c_drive = c_rd_q && c_rd && !cs_n && !ior_n;
    wire d_drive = d_rd && !dack_n && !ior_n;
    assign d_out = c_drive ? hold : idr;
    assign d_oe  = c_drive || d_drive;
endmodule

`default_nettype wire
