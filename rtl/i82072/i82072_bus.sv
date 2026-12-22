// i82072_bus.sv - the 82072 core behind its real pins: /CS, /RD, /WR, A0,
// /DACK, D7..D0, TC, RESET, and X1 as the 24 MHz clock.
//
// The 82072's bus is asynchronous (data sheet 290122-002 pp. 3-68..3-72):
// /CS qualifies /RD and /WR for a register access, A0 choosing the MSR or
// DSR (0) or the FIFO (1); /DACK qualifies them for a DMA cycle, which
// always reaches the FIFO (Table 1 p. 3-33). A0 = 0 with /RD and /WR both
// low is "illegal" and not decoded here.
//
// This wrapper runs the core on a fast clock. Every input pin goes
// through the same two synchronising flops, so they stay aligned:
//
//   * a READ is performed on the clock its strobe is first seen and the
//     value held on D7..D0 for the rest of the strobe. A register read's
//     side effects (popping a result byte) happen then. A DMA read takes
//     the FIFO's head at the start and pops it as /RD rises: the end of
//     the /DACK cycle is what the core's DMA port calls a byte moved.
//   * a WRITE is performed as its strobe ends, with the address and data
//     of the strobe's last clock (t19/t20 are about the trailing edge).
//   * X1 is the oscillator: each rising edge is one `osc_en` of the core,
//     so the core clock must be more than twice 24 MHz. X2 is the
//     crystal's other terminal and carries nothing here.
//   * /DACK reaches the core as a level a synchroniser late: DRQ falls on
//     it for the last byte (p. 3-40), "a small delay after" (p. 3-43).
//
// D7..D0 are driven only while a read strobe is active; the raw strobe is
// ANDed in so they turn off as it ends rather than two clocks later
// (t12, output float delay).
//
// RESET is synchronised and active high, as on the package.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82072_bus (
    input  var logic       clk,
    input  var logic       reset,
    input  var logic       x1,

    input  var logic       cs_n,
    input  var logic       rd_n,
    input  var logic       wr_n,
    input  var logic       a0,
    input  var logic       dack_n,
    input  var logic       tc,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    output var logic       drq,
    output var logic       intr,

    input  var logic       idx,
    input  var logic       trk0,
    input  var logic       wp,
    input  var logic       rdy,
    input  var logic       rddata,
    input  var logic       dw,
    output var logic [1:0] ds,
    output var logic       hdsel,
    output var logic       motor,
    output var logic       hdl,
    output var logic       stp,
    output var logic       dir,
    output var logic       we,
    output var logic       wrdata,
    output var logic       mfm,
    output var logic       vco_ld
);
    // {x1, cs_n, rd_n, wr_n, a0, dack_n, d}
    logic [13:0] m1, m2;
    logic        x1_q, rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {x1, cs_n, rd_n, wr_n, a0, dack_n, d_in};
        m2     <= m1;
        x1_q   <= m2[13];
        rst_s1 <= reset;
        rst_s2 <= rst_s1;
    end

    wire       osc_en = m2[13] && !x1_q;
    wire       sel    = !m2[12];
    wire       dma    = !m2[8];
    wire       a0_s   = m2[9];
    wire [7:0] d_s    = m2[7:0];

    wire rd_act = (sel || dma) && !m2[11];
    wire wr_act = (sel || dma) && !m2[10];

    logic       rd_q, wr_q, rd_dma, wr_dma, wa;
    logic [7:0] wd, hold;
    always_ff @(posedge clk) begin
        rd_q <= rd_act;
        wr_q <= wr_act;
        if (rd_act && !rd_q)
            rd_dma <= dma;
        if (wr_act) begin
            wa     <= a0_s;
            wd     <= d_s;
            wr_dma <= dma;
        end
    end

    wire rd_go  = rd_act && !rd_q;      // the strobe's first clock
    wire rd_end = rd_q && !rd_act;      // the clock after it ends
    wire wr_go  = wr_q && !wr_act;

    logic [7:0] core_dout, core_dma_dout;
    i82072 core (
        .clk, .rst(rst_s2), .osc_en,
        .cs((rd_go && !dma) || (wr_go && !wr_dma)),
        .rd(rd_go && !dma), .wr(wr_go && !wr_dma && !rd_go),
        .a0(rd_go ? a0_s : wa), .din(wd),
        .dout(core_dout), .dout_oe(),
        .dack(dma), .dma_rd(rd_end && rd_dma), .dma_wr(wr_go && wr_dma),
        .dma_din(wd), .dma_dout(core_dma_dout),
        .tc, .drq, .intr,
        .idx, .trk0, .wp, .rdy, .rddata, .dw,
        .ds, .hdsel, .motor, .hdl, .stp, .dir, .we, .wrdata, .mfm, .vco_ld,
        .pd()
    );

    always_ff @(posedge clk)
        if (rd_go)
            hold <= dma ? core_dma_dout : core_dout;

    assign d_out = hold;
    assign d_oe  = rd_q && rd_act && !rd_n && (!cs_n || !dack_n);
endmodule

`default_nettype wire
