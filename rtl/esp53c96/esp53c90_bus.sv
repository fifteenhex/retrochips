// esp53c90_bus.sv - the ESP core (esp53c96.sv) behind the 53C90's own
// processor and DMA pins: one eight-bit bus for both.
//
// The 53C90's bus is asynchronous (53C90 data sheet, 1988, pp. 25-26;
// 53C90A/B data sheet, 1991, table 1 p. 4, timing pp. 36-39):
//
//   * a register is read while CS/ and RD/ are both low, written by CS/
//     and WR/, with A3-A0 choosing it;
//   * DACK/ with RD/ reads the FIFO onto DB7-0, DACK/ with WR/ writes it,
//     A3-A0 ignored; "DACK/ must toggle true then false for every byte
//     transferred" (53C90A p. 4), so one DACK/ cycle is one byte;
//   * CS/ and DACK/ "must never be active at the same time" (p. 25);
//   * RESET is active high and must be held for two CLKs; RESETO is
//     "the OR of RESET and the SCSI reset interrupt timeout" (p. 37).
//
// This wrapper runs the core on a fast clock, the 53C90's CLK being the
// core's clock enable `clk_en`. Every input pin goes through the same two
// synchronising flops, so they stay aligned:
//
//   * a register READ is made on the first clock its strobe is seen and
//     the value is held on DB7-0 for the rest of the strobe, so a read's
//     side effects (the interrupt register's clear, a FIFO pop) happen
//     once;
//   * a register WRITE is made as its strobe ends, with the address and
//     data as they stood on the last clock of it (the data set-up and
//     hold of p. 36 are about WR/'s trailing edge);
//   * a DMA READ drives the FIFO's bottom byte while DACK/ and RD/ are
//     low and takes it out of the FIFO on the first clock the core will
//     take a transfer (`dack_ok`), holding it on DB7-0 from then on;
//   * a DMA WRITE takes DB7-0 as WR/ ends and puts the byte in the FIFO
//     on the next clock the core will take it. A byte written while the
//     chip is not asking for one (DREQ low for that direction) is
//     dropped (doc/esp53c90.md, unverified).
//
// DREQ is low from the clock a DACK/ cycle is seen until its byte has
// moved: the part drops DREQ within its "DACK/ low to DREQ low" time
// (tDARL, C90A pp. 38-39), so a DMA controller that looks at DREQ as its
// cycle ends sees the count of the byte it has just moved, not the one
// before. Without it a controller writes into a full FIFO.
//
// DB7-0 are driven only while a read strobe is active; the raw pins are
// ANDed in so they turn off as the strobe ends rather than two clocks
// later. If a board asserts CS/ and DACK/ together the register access
// wins.
//
// The core is built with an eight-bit DMA bus (DMA16 = 0). REGSET picks
// the part: 0 = 53C90 (the default here), 1 = 53C90A/B, 2 = a 53C94/96
// strapped for mode 0, single bus with eight-bit DMA (53C96 table 5),
// which has no RESETO pin, so `reseto` stays low.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c90_bus #(
    parameter int unsigned REGSET = 0
) (
    input  var logic       clk,
    input  var logic       clk_en,   // the chip's CLK
    input  var logic       reset,    // RESET pin, active high

    input  var logic       cs_n,
    input  var logic       rd_n,
    input  var logic       wr_n,
    input  var logic [3:0] a,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    input  var logic       dack_n,
    output var logic       drq,      // DREQ
    output var logic       int_pull, // 1 = INT/ pulled low (open drain)
    output var logic       reseto,   // RESETO pin level
    output var logic       igs,
    output var logic       tgs,

    // SCSI, single-ended: SDI and the *I/ inputs are `*_n`, SDO and the
    // *O/ outputs are `*_pull` (1 = pulling the line low)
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
    // {cs, rd, wr, dack, a, d} asserted = 1: 4 + 4 + 8 = 16 bits
    logic [15:0] m1, m2;
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {!cs_n, !rd_n, !wr_n, !dack_n, a, d_in};
        m2     <= m1;
        rst_s1 <= reset;
        rst_s2 <= rst_s1;
    end

    wire       s_cs   = m2[15];
    wire       s_rd   = m2[14];
    wire       s_wr   = m2[13];
    wire       s_dack = m2[12];
    wire [3:0] s_a    = m2[11:8];
    wire [7:0] s_d    = m2[7:0];

    wire c_rd = s_cs && s_rd;
    wire c_wr = s_cs && s_wr;
    wire d_rd = !s_cs && s_dack && s_rd;
    wire d_wr = !s_cs && s_dack && s_wr;

    logic       c_rd_q, c_wr_q, d_wr_q;
    logic       rd_pend, rd_done, dr_done, dw_pend;
    logic [3:0] wa, ra;
    logic [7:0] wd, dwd, hold, dhold;

    // what the core is asked this clock: a register write at the end of
    // its strobe, else a pending register read
    wire c_wr_go = c_wr_q && !c_wr;
    wire c_rd_go = rd_pend && !c_wr_go;

    logic [7:0]  core_dout;
    logic [15:0] dack_dout;
    logic        dack_ready, dack_ok, core_reseto, core_drq;

    // one DMA transfer at a time: a pending write, else a read strobe
    wire dma_wr  = dw_pend;
    wire dma_rd  = !dw_pend && d_rd && !dr_done;
    wire dack_go = (dma_wr || dma_rd) && dack_ok;

    esp53c96 #(.REGSET(REGSET), .DMA16(1'b0)) core (
        .clk, .rst(rst_s2), .clk_en,
        .cs(c_wr_go || c_rd_go), .rw(!c_wr_go), .rs(c_wr_go ? wa : ra), .din(wd),
        .dout(core_dout), .dout_oe(),
        .dack(dack_go), .dack_rw(!dw_pend), .dack_n(2'd1), .dack_din({dwd, 8'hFF}),
        .dack_dout, .dack_k(), .dack_ready, .dack_ok,
        .irq(int_pull), .drq(core_drq), .reseto(core_reseto), .igs,
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n,
        .msg_n, .rst_n,
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull,
        .ack_pull, .cd_pull, .io_pull, .msg_pull, .rst_pull
    );

    always_ff @(posedge clk) begin
        c_rd_q <= c_rd;
        c_wr_q <= c_wr;
        d_wr_q <= d_wr;
        if (c_wr) begin
            wa <= s_a;
            wd <= s_d;
        end
        if (d_wr)
            dwd <= s_d;
        // register read: once per strobe
        if (c_rd && !c_rd_q) begin
            rd_pend <= 1'b1;
            ra      <= s_a;
        end else if (c_rd_go)
            rd_pend <= 1'b0;
        if (c_rd_go) begin
            hold    <= core_dout;
            rd_done <= 1'b1;
        end else if (!c_rd)
            rd_done <= 1'b0;
        // DMA read: one byte per strobe
        if (dma_rd && dack_go) begin
            dhold   <= dack_dout[15:8];
            dr_done <= 1'b1;
        end else if (!d_rd)
            dr_done <= 1'b0;
        // DMA write: taken as WR/ ends, dropped if the chip is not asking
        if (d_wr_q && !d_wr)
            dw_pend <= 1'b1;
        else if (dw_pend && (dack_go || !dack_ready))
            dw_pend <= 1'b0;
        if (rst_s2) begin
            rd_pend <= 1'b0;
            rd_done <= 1'b0;
            dr_done <= 1'b0;
            dw_pend <= 1'b0;
        end
    end

    wire c_drive = rd_done && c_rd && !cs_n && !rd_n;
    wire d_drive = d_rd && !dack_n && !rd_n;
    assign d_out  = c_drive ? hold : (dr_done ? dhold : dack_dout[15:8]);
    assign d_oe   = c_drive || d_drive;
    assign drq    = core_drq && !(d_wr || d_wr_q || dw_pend) && !(d_rd && !dr_done);
    assign reseto = (REGSET < 2) && (reset || core_reseto);
    assign tgs    = 1'b0;     // target role: not modelled

    wire unused = ^dack_dout[7:0];
endmodule

`default_nettype wire
