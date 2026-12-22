// wd33c93_bus.sv - the WD33C93 core behind its real host-side pins: /CS,
// /RE, /WE, A0, ALE, /DACK, /DRQ, /MR, CLK, D7..D0 and DP.
//
// The host bus is asynchronous (data sheet pp.39-46). This wrapper runs
// the core on a fast clock; every input pin goes through the same two
// synchronising flops, so they stay aligned with each other:
//
//   * a READ (/CS with /RE, or /DACK with /RE) is performed on the clock
//     its strobe is first seen, and the value held on D7..D0 for the rest
//     of the strobe, so its side effects (reading SCSI Status clears
//     INTRQ, reading Data takes a byte from the FIFO) happen once.
//   * a WRITE (/CS or /DACK with /WE) is performed as its strobe ends,
//     with A0 and the data as they stood on the strobe's last clock (the
//     data sheet's set-up and hold are about the trailing edge, p.39).
//   * ALE's falling edge loads the Address register from D7..D0 (p.10
//     direct addressing); the core does this only when built MUXBUS.
//   * CLK is a clock pin: each rising edge is one enable of the core,
//     so the core clock must be more than twice CLK (20 MHz at most).
//
// /CS must be false during a DMA cycle (p.5); a cycle with both is taken
// as the /CS cycle. D7..D0 and DP are driven only during a read strobe,
// the raw strobe ANDed in so they turn off as it ends. /DRQ is open drain
// in the DMA modes (B chapter p.10): `drq_pull` = 1 pulls it low.
//
// WD bus mode (DMA mode 010, p.12) turns /DRQ into an input and /DACK,
// /RE and /WE into outputs that master a sector buffer. That mode is a
// gap (doc/wd33c93.md): those pins stay inputs and `re_oe`, `we_oe`,
// `rcs_pull` are always 0, which is what the pads need to know.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd33c93_bus #(
    parameter bit         WD33C93B  = 1'b0,
    parameter bit         MUXBUS    = 1'b0,
    parameter int unsigned MICROCODE = 0
) (
    input  var logic       clk,
    input  var logic       rst,         // power-on, not a pin
    input  var logic       clk_pin,     // CLK
    input  var logic       mr_n,        // /MR

    input  var logic       cs_n,
    input  var logic       re_n,
    input  var logic       we_n,
    input  var logic       a0,
    input  var logic       ale,
    input  var logic [7:0] d_in,
    input  var logic       dp_in,
    output var logic [7:0] d_out,
    output var logic       dp_out,
    output var logic       d_oe,
    input  var logic       dack_n,
    output var logic       drq_pull,    // /DRQ pulled low
    output var logic       intrq,
    output var logic       re_oe,       // WD bus mode (a gap): never
    output var logic       we_oe,
    output var logic       rcs_pull,

    // SCSI bus, as the core has it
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
    output var logic [7:0] db_pull,
    output var logic       dbp_pull,
    output var logic       bsy_pull,
    output var logic       sel_pull,
    output var logic       atn_pull,
    output var logic       req_pull,
    output var logic       ack_pull,
    output var logic       cd_pull,
    output var logic       io_pull,
    output var logic       msg_pull
);
    // {clk_pin, mr_n, cs_n, re_n, we_n, a0, ale, dack_n, dp_in, d}
    logic [16:0] m1, m2;
    logic        prev_clk, prev_ale;

    always_ff @(posedge clk) begin
        m1 <= {clk_pin, mr_n, cs_n, re_n, we_n, a0, ale, dack_n, dp_in, d_in};
        m2 <= m1;
        prev_clk <= m2[16];
        prev_ale <= m2[10];
    end

    wire       clk_en = m2[16] && !prev_clk;
    wire       mr     = !m2[15];
    wire       sel_cs = !m2[14];
    wire       re     = !m2[13];
    wire       we     = !m2[12];
    wire       s_a0   = m2[11];
    wire       ale_f  = prev_ale && !m2[10];
    wire       sel_dk = !m2[9] && !sel_cs;
    wire       s_dp   = m2[8];
    wire [7:0] s_d    = m2[7:0];

    wire rd_act = (sel_cs || sel_dk) && re;
    wire wr_act = (sel_cs || sel_dk) && we;

    logic       rd_q, wr_q, wr_dk, wa0, wdp;
    logic [7:0] wd, hold;
    logic       hold_dp;
    always_ff @(posedge clk) begin
        if (rst) begin
            rd_q <= 1'b0; wr_q <= 1'b0; wr_dk <= 1'b0; wa0 <= 1'b0; wdp <= 1'b0;
            wd <= 8'h00;
        end else begin
            rd_q <= rd_act;
            wr_q <= wr_act;
            if (wr_act) begin
                wr_dk <= sel_dk;
                wa0 <= s_a0;
                wd <= s_d;
                wdp <= s_dp;
            end
        end
    end

    wire rd_go = rd_act && !rd_q;    // the read strobe's first clock
    wire wr_go = wr_q && !wr_act;    // the clock after the write strobe

    logic [7:0] c_dout, c_dack_dout;
    logic       c_dp, c_drq;
    wire        cyc_cs = (rd_go && sel_cs) || (wr_go && !wr_dk);
    wire        cyc_dk = (rd_go && sel_dk) || (wr_go && wr_dk);

    wd33c93 #(.WD33C93B(WD33C93B), .MUXBUS(MUXBUS), .MICROCODE(MICROCODE)) core (
        .clk, .rst, .clk_en, .mr,
        .cs(cyc_cs), .rw(rd_go), .a0(rd_go ? s_a0 : wa0), .din(ale_f ? s_d : wd),
        .dp_in(wdp), .dout(c_dout), .dout_oe(), .dp_out(c_dp), .ale(ale_f),
        .drq(c_drq), .dack(cyc_dk), .dack_rw(rd_go), .dack_din(wd),
        .dack_dout(c_dack_dout),
        .irq(intrq),
        .db_n, .dbp_n, .bsy_n, .sel_n, .atn_n, .req_n, .ack_n, .cd_n, .io_n, .msg_n,
        .db_pull, .dbp_pull, .bsy_pull, .sel_pull, .atn_pull, .req_pull, .ack_pull,
        .cd_pull, .io_pull, .msg_pull
    );

    always_ff @(posedge clk)
        if (rd_go) begin
            hold    <= sel_cs ? c_dout : c_dack_dout;
            hold_dp <= c_dp;
        end

    assign d_out    = hold;
    assign dp_out   = hold_dp;
    // the raw strobe ANDed in: D7..D0 turn off as /RE goes high
    assign d_oe     = rd_q && rd_act && !re_n;
    assign drq_pull = c_drq;
    assign re_oe    = 1'b0;
    assign we_oe    = 1'b0;
    assign rcs_pull = 1'b0;
endmodule

`default_nettype wire
