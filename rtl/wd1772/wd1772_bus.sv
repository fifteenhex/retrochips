// wd1772_bus.sv - the WD1772 core behind its /CS, R/W, A1-A0, DAL bus and
// its CLK and /MR pins.
//
// The bus (data sheet pp. 44-47, timing pp. 61-62): a cycle is /CS low,
// with R/W high a read and low a write; A1-A0 select the register. The
// timing table gives an address set-up of TAS = 50 ns to /CS falling and a
// hold of TAH = 20 ns after it rises; R/W the same (TSET 0, THLD 0); write
// data a set-up of TDS = 150 ns to the END of the cycle and a hold of
// TDH = 0. And the note under it: "DRQ and INTRQ reset are from rising
// edge (lagging) of RE, whereas resets are from falling edge (leading) of
// WE". So:
//
//   /CS falls, R/W low   wr_begin (the write's resets)
//   /CS rises, R/W low   wr_end, with the data as it was while /CS was low
//   /CS rises, R/W high  rd_end (the read's resets)
//
// Every bus pin goes through the same two synchronising flops, so they
// stay aligned, and a third flop holds them one clock longer: on the clock
// the synchronised /CS rises, that copy is what the pins carried before
// /CS moved (TDH is 0, so the data may change with it), and the end of
// the cycle takes its address, R/W and data from there.
//
// DAL is driven while the synchronised cycle is a read AND the raw pins
// still say read, so the drivers let go as /CS rises, not two clocks
// later. The register driven is the snapshot's.
//
// CLK is synchronised by three flops and its rising edge is the core's
// `tick`, so the core clock must be faster than twice CLK (8 MHz, p. 44):
// over 16 MHz. /MR is a synchronised level; its 50 us minimum (p. 64 TMR)
// is far longer than the synchroniser.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd1772_bus #(
    parameter bit WD1770 = 1'b0
) (
    input  var logic       clk,
    input  var logic       clk_pin,     // CLK, 8 MHz
    input  var logic       mr_n,
    input  var logic       cs_n,
    input  var logic       rw,
    input  var logic [1:0] a,
    input  var logic [7:0] dal_in,
    output var logic [7:0] dal_out,
    output var logic       dal_oe,
    output var logic       drq,
    output var logic       intrq,

    input  var logic       rd_n,
    input  var logic       ip_n,
    input  var logic       tr00_n,
    input  var logic       wprt_n,
    input  var logic       dden_n,
    output var logic       step,
    output var logic       dirc,
    output var logic       mo,
    output var logic       wg,
    output var logic       wd
);
    // {cs_n, rw, a, dal}: 1 + 1 + 2 + 8 = 12 bits
    logic [11:0] m1, m2;
    logic [2:0]  ck;
    logic [1:0]  mr;
    logic        cs_d;            // m2's /CS one clock ago
    logic [10:0] snap;            // {rw, a, dal} one clock before m2
    always_ff @(posedge clk) begin
        m1 <= {cs_n, rw, a, dal_in};
        m2 <= m1;
        cs_d <= m2[11];
        ck <= {ck[1:0], clk_pin};
        mr <= {mr[0], mr_n};
        snap <= m2[10:0];
    end
    wire rst  = !mr[1];
    wire cs_l = !m2[11];
    wire fall = cs_l && cs_d;      // /CS just fell
    wire rise = !cs_l && !cs_d;    // /CS just rose

    wire [1:0] ra = cs_l ? m2[9:8] : snap[9:8];
    wire       rd_now = cs_l && m2[10];

    logic [7:0] core_dout;
    logic       core_oe;
    wd1772 #(.WD1770(WD1770)) core (
        .clk, .rst, .tick(ck[1] && !ck[2]),
        .addr(ra),
        .rd(rd_now),
        .rd_end(rise && snap[10]),
        .wr_begin(fall && !m2[10]),
        .wr_end(rise && !snap[10]),
        .din(snap[7:0]),
        .dout(core_dout), .dout_oe(core_oe),
        .drq, .intrq,
        .rd_n, .ip_n, .tr00_n, .wprt_n, .dden_n,
        .step, .dirc, .mo, .wg, .wd
    );

    assign dal_out = core_dout;
    assign dal_oe  = core_oe && !cs_n && rw;
endmodule

`default_nettype wire
