// ns16550_bus.sv - the 16550 core behind its real pins: the bus strobes,
// the address strobe latch, DDIS, and XIN and RCLK as clocks.
//
// The 16550's bus is asynchronous (PC16550D p.11 Figures 4 and 5): the
// chip is selected when CS0 and CS1 are high and /CS2 is low; a read is
// RD high or /RD low, a write WR high or /WR low, and only one of each
// pair need be used. /ADS low lets A2..A0 and the chip selects through;
// its rising edge latches them for a CPU whose address does not stay
// valid through the strobe (p.4 ADS). Tie /ADS low and they are live.
//
// This wrapper runs the core on a fast clock. Every input pin goes
// through the same two synchronising flops, so they stay aligned with
// each other:
//
//   * a READ is performed on the clock its strobe is first seen; the
//     value is held on D7..D0 for the rest of the strobe, so the read's
//     side effects (popping the FIFO, clearing LSR or MSR) happen once
//     and the CPU sees what the chip presented as the strobe began. That
//     is also what "the UART freezes all interrupts" during an IIR read
//     (p.22 8.6.5) amounts to from outside.
//   * a WRITE is performed as its strobe ends, with the address and data
//     as they stood on the last clock of the strobe (the data sheet's
//     tDS/tDH are about the trailing edge).
//   * XIN and RCLK are clock pins: each rising edge is one enable of the
//     core. The core clock must therefore be more than twice the faster
//     of the two (24 MHz XIN at most, p.10 Figure 1).
//
// D7..D0 are driven only while the read strobe is active; the raw pin is
// ANDed in so they turn off as the strobe ends rather than two clocks
// later. DDIS is low exactly while they are driven (p.5 DDIS).
//
// MR is synchronised and active high, as on the package.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ns16550_bus (
    input  var logic       clk,
    input  var logic       mr,
    input  var logic       xin,
    output var logic       xout,
    input  var logic       rclk,
    output var logic       baudout_n,

    input  var logic       cs0,
    input  var logic       cs1,
    input  var logic       cs2_n,
    input  var logic       ads_n,
    input  var logic [2:0] a,
    input  var logic       rd,
    input  var logic       rd_n,
    input  var logic       wr,
    input  var logic       wr_n,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    output var logic       ddis,

    input  var logic       sin,
    output var logic       sout,
    input  var logic       cts_n,
    input  var logic       dsr_n,
    input  var logic       dcd_n,
    input  var logic       ri_n,
    output var logic       dtr_n,
    output var logic       rts_n,
    output var logic       out1_n,
    output var logic       out2_n,
    output var logic       intr,
    output var logic       txrdy_n,
    output var logic       rxrdy_n
);
    // {xin, rclk, cs0, cs1, cs2_n, ads_n, a, rd, rd_n, wr, wr_n, d}
    logic [20:0] m1, m2;
    logic [1:0]  prev;             // XIN and RCLK a clock earlier
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {xin, rclk, cs0, cs1, cs2_n, ads_n, a, rd, rd_n, wr, wr_n, d_in};
        m2     <= m1;
        prev   <= m2[20:19];
        rst_s1 <= mr;
        rst_s2 <= rst_s1;
    end

    wire       xin_en  = m2[20] && !prev[1];
    wire       rclk_en = m2[19] && !prev[0];
    wire       live_cs = m2[18] && m2[17] && !m2[16];
    wire       ads_hi  = m2[15];
    wire [2:0] live_a  = m2[14:12];
    wire [7:0] d_s     = m2[7:0];

    // the /ADS latch: transparent while low, holding from its rising edge
    logic [2:0] lat_a;
    logic       lat_cs;
    always_ff @(posedge clk) begin
        if (!ads_hi) begin
            lat_a  <= live_a;
            lat_cs <= live_cs;
        end
    end
    wire       sel = ads_hi ? lat_cs : live_cs;
    wire [2:0] adr = ads_hi ? lat_a  : live_a;

    wire rd_act = sel && (m2[11] || !m2[10]);
    wire wr_act = sel && (m2[9]  || !m2[8]);

    logic       rd_q, wr_q;
    logic [2:0] wa;
    logic [7:0] wd, hold;
    always_ff @(posedge clk) begin
        rd_q <= rd_act;
        wr_q <= wr_act;
        if (wr_act) begin
            wa <= adr;
            wd <= d_s;
        end
    end

    wire rd_go = rd_act && !rd_q;    // the strobe's first clock
    wire wr_go = wr_q && !wr_act;    // the clock after it ends

    logic [7:0] core_dout;
    ns16550 core (
        .clk, .rst(rst_s2), .xin_en, .rclk_en, .rclk_baud(1'b0),
        .cs(rd_go || wr_go), .rd(rd_go), .wr(wr_go && !rd_go),
        .addr(rd_go ? adr : wa), .din(wd),
        .dout(core_dout), .dout_oe(),
        .sin, .sout, .cts_n, .dsr_n, .dcd_n, .ri_n,
        .dtr_n, .rts_n, .out1_n, .out2_n,
        .intr, .txrdy_n, .rxrdy_n, .baudout_n, .baud_en()
    );

    always_ff @(posedge clk)
        if (rd_go)
            hold <= core_dout;

    assign d_out = hold;
    assign d_oe  = rd_q && rd_act && (rd || !rd_n);
    assign ddis  = !d_oe;
    // the oscillator's inverting amplifier: XOUT is unused with an
    // external clock on XIN (p.7 XOUT)
    assign xout  = !xin;
endmodule

`default_nettype wire
