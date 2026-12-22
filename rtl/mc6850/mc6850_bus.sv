// mc6850_bus.sv - the MC6850 core behind its real pins: the E-clocked
// bus and the two serial clocks as levels.
//
// The 6850 is a synchronous 6800-family peripheral: CS0, CS1, /CS2, RS
// and R/W are set up before E rises, data is transferred while E is
// high, and the access takes effect on the FALLING edge of E (data sheet
// p.3-497 Figure 7, p.3-499 "Enable", p.3-500 TDR).
//
// This wrapper runs the core on a fast clock. Every input pin, E, TX CLK
// and RX CLK included, goes through the same two synchronising flops, so
// they stay aligned with each other: the falling edge of the synchronised
// E is the core's `e_en`, and the access uses the bus values captured on
// the clock before it, sampled while E was still high. The falling edge
// of TX CLK is `txc_en` and the rising edge of RX CLK is `rxc_en`; RxD,
// /CTS and /DCD pass through the same flops, so in the divide-by-one
// mode the data is sampled exactly where the clock edge was (the core is
// built with SYNC_INPUTS = 0 for that reason). The core clock must be
// several times the fastest of E, TX CLK and RX CLK.
//
// The 6850 has no reset pin: `por` stands for its power-on reset (not a
// package pin), synchronous to the core clock, active high.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6850_bus (
    input  var logic       clk,
    input  var logic       por,      // power-on reset, not a package pin
    input  var logic       e,
    input  var logic       cs0,
    input  var logic       cs1,
    input  var logic       cs2_n,
    input  var logic       rw,
    input  var logic       rs,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic       tx_clk,
    input  var logic       rx_clk,
    input  var logic       rxd,
    output var logic       txd,
    input  var logic       cts_n,
    input  var logic       dcd_n,
    output var logic       rts_n,
    output var logic       irq_pull
);
    // {e, cs0, cs1, cs2_n, rw, rs, d, tx_clk, rx_clk, rxd, cts_n, dcd_n}
    // 1+1+1+1+1+1+8+1+1+1+1+1 = 19 bits
    logic [18:0] m1, m2;
    logic [15:0] prev;           // m2[18:3]: the pins that are edge-detected or captured
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {e, cs0, cs1, cs2_n, rw, rs, d_in, tx_clk, rx_clk, rxd, cts_n, dcd_n};
        m2     <= m1;
        prev   <= m2[18:3];
        rst_s1 <= por;
        rst_s2 <= rst_s1;
    end

    wire e_s     = m2[18];
    wire e_fall  = prev[15] && !e_s;
    wire tx_fall = prev[1] && !m2[4];
    wire rx_rise = !prev[0] && m2[3];

    // the access as it stood while E was high
    wire       a_cs = prev[14] && prev[13] && !prev[12];
    wire       a_rw = prev[11];
    wire       a_rs = prev[10];
    wire [7:0] a_d  = prev[9:2];

    wire        live_cs = m2[17] && m2[16] && !m2[15];
    logic       core_oe;

    mc6850 #(.SYNC_INPUTS(1'b0)) core (
        .clk, .rst(rst_s2), .e_en(e_fall), .txc_en(tx_fall), .rxc_en(rx_rise),
        .cs(e_fall ? a_cs : live_cs), .rw(e_fall ? a_rw : m2[14]),
        .rs(e_fall ? a_rs : m2[13]), .din(a_d),
        .dout(d_out), .dout_oe(core_oe),
        .rxd(m2[2]), .txd, .cts_n(m2[1]), .dcd_n(m2[0]), .rts_n, .irq_pull
    );

    // Outside the falling-edge clock the core sees the live (synchronised)
    // select, so `d_out` follows the current cycle; side effects happen
    // only on `e_en`, with the captured values. The bus is driven only
    // while E is high; the raw pin is ANDed in so the drivers turn off as
    // E falls, not two core clocks later (tDHR, p.3-497).
    assign d_oe = e && e_s && core_oe;
endmodule

`default_nettype wire
