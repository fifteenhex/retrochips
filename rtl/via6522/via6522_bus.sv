// via6522_bus.sv - the 6522 core behind its real bus protocol.
//
// The 6522 is a synchronous peripheral: CS1, /CS2, R/W and RS3..RS0 are
// set up while PHI2 is low, data is transferred while PHI2 is high, and
// the access takes effect on the FALLING edge of PHI2. The timers count
// on every PHI2 cycle whether or not the chip is selected.
//
// This wrapper runs the core on a fast clock. Every bus pin, PHI2
// included, goes through the same two synchronising flops, so they stay
// aligned with each other; the falling edge of the synchronised PHI2 is
// the core's `phi2_en`, and the access uses the bus values captured on
// the clock before it, which were sampled while PHI2 was still high.
// The core clock must therefore be several times PHI2 (the 6522's
// address and data hold times after PHI2 falls are about 10 ns, which
// the synchroniser delay respects only because both paths have it).
//
// /RES is synchronous to the core clock and active low.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module via6522_bus (
    input  var logic       clk,
    input  var logic       res_n,
    input  var logic       phi2,
    input  var logic       cs1,
    input  var logic       cs2_n,
    input  var logic       rw,
    input  var logic [3:0] rs,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic [7:0] pa_in,
    output var logic [7:0] pa_out,
    output var logic [7:0] pa_oe,
    input  var logic       ca1,
    input  var logic       ca2_in,
    output var logic       ca2_out,
    output var logic       ca2_oe,
    input  var logic [7:0] pb_in,
    output var logic [7:0] pb_out,
    output var logic [7:0] pb_oe,
    input  var logic       cb1_in,
    output var logic       cb1_out,
    output var logic       cb1_oe,
    input  var logic       cb2_in,
    output var logic       cb2_out,
    output var logic       cb2_oe,
    output var logic       irq_pull
);
    // {phi2, cs1, cs2_n, rw, rs, d}: 1+1+1+1+4+8 = 16 bits
    logic [15:0] m1, m2, prev;
    logic        rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {phi2, cs1, cs2_n, rw, rs, d_in};
        m2     <= m1;
        prev   <= m2;
        rst_s1 <= !res_n;
        rst_s2 <= rst_s1;
    end

    wire phi2_s    = m2[15];
    wire phi2_fall = prev[15] && !phi2_s;
    // The access as it stood while PHI2 was high.
    wire       a_cs = prev[14] && !prev[13];
    wire       a_rw = prev[12];
    wire [3:0] a_rs = prev[11:8];
    wire [7:0] a_d  = prev[7:0];

    wire        live_cs = m2[14] && !m2[13];
    logic [7:0] core_dout;
    logic       core_oe;

    via6522 core (
        .clk, .rst(rst_s2), .phi2_en(phi2_fall),
        .cs(phi2_fall ? a_cs : live_cs), .rw(phi2_fall ? a_rw : m2[12]),
        .rs(phi2_fall ? a_rs : m2[11:8]), .din(a_d),
        .dout(core_dout), .dout_oe(core_oe),
        .pa_in, .pa_out, .pa_oe, .ca1, .ca2_in, .ca2_out, .ca2_oe,
        .pb_in, .pb_out, .pb_oe, .cb1_in, .cb1_out, .cb1_oe,
        .cb2_in, .cb2_out, .cb2_oe, .irq_pull
    );

    // Outside the falling-edge clock the core sees the live (synchronised)
    // select, so `dout`/`dout_oe` follow the current cycle; its side
    // effects still happen only on `phi2_en`, with the captured values.
    // The bus is driven only while PHI2 is high. The synchronised PHI2
    // lags the pin by two clocks, so it alone would keep driving D into
    // the low half of the next cycle; the raw pin is ANDed in so the
    // drivers turn off as the pin falls (the data sheet's hold time,
    // not two core clocks later).
    assign d_out = core_dout;
    assign d_oe  = phi2 && phi2_s && core_oe;
endmodule

`default_nettype wire
