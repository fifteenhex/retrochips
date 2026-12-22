// mk48t02_bus.sv - the MK48T02 core behind its asynchronous SRAM bus.
//
// The bus ([DS88] = SGS-Thomson MK48T02/12(B) data sheet, June 1988,
// pp. 1, 3, 4: the truth table, READ MODE, WRITE MODE, Figures 3 and 4):
//
//   Read   "whenever W (Write Enable) is high and E (Chip Enable) is low";
//          the outputs are driven while G is low as well (truth table:
//          E low, G high, W high is a Read with DQ High-Z). Ripple-through:
//          the data follow the address with E held low.
//   Write  "whenever the W and E inputs are held low. The start of a
//          Write is referenced to the latter occurring falling edge of
//          either W or E. A Write is terminated by the earlier rising
//          edge of W or E. The addresses must be held valid throughout
//          the cycle." Data are set up tDS before the end of the write
//          and held tDH = 0 ns after it. "G is a DON'T CARE in the write
//          mode ... a low on W will disable the outputs tWEZ after W
//          falls."
//   Power  below VPFD the part is deselected whatever the pins say
//          (`vcc_ok`, the voltage monitor, which is not a pin).
//
// Every pin goes through the same two synchronising flops, so they stay
// aligned with each other, and the end of a write is acted on with the
// address and data sampled on the clock BEFORE it -- what was on the pins
// while E and W were both still low; tDH = 0 ns allows nothing later.
// The core clock must be several times faster than the shortest strobe
// (tWEW = 75 ns on the -12 part, so about 50 MHz for the fastest grade;
// a 68030 board's cycle is several times longer than that).
//
// The data pins are driven while E and G are low and W is high on the
// pins themselves, as well as after the synchroniser, so the drivers let
// go as the pin is released (tCEZ, tOEZ, tWEZ), not two clocks later.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mk48t02_bus #(
    parameter int ABITS      = 11,
    parameter bit KICK_START = 1'b1,
    parameter int CAL_CYCLES = 128
) (
    input  var logic             clk,
    input  var logic             por,      // battery connected (not a pin)
    input  var logic             osc_en,   // 32.768 kHz oscillator (internal)
    input  var logic             vcc_ok,   // Vcc above VPFD (internal monitor)
    input  var logic             bat_ok,   // battery above its threshold
    input  var logic             e_n,
    input  var logic             g_n,
    input  var logic             w_n,
    input  var logic [ABITS-1:0] a,
    input  var logic [7:0]       dq_in,
    output var logic [7:0]       dq_out,
    output var logic             dq_oe
);
    localparam int W = 3 + ABITS + 8;   // {e_n, g_n, w_n, a, dq}
    logic [W-1:0]       m1, m2;
    logic [ABITS+7:0]   prev;           // {a, dq} one clock older
    logic [1:0]         vcc_s;
    always_ff @(posedge clk) begin
        m1    <= {e_n, g_n, w_n, a, dq_in};
        m2    <= m1;
        prev  <= m2[ABITS+7:0];
        vcc_s <= {vcc_s[0], vcc_ok};
    end
    wire             e_s = m2[W-1], g_s = m2[W-2], w_s = m2[W-3];
    wire [ABITS-1:0] a_s = m2[ABITS+7:8];
    wire [ABITS-1:0] a_p = prev[ABITS+7:8];
    wire [7:0]       d_p = prev[7:0];

    // a write is E and W both low; it ends at the first of them to rise
    wire  wr_now = !e_s && !w_s;
    logic wr_prev;
    always_ff @(posedge clk) wr_prev <= wr_now && !por;
    wire  wr_end = wr_prev && !wr_now;

    logic [7:0] core_dout;
    logic       core_oe;
    mk48t02 #(.ABITS(ABITS), .KICK_START(KICK_START), .CAL_CYCLES(CAL_CYCLES)) core (
        .clk, .rst(por), .osc_en,
        .vcc_ok(vcc_s[1]), .bat_ok,
        .cs(!e_s), .oe(!g_s), .we(!w_s),
        .wr(wr_end), .addr(wr_end ? a_p : a_s), .din(d_p),
        .dout(core_dout), .dout_oe(core_oe)
    );

    assign dq_out = core_dout;
    assign dq_oe  = !e_n && !g_n && w_n && vcc_ok && core_oe;
endmodule

`default_nettype wire
