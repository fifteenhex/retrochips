// scn2681_bus.sv - the SCN2681 core behind its real pins: the CEN, RDN and
// WRN cycle, X1/CLK as a level, RESET, and the serial and port pins.
//
// The 2681's bus is asynchronous (p. 2-190, Figure 2 p. 2-204): with CEN
// low, RDN low presents the addressed register on D7..D0 ("the read cycle
// begins on the falling edge of RDN") and WRN low loads the bus into it
// ("the transfer occurs on the rising edge of the signal"). "CEN and RDN
// (also CEN and WRN) are AND'ed internally. As a consequence, the signal
// asserted last initiates the cycle and the signal negated first
// terminates the cycle" (p. 2-203 note 8). There is no acknowledge pin on
// the 2681 (the MC68681 has DTACK; this part does not): the board times
// the cycle itself.
//
// This wrapper runs the core on a fast clock. Every input pin goes through
// the same two synchronising flops, so they stay aligned: the cycle is
// CEN & (RDN | WRN) low on the synchronised pins, and it TERMINATES on the
// clock that it is seen to end; that clock is the core's `stb`, with the
// address, direction and data captured on the clock before, while the
// cycle was still on. So a write lands, and a read's side effects (FIFO
// pop, IPCR clear, MR pointer, start/stop counter) happen, at the end of
// the cycle. X1/CLK's rising edge is `x1_en`. The core is built with
// SYNC_INPUTS = 0, because its pins arrive through these flops. The core
// clock must be several times X1 and several times faster than the
// shortest strobe (tRW = 225 ns, p. 2-202): 40 MHz or more.
//
// D7..D0 are driven while CEN and RDN are both low on the raw pins (so the
// drivers let go as the cycle ends, tDF), with the data the core gives for
// the address on the synchronised pins.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681_bus (
    input  var logic       clk,      // core clock, not a package pin
    input  var logic       reset,    // RESET pin, active high
    input  var logic       x1,       // X1/CLK pin level
    input  var logic       cen_n,
    input  var logic       rdn,
    input  var logic       wrn,
    input  var logic [3:0] a,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic       rxda,
    input  var logic       rxdb,
    output var logic       txda,
    output var logic       txdb,
    input  var logic [6:0] ip,
    output var logic [7:0] op,
    output var logic [7:0] op_od,
    output var logic       intr_pull
);
    // {reset, x1, cen_n, rdn, wrn, a[3:0], d[7:0], rxda, rxdb, ip[6:0]}
    // 1+1+1+1+1+4+8+1+1+7 = 26 bits
    logic [25:0] m1, m2;
    logic [16:0] prev;           // m2[24:8]: x1, cen_n, rdn, wrn, a, d

    always_ff @(posedge clk) begin
        m1   <= {reset, x1, cen_n, rdn, wrn, a, d_in, rxda, rxdb, ip};
        m2   <= m1;
        prev <= m2[24:8];
    end

    wire       rst_s  = m2[25];
    wire       x1_s   = m2[24];
    wire       cen_s  = m2[23];
    wire       rdn_s  = m2[22];
    wire       wrn_s  = m2[21];
    wire [3:0] a_s    = m2[20:17];

    wire       x1_en  = x1_s && !prev[16];
    wire       on_now = !cen_s && (!rdn_s || !wrn_s);
    wire       on_was = !prev[15] && (!prev[14] || !prev[13]);
    wire       stb    = on_was && !on_now;

    // the access as it stood on its last clock
    wire       a_rw = !prev[14];
    wire [3:0] a_a  = prev[12:9];
    wire [7:0] a_d  = prev[8:1];

    logic core_oe;

    scn2681 #(.SYNC_INPUTS(1'b0)) core (
        .clk, .rst(rst_s), .x1_en,
        .cs(stb ? 1'b1 : on_now), .rw(stb ? a_rw : !rdn_s),
        .addr(stb ? a_a : a_s), .din(a_d), .stb,
        .dout(d_out), .dout_oe(core_oe),
        .rxda(m2[8]), .rxdb(m2[7]), .txda, .txdb, .ip(m2[6:0]),
        .op, .op_od, .intr_pull
    );

    wire unused = &{1'b0, prev[0]};

    assign d_oe = !cen_n && !rdn && core_oe && !cen_s && !rdn_s;
endmodule

`default_nettype wire
