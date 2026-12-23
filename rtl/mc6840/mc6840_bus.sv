// mc6840_bus.sv - the MC6840 core behind its real pins: the E-clocked bus,
// /RESET, and the timer clock and gate inputs as levels.
//
// The 6840 is a synchronous 6800-family peripheral. In the manual's
// timing (Figure 2-5, p.2-5 and p.2-6) the selects, RS2..RS0 and R/W are
// set up before E rises; write data is set up before E falls and held
// after it (TDSW, tH), so a write is taken on the FALLING edge of E; read
// data is valid within tBD of E rising and held TOH after it falls. E is
// also the internal clock of every timer, so it must run continuously
// (p.2-4: "the free running requirement on E").
//
// This wrapper runs the core on a fast clock. Every input pin, E, /RESET
// and the six timer inputs included, goes through the same two
// synchronising flops, so they stay aligned with each other: the falling
// edge of the synchronised E is the core's `e_en`, and the access uses
// the bus values captured on the clock before it, sampled while E was
// still high. /C1../C3 and /G1../G3 reach the core through the same
// flops, and the core samples them on `e_en`: a level they hold across a
// falling edge of E is seen there. The core clock must be several times
// E.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc6840_bus (
    input  var logic       clk,
    input  var logic       e,
    input  var logic       reset_n,  // /RESET
    input  var logic       cs0_n,    // /CS0
    input  var logic       cs1,      // CS1
    input  var logic       rw,
    input  var logic [2:0] rs,       // RS2..RS0
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic [2:0] c_n,      // /C1../C3 (index 0 = timer 1)
    input  var logic [2:0] g_n,      // /G1../G3
    output var logic [2:0] o,        // O1..O3
    output var logic       irq_pull  // 1 = /IRQ pulled low
);
    // {e, cs0_n, cs1, rw, rs, d, reset_n, c_n, g_n}
    // 1+1+1+1+3+8+1+3+3 = 22 bits
    logic [21:0] m1, m2;
    logic [14:0] prev;               // m2[21:7]: E and the access, as last clocked

    always_ff @(posedge clk) begin
        m1   <= {e, cs0_n, cs1, rw, rs, d_in, reset_n, c_n, g_n};
        m2   <= m1;
        prev <= m2[21:7];
    end

    wire e_s    = m2[21];
    wire e_fall = prev[14] && !e_s;

    // the access as it stood while E was high
    wire       a_cs = !prev[13] && prev[12];
    wire       a_rw = prev[11];
    wire [2:0] a_rs = prev[10:8];
    wire [7:0] a_d  = prev[7:0];

    wire live_cs = !m2[20] && m2[19];
    logic core_oe;

    mc6840 core (
        .clk, .rst(!m2[6]), .e_en(e_fall),
        .cs(e_fall ? a_cs : live_cs), .rw(e_fall ? a_rw : m2[18]),
        .rs(e_fall ? a_rs : m2[17:15]), .din(a_d),
        .dout(d_out), .dout_oe(core_oe),
        .c_n(m2[5:3]), .g_n(m2[2:0]), .o, .irq_pull
    );

    // Outside the falling-edge clock the core sees the live (synchronised)
    // select, so `d_out` follows the current cycle; side effects happen
    // only on `e_en`, with the captured values. The bus is driven only
    // while E is high; the raw pin is ANDed in so the drivers turn off as
    // E falls, not two core clocks later (TOH, p.2-6).
    assign d_oe = e && e_s && core_oe;
endmodule

`default_nettype wire
