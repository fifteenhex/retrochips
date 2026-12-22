// i8042_bus.sv - the 8042 core behind its real pins: the asynchronous
// host bus (/CS, /RD, /WR, A0, D7..D0), the crystal, /RESET, and the
// two 8-bit ports and two test inputs as the keyboard-controller
// firmware uses them.
//
// THE HOST BUS (UPI-41A User's Manual p. 2-15, table 2-4): with /CS low,
// /RD low reads the output buffer (A0 = 0) or the status register
// (A0 = 1); /WR low writes the input buffer and latches A0 into F1. The
// strobes are asynchronous to the controller's crystal. Every bus pin
// goes through the same two synchronising flops, so they stay aligned;
// a read's side effect (OBF cleared) and a write's (the byte latched,
// IBF set) happen when the synchronised strobe RISES, with the values
// sampled on the clock before, while the strobe was still low. The data
// hold time after /WR is 0 ns (W83C42 p. 5, T8), which the shared delay
// respects only because data and strobe are sampled together. The
// output is driven combinationally from the raw /CS and /RD and the raw
// A0, so D7..D0 follow the pins as on the part (W83C42 T10, 20 ns).
//
// THE CRYSTAL: XIN, as a clock-level input sampled by `clk`, divided by
// 15 into the core's tick -- the UPI-41A's instruction cycle (p. 2-8:
// the oscillator divided by 3 into states, by 5 into cycles). `clk`
// must run at four or more times XIN (12 MHz on a PC/AT; W83C42 p. 1:
// 6 to 12 MHz).
//
// THE PORTS. Which bit of which port is which signal follows the IBM
// firmware (PS/2 Hardware Interface Technical Reference, Keyboard/
// Auxiliary Device Controller pp. 8-9, 13) and the W83C42's pin
// description (pp. 3-4), which agree on the keyboard half:
//   T0   keyboard clock in        P10  keyboard data in
//   T1   auxiliary clock in       P11  auxiliary data in
//   P17..P12  straps (P17 the keyboard inhibit switch)
//   P20  /RC, processor reset     P21  gate A20
//   P22  auxiliary data out       P23  auxiliary clock out
//   P24  IRQ1 (output buffer full, keyboard)
//   P25  IRQ12 (output buffer full, auxiliary)
//   P26  keyboard clock out       P27  keyboard data out
// P2's outputs are LEVELS here, 1 = the pin high (the line released).
// That the PS/2 controller's "output port" and "input port" are P2 and
// P1 is the W83C42's assignment (P2 has RC, GA20, the OBF interrupt and
// the keyboard clock and data at the bits the IBM output port has
// them); the auxiliary pins follow from the same bit numbers and are
// UNVERIFIED against an IBM schematic. On a W83C42 (an AT controller
// with no auxiliary port) T1 is the keyboard DATA input instead.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8042_bus (
    input  var logic       clk,
    input  var logic       reset_n,    // /RESET, pin 4
    input  var logic       xin,        // the crystal, pin 2

    input  var logic       cs_n,
    input  var logic       rd_n,
    input  var logic       wr_n,
    input  var logic       a0,         // A2 on a PC (port 64h); A0 on Intel parts
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic       t0,
    input  var logic       t1,
    input  var logic [7:0] p1,         // port 1 pins
    output var logic [7:0] p2          // port 2 pin levels
);
    // ---- the crystal, divided by 15 ------------------------------------

    logic       x1, x2, x3;
    logic [3:0] xdiv;
    logic       tick;
    logic       rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        x1 <= xin; x2 <= x1; x3 <= x2;
        rst_s1 <= !reset_n; rst_s2 <= rst_s1;
        tick <= 1'b0;
        if (x2 && !x3) begin
            if (xdiv == 4'd14) begin
                xdiv <= '0;
                tick <= 1'b1;
            end else begin
                xdiv <= xdiv + 4'd1;
            end
        end
        if (rst_s2) xdiv <= '0;
    end

    // ---- the host bus ----------------------------------------------------

    // {cs_n, rd_n, wr_n, a0, d}: 1+1+1+1+8 = 12 bits
    logic [11:0] m1, m2, prev;
    always_ff @(posedge clk) begin
        m1   <= {cs_n, rd_n, wr_n, a0, d_in};
        m2   <= m1;
        prev <= m2;
    end
    wire p_cs = !prev[11];
    wire rd_end = p_cs && !prev[10] && m2[10];
    wire wr_end = p_cs && !prev[9]  && m2[9];
    wire acc    = rd_end || wr_end;

    logic [7:0] core_dout;
    logic       core_oe;
    logic       kclk_pull, kdat_pull, aclk_pull, adat_pull;
    logic       irq1, irq12, a20, rc_n;

    i8042 core (
        .clk, .rst(rst_s2), .tick,
        .cs(acc), .rd(rd_end), .wr(wr_end),
        // the access's own A0 on its clock; the live pin otherwise, for
        // the read mux
        .a0(acc ? prev[8] : a0), .din(prev[7:0]),
        .dout(core_dout), .dout_oe(core_oe),
        .kbd_clk_in(t0), .kbd_dat_in(p1[0]),
        .kbd_clk_pull(kclk_pull), .kbd_dat_pull(kdat_pull),
        .aux_clk_in(t1), .aux_dat_in(p1[1]),
        .aux_clk_pull(aclk_pull), .aux_dat_pull(adat_pull),
        .p1_in(p1[7:2]),
        .irq1, .irq12, .a20, .rc_n
    );

    // the core's own dout_oe is for its strobed cycle; the pins drive
    // for as long as /CS and /RD are both low
    wire unused_oe = core_oe;
    assign d_out = core_dout;
    assign d_oe  = !cs_n && !rd_n;

    assign p2 = {!kdat_pull, !kclk_pull, irq12, irq1,
                 !aclk_pull, !adat_pull, a20, rc_n};
endmodule

`default_nettype wire
