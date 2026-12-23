// i8259a_bus.sv - the 8259A core behind its real strobes: /CS, /RD, /WR,
// A0, D7..D0 and /INTA, asynchronous to `clk`, and the SP/EN pin.
//
// The part has no clock (p. 2-120), so each strobe acts at one of its
// edges, found here by two synchronising flops and a third to compare:
//   * a WRITE is taken at the RISING edge of /WR with /CS low, with the
//     A0 and data sampled on the clock before, while /WR was still low:
//     the data sheet times data and A0 to /WR rising (TDVWH, TAHWL,
//     p. 2-134) and lets data go 0 ns after it (TWHDX, 8259A);
//   * a READ is taken at the FALLING edge of /RD with /CS low (A0 and /CS
//     are set up 0 ns before it, TAHRL); the byte then driven is held
//     until /RD or /CS rises, so a poll's word does not change under the
//     reader when its ISR bit lands. Before that clock D7..D0 carry the
//     core's live read mux, as the part's do from /RD falling (TRLDV);
//   * an INTA PULSE is taken at the FALLING edge of /INTA, independent of
//     /CS (p. 2-121): the resolution freezes there (Figure 9). The byte
//     for that pulse is driven from the strobe clock until /INTA rises,
//     so it is valid three clocks after /INTA falls; at 25 MHz or faster
//     that is inside the 8259A-2's 120 ns TRLDV.
// CAS2..0 in go through the same flops as /INTA, so a slave compares the
// CAS the master put up before the pulse fell (TCVIAL, p. 2-134).
//
// SP/EN: an input (1 = master) unless ICW4 programmed buffered mode; then
// an output, low "whenever the 8259A's data bus outputs are enabled"
// (p. 2-133).
//
// `rst` is not a pin (the part has none): power-on.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8259a_bus (
    input  var logic       clk,
    input  var logic       rst,

    input  var logic       cs_n,       // pin 1
    input  var logic       wr_n,       // pin 2
    input  var logic       rd_n,       // pin 3
    input  var logic       a0,         // pin 27
    input  var logic [7:0] d_in,       // pins 4..11
    output var logic [7:0] d_out,
    output var logic       d_oe,
    input  var logic       inta_n,     // pin 26

    input  var logic [7:0] ir,         // pins 18..25
    output var logic       intr,       // pin 17

    input  var logic [2:0] cas_in,     // pins 12, 13, 15
    output var logic [2:0] cas_out,
    output var logic       cas_oe,

    input  var logic       sp_en_in,   // pin 16
    output var logic       sp_en_out,
    output var logic       sp_en_oe
);
    // {cs_n, rd_n, wr_n, inta_n, a0, d}: 1+1+1+1+1+8 = 13 bits; CAS
    // through the same two flops
    logic [12:0] m1, m2, prev;
    logic [2:0]  c1, c2;
    always_ff @(posedge clk) begin
        m1   <= {cs_n, rd_n, wr_n, inta_n, a0, d_in};
        m2   <= m1;
        prev <= m2;
        c1   <= cas_in;
        c2   <= c1;
    end
    wire rd_fall   = !m2[12] && prev[11] && !m2[11];
    wire wr_end    = !prev[12] && !prev[10] && m2[10];
    wire inta_fall = prev[9] && !m2[9];

    logic [7:0] core_dout;
    logic       core_oe;
    logic       en_unused;   // the core's EN is for its strobe clock; the pin's is below

    i8259a core (
        .clk, .rst,
        .cs(rd_fall || wr_end),
        // a write's own A0, sampled while /WR was low; a read's on its
        // clock; the live pin otherwise, for the read mux
        .a0(wr_end ? prev[8] : rd_fall ? m2[8] : a0),
        .rd(rd_fall), .wr(wr_end),
        .din(prev[7:0]),
        .dout(core_dout), .dout_oe(core_oe),
        .inta(inta_fall),
        .ir, .intr,
        .cas_in(c2), .cas_out, .cas_oe,
        .sp_in(sp_en_in), .en_out(en_unused), .en_oe(sp_en_oe)
    );

    // the byte of a read or an INTA pulse, held for the rest of the strobe
    logic [7:0] rd_byte, ia_byte;
    logic       rd_held, ia_drv;
    always_ff @(posedge clk) begin
        if (rst) begin
            rd_held <= 1'b0;
            ia_drv  <= 1'b0;
            rd_byte <= '0;
            ia_byte <= '0;
        end else begin
            if (rd_fall) begin
                rd_byte <= core_dout;
                rd_held <= 1'b1;
            end else if (m2[12] || m2[11]) begin
                rd_held <= 1'b0;
            end
            if (inta_fall) begin
                ia_byte <= core_dout;
                ia_drv  <= core_oe;
            end else if (m2[9]) begin
                ia_drv <= 1'b0;
            end
        end
    end

    wire rd_now = !cs_n && !rd_n;
    assign d_oe      = rd_now || (ia_drv && !inta_n);
    assign d_out     = (ia_drv && !inta_n) ? ia_byte : rd_held ? rd_byte : core_dout;
    assign sp_en_out = !d_oe;
endmodule

`default_nettype wire
