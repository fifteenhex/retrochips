// z85c30_bus.sv - the Z85C30 core behind its real bus protocol.
//
// The SCC's bus is asynchronous to its PCLK (Am85C30 Technical Manual,
// 1992, section 2.3, "System Timings", p. 2-5):
//
// * A//B and D//C are set up before the falling edge of /RD or /WR; the
//   COINCIDENCE of /CE with /RD (or with /WR) latches them and starts
//   the internal operation. /RD and /WR are ignored until /CE is low.
// * The bus drivers are on while /CE and /RD are both low (2.3.1).
// * /INTACK is latched by the rising edge of PCLK. While it is latched
//   low, A//B, D//C and /WR are ignored, and the falling edge of /RD is
//   the acknowledge: the vector is put on D7..D0 (2.3.3). /CE plays no
//   part in that cycle.
// * The coincidence of /RD and /WR is a hardware reset (pin description
//   of /WR, p. 1-8). The part has no reset pin.
//
// This wrapper runs the core on a fast clock. Every bus pin goes through
// the same two synchronising flops, so they stay aligned. A read is one
// core access on the clock on which the synchronised /CE-and-/RD (or
// acknowledge) becomes true; its value is HELD for the rest of the
// strobe, because the access has side effects (a receive FIFO pop, the
// pointer returning to zero) that change what the core would read next.
// A write is one core access on the clock on which /CE-and-/WR ENDS,
// with A//B and D//C as they were latched at its start (section 2.3.2)
// and D7..D0 as they were on the clock before the end, so a host that has the
// data valid by the rising edge of /WR -- the NMOS part's requirement,
// which the manual says the CMOS part relaxes -- is always right.
//
// PCLK and the two /RTxC pins are pins too: their synchronised rising
// edges are the core's `pclk_en` and `rtxc_en`. The core clock must be
// several times the fastest of them. `por` is not a package pin; it is
// the FPGA's own reset, ORed with the /RD-and-/WR reset.
//
// The recovery time between two SCC accesses (3 or 3.5 PCLKs on the
// Am85C30, p. 2-5) is the host's obligation and is not checked here.
//
// The core's byte-level host side is not a package pin: rx_char_valid
// is tied off and tx_char is left unread.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module z85c30_bus (
    input  var logic       clk,
    input  var logic       por,        // FPGA reset, active high; not a pin

    // processor bus, as levels on the pins
    input  var logic       ce_n,
    input  var logic       rd_n,
    input  var logic       wr_n,
    input  var logic       ab,         // A//B: 1 = channel A
    input  var logic       dc,         // D//C: 1 = data
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    input  var logic       intack_n,
    input  var logic       iei,
    output var logic       ieo,
    output var logic       int_pull,   // 1 = pulling /INT low

    input  var logic       pclk,
    // serial pins, [1] = channel A, [0] = channel B
    input  var logic [1:0] rtxc,
    input  var logic [1:0] rxd,
    output var logic [1:0] txd,
    output var logic [1:0] rts_n,
    input  var logic [1:0] cts_n,
    output var logic [1:0] dtr_req_n,
    input  var logic [1:0] dcd_n,
    input  var logic [1:0] trxc_in,
    output var logic [1:0] trxc_out,
    output var logic [1:0] trxc_oe,
    input  var logic [1:0] sync_n_in,
    output var logic [1:0] sync_n_out,
    output var logic [1:0] sync_n_oe,
    output var logic [1:0] wreq_n_out,
    output var logic [1:0] wreq_oe
);
    // {pclk, rtxc[1:0], ce_n, rd_n, wr_n, ab, dc, d}: 3+3+2+8 = 16 bits
    logic [15:0] m1, m2;
    logic [15:13] prev;     // the clock before: PCLK, /RTxC
    logic [7:0]   prev_d;   // and D7..D0

    always_ff @(posedge clk) begin
        m1   <= {pclk, rtxc, ce_n, rd_n, wr_n, ab, dc, d_in};
        m2   <= m1;
        prev   <= m2[15:13];
        prev_d <= m2[7:0];
    end

    wire       pclk_s  = m2[15];
    wire       ce_s    = !m2[12];
    wire       rd_s    = !m2[11];
    wire       wr_s    = !m2[10];
    wire       pclk_en = pclk_s && !prev[15];
    wire [1:0] rtxc_en = m2[14:13] & ~prev[14:13];

    // /INTACK latched on PCLK's rising edge
    logic intack_l;
    always_ff @(posedge clk) begin
        if (por)          intack_l <= 1'b1;
        else if (pclk_en) intack_l <= intack_n;
    end

    // the reset: /RD and /WR together
    wire hw_rst = por || (rd_s && wr_s);

    // Each strobe's condition is decided once, here, and its previous
    // value is a flop of that decision.
    wire rd_now   = rd_s && (ce_s || !intack_l);
    wire wr_now   = wr_s && ce_s && intack_l;
    logic rd_prev, wr_prev;
    always_ff @(posedge clk) begin
        rd_prev <= rd_now;
        wr_prev <= wr_now;
    end
    wire rd_start = rd_now && !rd_prev && !wr_s;
    wire wr_end   = !wr_now && wr_prev && !rd_s;
    wire wr_start = wr_now && !wr_prev;

    // A//B and D//C as they were at the coincidence of /CE and /WR
    logic [1:0] wr_sel;
    always_ff @(posedge clk) if (wr_start) wr_sel <= m2[9:8];

    logic [7:0] core_dout, held;
    logic       core_oe, held_oe;

    z85c30 core (
        .clk, .rst(hw_rst), .pclk_en, .rtxc_en,
        .cs(rd_start || wr_end), .rw(rd_start),
        .ab(rd_start ? m2[9] : wr_sel[1]), .dc(rd_start ? m2[8] : wr_sel[0]),
        .din(prev_d), .dout(core_dout), .dout_oe(core_oe),
        .intack_n(rd_start ? intack_l : 1'b1), .iei, .ieo, .int_pull,
        .rxd, .txd, .rts_n, .cts_n, .dtr_req_n, .dcd_n,
        .trxc_in, .trxc_out, .trxc_oe, .sync_n_in, .sync_n_out, .sync_n_oe,
        .wreq_n_out, .wreq_oe,
        .tx_char_valid(), .tx_char(),
        .rx_char_valid(2'b00), .rx_char('0), .rx_char_ready()
    );

    always_ff @(posedge clk) begin
        if (hw_rst) begin
            held    <= 8'h00;
            held_oe <= 1'b0;
        end else if (rd_start) begin
            held    <= core_dout;
            held_oe <= core_oe;
        end else if (!rd_now) begin
            held_oe <= 1'b0;
        end
    end

    // Driven while the strobe is low on the PINS as well as after the
    // synchronisers, so the drivers turn off as /RD rises rather than two
    // core clocks later.
    wire rd_pin = !rd_n && (!ce_n || !intack_l);
    assign d_out = held;
    assign d_oe  = held_oe && rd_now && rd_pin;
endmodule

`default_nettype wire
