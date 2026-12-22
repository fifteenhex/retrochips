// ym2149_bus.sv - the YM2149 core behind its BDIR/BC2/BC1 bus and CLOCK.
//
// The bus (YM pp. 3-4, Tables 1 and 2; GI p. 5-19):
//
//   BDIR BC2 BC1   mode
//    0    0   0    inactive
//    0    0   1    address
//    0    1   0    inactive
//    0    1   1    read
//    1    0   0    address
//    1    0   1    inactive
//    1    1   0    write
//    1    1   1    address
//
// "Address mode: DA7..DA0 set to input mode, and address is fetched";
// "Write mode: ... data is written to register currently being
// addressed"; "Read mode: DA7..DA0 set to output mode". The timing (YM
// p. 10, Figs. 7-9): an address has a set-up of tAS = 300 ns and a hold of
// tAH = 80 ns against the END of the address mode, write data a set-up of
// 0 and a hold of tDH = 80 ns against the end of the write mode, and the
// write mode lasts tDW = 300..10000 ns. So the address and the data are
// taken as their mode ENDS, with the values from while it was still on.
//
// SWITCHING. The three control lines may change up to tBD = 50 ns apart
// (YM Fig. 5, "Switching time of bus control is maximum of 50ns"), so a
// change between two modes can pass through a third: from inactive (000)
// to write (110) through address (100), for one. A mode counts here only
// once the decode has been the same for SETTLE core clocks, which must
// cover 50 ns (3 clocks at up to 60 MHz). How the real chip ignores the
// transient codes is not documented: UNVERIFIED.
//
// Every bus pin goes through the same two synchronising flops, so they
// stay aligned. The address and write data are snapshot on every clock
// on which the decode still equals the settled mode (and on the clock a
// mode settles), so at the change the snapshot holds what the pins
// carried before the lines began to move.
//
// CLOCK is synchronised by its own three flops and its rising edge is
// the core's `clk_en`, so the core clock must be faster than twice CLOCK
// (YM p. 10: CLOCK at most 4 MHz with /SEL low, 2 MHz with /SEL high).
// /RESET and /SEL are synchronised levels.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ym2149_bus #(
    parameter bit         AY     = 1'b0,
    parameter logic [3:0] UPPER  = 4'h0,
    parameter int         SETTLE = 3
) (
    input  var logic       clk,
    input  var logic       clock,    // CLOCK pin
    input  var logic       reset_n,  // /RESET pin
    input  var logic       sel_n,    // /SEL pin
    input  var logic       bdir,
    input  var logic       bc2,
    input  var logic       bc1,
    input  var logic       a8,
    input  var logic       a9_n,
    input  var logic [7:0] da_in,
    output var logic [7:0] da_out,
    output var logic       da_oe,

    input  var logic [7:0] ioa_in,
    output var logic [7:0] ioa_out,
    output var logic [7:0] ioa_oe,
    input  var logic [7:0] iob_in,
    output var logic [7:0] iob_out,
    output var logic [7:0] iob_oe,

    output var logic [4:0] lvl_a,
    output var logic [4:0] lvl_b,
    output var logic [4:0] lvl_c
);
    localparam logic [1:0] M_IDLE = 2'd0, M_ADDR = 2'd1, M_WRITE = 2'd2, M_READ = 2'd3;

    function automatic logic [1:0] decode(input logic d, input logic c2, input logic c1);
        case ({d, c2, c1})
            3'b001, 3'b100, 3'b111: decode = M_ADDR;
            3'b110:                 decode = M_WRITE;
            3'b011:                 decode = M_READ;
            default:                decode = M_IDLE;
        endcase
    endfunction

    // {bdir, bc2, bc1, a8, a9_n, da}: 3 + 2 + 8 = 13 bits
    logic [12:0] m1, m2;
    logic [2:0]  clk_s;
    logic [1:0]  res_s, sel_s;
    logic [15:0] io_s1, io_s2;
    always_ff @(posedge clk) begin
        m1    <= {bdir, bc2, bc1, a8, a9_n, da_in};
        m2    <= m1;
        clk_s <= {clk_s[1:0], clock};
        res_s <= {res_s[0], reset_n};
        sel_s <= {sel_s[0], sel_n};
        io_s1 <= {iob_in, ioa_in};
        io_s2 <= io_s1;
    end
    wire rst = !res_s[1];

    wire [1:0]  raw = decode(m2[12], m2[11], m2[10]);
    logic [1:0] mode;              // the settled mode
    logic [1:0] cand;
    logic [$clog2(SETTLE + 1) - 1:0] run;
    logic [9:0] snap;              // {a8, a9_n, da} while the mode held
    // the settled mode is about to change to `cand`
    wire leaving = !rst && (raw == cand) && (run == SETTLE[$bits(run) - 1:0] - 1'b1)
                   && (cand != mode);
    always_ff @(posedge clk) begin
        if (rst) begin
            mode <= M_IDLE; cand <= M_IDLE; run <= '0;
        end else begin
            if (raw != cand) begin
                cand <= raw; run <= '0;
            end else if (run != SETTLE[$bits(run) - 1:0] - 1'b1) begin
                run <= run + 1'b1;
            end else
                mode <= cand;
        end
        // also on the clock the new mode settles, so a mode that lasted
        // no longer than SETTLE still leaves its own values behind
        if (raw == mode || leaving) snap <= m2[9:0];
    end
    wire lat = leaving && (mode == M_ADDR);
    wire wr  = leaving && (mode == M_WRITE);

    logic [7:0] core_dout;
    logic       core_oe;
    ym2149 #(.AY(AY), .UPPER(UPPER)) core (
        .clk, .rst, .clk_en(clk_s[1] && !clk_s[2]), .sel_n(sel_s[1]),
        .lat, .wr, .rd(mode == M_READ),
        .a8(snap[9]), .a9_n(snap[8]), .din(snap[7:0]),
        .dout(core_dout), .dout_oe(core_oe),
        .ioa_in(io_s2[7:0]), .ioa_out, .ioa_oe,
        .iob_in(io_s2[15:8]), .iob_out, .iob_oe,
        .lvl_a, .lvl_b, .lvl_c
    );

    // Driven in the settled read mode AND while the pins still say read,
    // so the drivers let go as the lines move, not SETTLE clocks later.
    assign da_out = core_dout;
    assign da_oe  = core_oe && (decode(bdir, bc2, bc1) == M_READ);
endmodule

`default_nettype wire
