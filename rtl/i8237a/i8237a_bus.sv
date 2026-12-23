// i8237a_bus.sv - the 8237A core behind its real pins and bus cycle.
//
// The 8237A's pins (p. 2-88 Figure 2, pp. 2-89, 2-90 Table 1):
//
//   * in the Idle cycle the processor reads a register while /CS and
//     /IOR are low and writes one with /CS and /IOW, A3..A0 choosing it,
//     D7..D0 carrying the byte (pp. 2-91, 2-94; Figures 9, 10);
//   * in an Active cycle the chip drives A7..A0, puts A15..A8 on D7..D0
//     in S1 for an external latch that ADSTB's falling edge loads and
//     AEN enables onto the address bus (p. 2-92), and drives /MEMR,
//     /MEMW, /IOR and /IOW. The data of a fly-by transfer goes between
//     memory and the device directly and never enters the chip (p. 2-90);
//     a memory-to-memory transfer takes the byte IN on D7..D0 at the end
//     of /MEMR and drives it OUT for /MEMW (Figure 12).
//
// This wrapper runs the core on a fast clock. `clk_en` is one CLK of the
// part, which the board makes from it. Every input pin goes through the
// same two synchronising flops, so they stay aligned:
//
//   * a register READ is performed on the clock its strobe is first seen
//     and the value is held on D7..D0 for the rest of the strobe, so a
//     read's side effects (the flip-flop, the status TC bits) happen once;
//   * a register WRITE is performed as its strobe ends, with the address
//     and data as they stood on the last clock of it (Figure 9 times the
//     set-up and hold to the trailing edge of /IOW);
//   * neither is taken while HLDA is high or the chip has the bus: then
//     /IOR and /IOW are the chip's own outputs (p. 2-89).
//
// The core's memory port is answered here, because on real pins the
// memory is the system's and its timing is READY: a request is done at
// the end of the state that samples READY, when READY is high, and a
// memory-to-memory read takes D7..D0 then (Figure 12: TIDS, data set up
// to the rising /MEMR).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8237a_bus (
    input  var logic       clk,
    input  var logic       clk_en,     // the chip's CLK
    input  var logic       reset,      // RESET pin, active high

    input  var logic       cs_n,
    input  var logic       ior_n_in,
    input  var logic       iow_n_in,
    output var logic       ior_n_out,
    output var logic       iow_n_out,
    output var logic       memr_n,
    output var logic       memw_n,
    output var logic       ctl_oe,     // the four strobes driven
    input  var logic [3:0] a_in,       // A3..A0 in the Idle cycle
    output var logic [7:0] a_out,      // A7..A0 in an Active cycle
    output var logic       a_oe,
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,

    input  var logic [3:0] dreq,
    output var logic [3:0] dack,
    output var logic       hrq,
    input  var logic       hlda,
    input  var logic       ready,
    output var logic       aen,
    output var logic       adstb,
    input  var logic       eop_n,      // the /EOP line
    output var logic       eop_pull    // 1 = pulling /EOP low
);
    // {cs, ior, iow, a, d, dreq, hlda, ready, eop} asserted = 1
    localparam int W = 3 + 4 + 8 + 4 + 3;
    logic [W-1:0] m1, m2;
    logic         rst_s1, rst_s2;

    always_ff @(posedge clk) begin
        m1     <= {!cs_n, !ior_n_in, !iow_n_in, a_in, d_in, dreq, hlda, ready, !eop_n};
        m2     <= m1;
        rst_s1 <= reset;
        rst_s2 <= rst_s1;
    end

    wire       s_cs    = m2[21];
    wire       s_ior   = m2[20];
    wire       s_iow   = m2[19];
    wire [3:0] s_a     = m2[18:15];
    wire [7:0] s_d     = m2[14:7];
    wire [3:0] s_dreq  = m2[6:3];
    wire       s_hlda  = m2[2];
    wire       s_ready = m2[1];
    wire       s_eop   = m2[0];

    // the core's own strobes are on the same pins: not a processor cycle
    logic c_aen;
    wire  cpu   = !s_hlda && !c_aen;
    wire  c_rd  = cpu && s_cs && s_ior;
    wire  c_wr  = cpu && s_cs && s_iow;

    logic       c_rd_q, c_wr_q;
    logic [3:0] wa;
    logic [7:0] wd;
    always_ff @(posedge clk) begin
        c_rd_q <= c_rd;
        c_wr_q <= c_wr;
        if (c_wr) begin
            wa <= s_a;
            wd <= s_d;
        end
    end

    wire c_rd_go = c_rd && !c_rd_q;    // the read strobe's first clock
    wire c_wr_go = c_wr_q && !c_wr;    // the clock after a write strobe

    logic [7:0] core_dout, hold, adb_out, a_lo;
    logic       core_oe, hold_oe, adb_oe;
    logic       memr, memw, ior_o, iow_o, rdy_smp, mem_req;
    logic [3:0] dack_on;

    i8237a core (
        .clk, .rst(rst_s2), .clk_en,
        .cs(c_rd_go || c_wr_go), .rd(c_rd_go), .wr(c_wr_go),
        .a(c_rd_go ? s_a : wa), .din(wd), .dout(core_dout), .dout_oe(core_oe),
        .dreq(s_dreq), .dack, .dack_on, .hrq, .hlda(s_hlda), .ready(s_ready),
        .eop_in(s_eop), .eop_pull,
        .mem_req, .mem_wr(), .mem_fly(), .mem_addr(), .mem_ch(), .mem_wdata(),
        .mem_rdata(s_d), .mem_done(mem_req && clk_en && rdy_smp && s_ready),
        .mem_err(1'b0),
        .dev_din(8'h00), .dev_dout(), .dev_rd_stb(), .dev_wr_stb(), .dev_tc(),
        .aen(c_aen), .adstb, .a_lo, .adb_oe, .adb_out,
        .memr, .memw, .ior_out(ior_o), .iow_out(iow_o), .rdy_smp, .st_out()
    );

    always_ff @(posedge clk)
        if (c_rd_go) begin
            hold    <= core_dout;
            hold_oe <= core_oe;
        end

    // D7..D0: the held register during a processor read (the raw pins
    // ANDed in so it lets go as the strobe ends), else what the chip
    // drives in an Active cycle
    wire c_drive = c_rd_q && c_rd && hold_oe && !cs_n && !ior_n_in;
    assign d_out = c_drive ? hold : adb_out;
    assign d_oe  = c_drive || adb_oe;

    assign aen       = c_aen;
    assign a_out     = a_lo;
    assign a_oe      = c_aen;
    assign ctl_oe    = c_aen;
    assign memr_n    = !memr;
    assign memw_n    = !memw;
    assign ior_n_out = !ior_o;
    assign iow_n_out = !iow_o;

    logic unused;
    assign unused = ^dack_on;
endmodule

`default_nettype wire
