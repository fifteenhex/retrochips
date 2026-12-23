// omti8621_bus.sv - the OMTI 8621 core behind the AT bus I/O cycle.
//
// What the reference gives (OMTI 8000 Series AT Reference, 3001241 rev
// D): the four fixed-disk ports at a base address set by jumpers W5, W6
// and W22 (Table 2-1, p. 2-3: $1A0, $1A4, $1A8, $1AC with W22 out, $320
// to $32C with it in, W5 and W6 choosing the step of four); the I/O
// channel's signals (pp. 3-1..3-7): -IOR and -IOW, AEN high for a DMA
// cycle so no port answers, -SBHE with SA0 for the lanes (p. 3-6: low
// with SA0 low is a word), -I/O CS16 "derived from an address decode"
// (p. 3-7), -DACK, RESET DRV (p. 3-4).
//
// This wrapper runs the core on a fast clock. The strobes, the address
// and the data go through the same two synchronising flops, so they stay
// aligned:
//
//   * a READ (-IOR with the ports decoded, or -DACK with -IOR) is
//     performed on the first clock its strobe is seen, and the value is
//     held on SD15..0 for the rest of the strobe, so its side effect
//     (a data word taken, the status byte ending the command) happens
//     once however long the strobe is;
//   * a WRITE is performed on the clock after its strobe ends, with the
//     address and data as they stood on the strobe's last clock;
//   * -I/O CS16 is decoded from the raw address pins, not the synchronised
//     ones: the system board samples it before the strobe (p. 3-7).
//
// SD is driven only while the read strobe is active; the raw pins are
// ANDed in so the lanes turn off as the strobe ends.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module omti8621_bus #(
    parameter int unsigned SEL_TICKS   = 2,
    parameter int unsigned REQ_TICKS   = 1,
    parameter int unsigned RESET_TICKS = 100
) (
    input  var logic         clk,
    input  var logic         tick,
    input  var logic         reset_drv,   // RESET DRV, active high

    input  var logic [9:0]   sa,          // SA9..SA0
    input  var logic         aen,
    input  var logic         ior_n,
    input  var logic         iow_n,
    input  var logic         sbhe_n,
    input  var logic         dack_n,
    input  var logic [15:0]  sd_in,
    output var logic [15:0]  sd_out,
    output var logic [1:0]   sd_oe,       // [1] SD15..8, [0] SD7..0
    output var logic         iocs16_pull, // -I/O CS16, open collector
    output var logic         irq14,
    output var logic         drq,

    input  var logic         w5,          // jumpers installed = 1 (p. 2-3)
    input  var logic         w6,
    input  var logic         w22,
    input  var logic [7:0]   jumpers,     // the CONFIGURATION port's value

    output var logic         cmd_valid,
    output var logic [2:0]   cmd_id,
    output var logic [2:0]   cmd_lun,
    output var logic [127:0] cmd_cdb,
    output var logic [4:0]   cmd_len,
    input  var logic         cmd_ack,
    output var logic         rsp_ready,
    input  var logic         rsp_valid,
    input  var logic [1:0]   rsp_dir,
    input  var logic [31:0]  rsp_len,
    input  var logic [7:0]   rsp_status,
    input  var logic         di_valid,
    input  var logic [7:0]   di_byte,
    output var logic         di_ready,
    output var logic         do_valid,
    output var logic [7:0]   do_byte,
    input  var logic         do_ready,
    output var logic         busy,
    output var logic         bus_reset
);
    // the base: $1A0 or $320, plus four times {W6, W5}; SA9..SA2 of it
    wire [7:0] base = (w22 ? 8'hc8 : 8'h68) + {6'd0, w6, w5};
    wire       hit_raw = !aen && (sa[9:2] == base);

    // {hit, ior, iow, dack, sbhe, sa1..0, sd}: 1+1+1+1+1+2+16 = 23 bits
    logic [22:0] m1, m2;
    logic        rst_s1, rst_s2;
    always_ff @(posedge clk) begin
        m1     <= {hit_raw, !ior_n, !iow_n, !dack_n, !sbhe_n, sa[1:0], sd_in};
        m2     <= m1;
        rst_s1 <= reset_drv;
        rst_s2 <= rst_s1;
    end
    wire        s_hit  = m2[22];
    wire        s_ior  = m2[21];
    wire        s_iow  = m2[20];
    wire        s_dack = m2[19];
    wire        s_sbhe = m2[18];
    wire [1:0]  s_a    = m2[17:16];
    wire [15:0] s_d    = m2[15:0];

    wire c_rd = s_hit && s_ior && !s_dack;
    wire c_wr = s_hit && s_iow && !s_dack;
    wire d_rd = s_dack && s_ior;
    wire d_wr = s_dack && s_iow;

    logic        c_rd_q, c_wr_q, d_rd_q, d_wr_q, w_wide;
    logic [1:0]  wa;
    logic [15:0] wd, hold;
    logic [1:0]  hold_oe;
    always_ff @(posedge clk) begin
        c_rd_q <= c_rd;
        c_wr_q <= c_wr;
        d_rd_q <= d_rd;
        d_wr_q <= d_wr;
        if (c_wr || d_wr) begin
            wa <= s_a;
            wd <= s_d;
            w_wide <= s_sbhe && !s_a[0];
        end
    end

    wire rd_go = (c_rd && !c_rd_q) || (d_rd && !d_rd_q);   // first clock
    wire c_wr_go = c_wr_q && !c_wr;                        // after the strobe
    wire d_wr_go = d_wr_q && !d_wr;

    logic [15:0] core_dout;
    logic [1:0]  core_oe;

    omti8621 #(
        .SEL_TICKS(SEL_TICKS), .REQ_TICKS(REQ_TICKS), .RESET_TICKS(RESET_TICKS)
    ) core (
        .clk, .rst(rst_s2), .tick,
        .cs(rd_go ? c_rd : c_wr_go),
        .addr(rd_go ? s_a : wa),
        .rd(rd_go), .wr(c_wr_go || d_wr_go),
        .wide(rd_go ? (s_sbhe && !s_a[0]) : w_wide),
        .din(wd), .dout(core_dout), .dout_oe(core_oe),
        .iocs16(), .irq(irq14), .drq, .dack(rd_go ? d_rd : d_wr_go),
        .jumpers,
        .cmd_valid, .cmd_id, .cmd_lun, .cmd_cdb, .cmd_len, .cmd_ack,
        .rsp_ready, .rsp_valid, .rsp_dir, .rsp_len, .rsp_status,
        .di_valid, .di_byte, .di_ready, .do_valid, .do_byte, .do_ready,
        .busy, .bus_reset
    );

    always_ff @(posedge clk)
        if (rd_go) begin
            hold <= core_dout;
            hold_oe <= core_oe;
        end

    wire c_drive = c_rd_q && c_rd && hit_raw && !ior_n;
    wire d_drive = d_rd_q && d_rd && !dack_n && !ior_n;
    assign sd_out = hold;
    assign sd_oe  = (c_drive || d_drive) ? hold_oe : 2'b00;
    assign iocs16_pull = hit_raw && (sa[1:0] == 2'd0);
endmodule

`default_nettype wire
