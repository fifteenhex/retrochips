// esp53c96_pdma.sv - a held-access ("pseudo-DMA") window in front of the
// 53C96's DMA port.
//
// Some boards have no DMA controller for the chip: the processor reads
// or writes a window, and the board holds that access until DREQ lets a
// /DACK cycle through, running as many as the access needs. The Quadra
// 800's IOSB does this at $5001 0100 (MAME calls it "Turbo SCSI"; see
// doc/esp53c96.md); this module is that window, so such a board wires
// the processor's access straight to it.
//
// A held request: `preq` stays high with `prw`, `psiz` (68040 SIZ: 00
// long, 01 byte, 10 word, 11 line, taken as a long) and, for a write,
// `pdin`, until `pack` (done) or `perr` (bus error). The access moves as
// 16-bit halves, a byte access as one byte, each when DREQ allows. Data
// is left justified, the first SCSI byte in the most significant lane:
// a byte on D31..24, a word on D31..16, a longword on D31..0.
//
// When the chip has stopped -- its interrupt is asserted and there is
// no DREQ, so no more data will come -- the access ends with `perr`.
// `PDMA_TIMEOUT` (in `clk_en` periods, 0 = none) adds a plain time-out;
// the IOSB's own figure is not documented, so it is off by default.
//
// It sits between the processor and the chip's DMA port (esp53c96.sv):
// its `dack*` outputs go to the chip's inputs and the chip's `dack_dout`,
// `dack_ready`, `dack_ok`, `irq` and `drq` come back. esp_scsi_bus.sv
// shows the wiring.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c96_pdma #(
    parameter int unsigned PDMA_TIMEOUT = 0
) (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,     // the 53C96 CLK

    // the window
    input  var logic        preq,
    input  var logic        prw,        // 1 = read (SCSI to memory)
    input  var logic [1:0]  psiz,
    input  var logic [31:0] pdin,
    output var logic [31:0] pdout,      // valid on the `pack` clock and held after
    output var logic        pack,       // one clock: the access is complete
    output var logic        perr,       // one clock: end the access with a bus error

    // to and from the chip
    output var logic        dack,
    output var logic        dack_rw,
    output var logic [1:0]  dack_n,
    output var logic [15:0] dack_din,
    input  var logic [15:0] dack_dout,
    input  var logic        dack_ready,
    input  var logic        dack_ok,
    input  var logic        irq,
    input  var logic        drq
);
    logic        p_done, p_half;
    logic [23:0] p_tmo;

    wire [1:0] p_n    = (psiz == 2'b01) ? 2'd1 : 2'd2;
    wire       p_last = (psiz != 2'b00 && psiz != 2'b11) || p_half;
    wire       take   = preq && !p_done && dack_ok;

    assign dack     = take;
    assign dack_rw  = prw;
    assign dack_n   = p_n;
    assign dack_din = p_half ? pdin[15:0] : pdin[31:16];

    always_ff @(posedge clk) begin
        if (rst) begin
            p_done <= 1'b0; p_half <= 1'b0; pack <= 1'b0; perr <= 1'b0;
            pdout <= 32'hFFFF_FFFF; p_tmo <= 24'd0;
        end else begin
            pack <= 1'b0;
            perr <= 1'b0;
            if (!preq) begin
                p_done <= 1'b0;
                p_half <= 1'b0;
                p_tmo  <= 24'd0;
            end else if (!p_done) begin
                if (take) begin
                    p_tmo <= 24'd0;
                    if (prw) begin
                        if (p_n == 2'd1)
                            pdout[31:24] <= dack_dout[15:8];
                        else if (!p_half)
                            pdout[31:16] <= dack_dout;
                        else
                            pdout[15:0] <= dack_dout;
                    end
                    if (p_last) begin
                        p_done <= 1'b1;
                        p_half <= 1'b0;
                        pack   <= 1'b1;
                    end else
                        p_half <= 1'b1;
                end else if (!dack_ready) begin
                    if (clk_en)
                        p_tmo <= p_tmo + 24'd1;
                    // the chip has stopped and nothing more will come
                    if ((irq && !drq) ||
                        (PDMA_TIMEOUT != 0 && p_tmo >= 24'(PDMA_TIMEOUT))) begin
                        perr   <= 1'b1;
                        p_done <= 1'b1;
                        p_half <= 1'b0;
                    end
                end
            end
        end
    end
endmodule

`default_nettype wire
