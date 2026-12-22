// i82596_fifo.sv - the 82596's transmit and receive FIFOs: first in,
// first out, one push and one pop per clock, flushable.
//
// Depths are the data sheet's ("128-Byte Receive FIFO, 64-Byte Transmit
// FIFO", 290219-006 p. 1). `head` is the oldest entry, valid whenever
// `empty` is low; `pop` drops it.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_fifo #(
    parameter int W = 9,
    parameter int DEPTH = 64          // a power of two
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         flush,
    input  var logic         push,
    input  var logic [W-1:0] din,
    input  var logic         pop,
    output var logic [W-1:0] head,
    output var logic         empty,
    output var logic [$clog2(DEPTH):0] count
);
    localparam int A = $clog2(DEPTH);
    logic [W-1:0] mem [DEPTH];
    logic [A-1:0] rp, wp;

    wire do_push = push && (count != (A+1)'(DEPTH));
    wire do_pop  = pop && !empty;

    always_ff @(posedge clk) begin
        if (rst || flush) begin
            rp <= '0; wp <= '0; count <= '0;
        end else begin
            if (do_push) begin
                mem[wp] <= din;
                wp <= wp + 1'b1;
            end
            if (do_pop)
                rp <= rp + 1'b1;
            count <= count + (A+1)'(do_push) - (A+1)'(do_pop);
        end
    end

    assign empty = (count == '0);
    assign head  = mem[rp];

endmodule

`default_nettype wire
