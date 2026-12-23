// scn2681_clksel.sv - one of the SCN2681's four clock selectors (receiver
// and transmitter of each channel), with the baud rate generator taps it
// can choose from.
//
// Source: the SCN2681 data sheet, Signetics 1986 Microprocessor data
// manual pp. 2-189..2-207 (doc/scn2681.md has every fact with its page).
//
// CSRx[7:4] / CSRx[3:0] (p. 2-198) select one of thirteen BRG rates in
// the set ACR[7] picks, the counter/timer ("Timer"), or an input pin as a
// 16X or a 1X clock. The BRG outputs are "at 16X the actual baud rate"
// (p. 2-193) and Table 3 (p. 2-201) gives the 16X clock each one really
// is from a 3.6864 MHz X1: every one of them is X1 divided by an integer
// (50 baud: 800 Hz = X1 / 4608; 110: 1.759 kHz = X1 / 2096; 1050: 16.756
// kHz = X1 / 220; 2000: 32.056 kHz = X1 / 115 ...), so each selector
// divides X1 itself by the divisor of the rate it has chosen. How the
// part's own BRG shares its taps is not documented; see the doc's
// unverified list.
//
// `tick` is one clk per 16X (or, for 1X, per bit) clock edge the channel
// acts on; `lvl` is the clock as a level, for the OP2/OP3 clock outputs
// (BRG: high for the first half of the divisor; a pin: the pin; the
// timer: the C/T output).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681_clksel (
    input  var logic       clk,
    input  var logic       rst,
    input  var logic       x1_en,    // one clk per X1/CLK period
    input  var logic [3:0] code,     // CSRx[7:4] or CSRx[3:0]
    input  var logic       acr7,     // BRG set select
    input  var logic       ext_en,   // the selected pin's active edge
    input  var logic       ext_lvl,  // that pin's level
    input  var logic       ct_en,    // rising edge of the C/T output
    input  var logic       ct_lvl,   // the C/T output
    output var logic       tick,
    output var logic       is1x,
    output var logic       lvl
);
    // Divisors of X1 for the 16X clock (Table 3 / CSR table, p. 2-198,
    // p. 2-201). Set 1 is ACR[7] = 0, set 2 is ACR[7] = 1.
    logic [12:0] div;
    always_comb begin
        unique case ({acr7, code})
            5'b0_0000: div = 13'd4608;   //  50
            5'b1_0000: div = 13'd3072;   //  75
            5'b0_0001, 5'b1_0001: div = 13'd2096;   // 110
            5'b0_0010, 5'b1_0010: div = 13'd1712;   // 134.5
            5'b0_0011: div = 13'd1152;   // 200
            5'b1_0011: div = 13'd1536;   // 150
            5'b0_0100, 5'b1_0100: div = 13'd768;    // 300
            5'b0_0101, 5'b1_0101: div = 13'd384;    // 600
            5'b0_0110, 5'b1_0110: div = 13'd192;    // 1200
            5'b0_0111: div = 13'd220;    // 1050
            5'b1_0111: div = 13'd115;    // 2000
            5'b0_1000, 5'b1_1000: div = 13'd96;     // 2400
            5'b0_1001, 5'b1_1001: div = 13'd48;     // 4800
            5'b0_1010: div = 13'd32;     // 7200
            5'b1_1010: div = 13'd128;    // 1800
            5'b0_1011, 5'b1_1011: div = 13'd24;     // 9600
            5'b0_1100: div = 13'd6;      // 38.4K
            5'b1_1100: div = 13'd12;     // 19.2K
            default:   div = 13'd0;      // 1101..1111: not the BRG
        endcase
    end

    wire brg = code < 4'd13;

    logic [12:0] cnt;
    wire         wrap = cnt >= div - 13'd1;
    always_ff @(posedge clk) begin
        if (rst)
            cnt <= 13'd0;
        else if (x1_en && brg)
            cnt <= wrap ? 13'd0 : cnt + 13'd1;
    end

    always_comb begin
        if (brg) begin
            tick = x1_en && wrap;
            is1x = 1'b0;
            lvl  = cnt < {1'b0, div[12:1]};
        end else if (code == 4'b1101) begin
            tick = ct_en;
            is1x = 1'b0;
            lvl  = ct_lvl;
        end else begin
            tick = ext_en;
            is1x = code[0];
            lvl  = ext_lvl;
        end
    end
endmodule

`default_nettype wire
