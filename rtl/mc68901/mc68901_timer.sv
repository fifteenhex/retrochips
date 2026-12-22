// mc68901_timer.sv - one of the MC68901's four timers.
//
// Sources: Motorola MC68901 data sheet ADI-984 (Jan 1984), section 5,
// pp. 5-1..5-6; the 1988 Technical Summary (M68000 Family Reference
// pp. 8-50..8-52) says the same. doc/mc68901.md has every fact.
//
// A prescaler and an 8-bit down counter (the "main counter"), both
// clocked by the timer clock XTAL, which arrives here as `xtal_en` (one
// `clk` per XTAL cycle).
//
//   mode 0000         stopped: no counting; "the contents of the main
//                     counter is not affected, although any residual
//                     count in the prescaler is lost" (Figure 5-3)
//   mode 0001..0111   delay: one count pulse every 4, 10, 16, 50, 64,
//                     100 or 200 XTAL cycles
//   mode 1000         event count: the prescaler is disabled and each
//                     active transition of the auxiliary input (TAI or
//                     TBI) is a count pulse (5.1.3)
//   mode 1001..1111   pulse width: as delay, but the prescaler and main
//                     counter run only while the auxiliary input is at its
//                     active level (5.1.2)
//
// A count pulse decrements the main counter; at 01 the next one reloads
// it from the data register and is a TIME OUT: the output toggles and the
// timer's interrupt channel sees an event (5.1.1). A counter loaded with
// 00 therefore times out every 256 count pulses.
//
// Writing the data register (5.2.1): "If the timer is stopped, data is
// loaded simultaneously into both the timer data register and the main
// counter. If the timer data register is written while the timer is
// enabled, the value is not loaded into the timer until the timer counts
// through 01." Timers C and D are delay-only: their mode's top bit is
// tied to zero by the instance.
//
// The prescaler of a pulse-width timer HOLDS while the input is
// inactive (UNVERIFIED: the data sheet says the timer is "stopped",
// which for a mode change loses the residue; for the gate it does not
// say).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc68901_timer (
    input  var logic       clk,
    input  var logic       por,      // power-on: everything defined
    input  var logic       rst,      // power-on or RESET pin
    input  var logic       xtal_en,  // one clk per XTAL cycle
    input  var logic [3:0] mode,     // TxCR bits 3..0
    input  var logic       aux_act,  // auxiliary input at its active level
    input  var logic       aux_edge, // an active transition (one clk, on xtal_en)
    input  var logic       wr_data,  // the data register is written (one clk)
    input  var logic [7:0] din,
    input  var logic       out_clr,  // force the output low (one clk)
    output var logic [7:0] count,    // the main counter
    output var logic       timeout,  // one clk
    output var logic       out
);
    logic [7:0] tdr;
    logic [7:0] psc;

    wire stopped = mode == 4'b0000;
    wire event_m = mode == 4'b1000;
    wire pw_m    = mode[3] && mode[2:0] != 3'b000;

    logic [7:0] div;
    always_comb begin
        case (mode[2:0])
            3'd1:    div = 8'd4;
            3'd2:    div = 8'd10;
            3'd3:    div = 8'd16;
            3'd4:    div = 8'd50;
            3'd5:    div = 8'd64;
            3'd6:    div = 8'd100;
            default: div = 8'd200;
        endcase
    end

    wire run_psc = xtal_en && !stopped && !event_m && (!pw_m || aux_act);
    wire psc_end = run_psc && psc >= div - 8'd1;
    wire pulse   = event_m ? aux_edge : psc_end;

    assign timeout = pulse && count == 8'd1;

    always_ff @(posedge clk) begin
        if (rst || stopped || event_m)
            psc <= 8'd0;
        else if (run_psc)
            psc <= psc_end ? 8'd0 : psc + 8'd1;
    end

    // The data register and main counter keep their contents across a
    // RESET (2.2.3); only `out` is forced low. Power-on zeroes them (the
    // real part's are undefined).
    always_ff @(posedge clk) begin
        if (por) begin
            tdr   <= 8'd0;
            count <= 8'd0;
        end else begin
        if (wr_data)
            tdr <= din;
        if (wr_data && stopped)
            count <= din;
        else if (pulse)
            count <= (count == 8'd1) ? tdr : count - 8'd1;
        end
    end

    always_ff @(posedge clk) begin
        if (rst || out_clr)
            out <= 1'b0;
        else if (timeout)
            out <= !out;
    end
endmodule

`default_nettype wire
