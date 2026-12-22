// rc_sync.sv - bring an asynchronous pin into the core clock domain and
// sample it at the rate the original part sampled it.
//
// Two free-running flops resolve metastability. A third flop updates
// only on `tick` (the original chip's own sampling clock: PHI2 for a
// 6522), so `rise` and `fall` compare two samples one tick apart. A pin
// that bounces between ticks therefore produces at most one edge per
// tick, as the real part would see, however fast the core clock is.
//
// The tick flop follows the pin while `rst` is high instead of being
// forced to a constant: a reset value the pin does not have would show
// up as an edge on the first tick after reset.
//
// `rise`/`fall` are combinational and true only during a `tick` cycle,
// so a consumer that acts on `tick` sees them on the same clock.
//
// `now` is the level after the two metastability flops only, not held
// to the tick: what a part that reads a pin combinationally during its
// bus cycle (a 6522 reading IRA/IRB) sees. With the core clock many
// times the part's own clock, the two flops cost nothing measurable.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module rc_sync (
    input  var logic clk,
    input  var logic rst,
    input  var logic tick,
    input  var logic pin,
    output var logic level,
    output var logic now,
    output var logic rise,
    output var logic fall
);
    logic s1, s2, held;

    always_ff @(posedge clk) begin
        s1 <= pin;
        s2 <= s1;
        if (rst || tick)
            held <= s2;
    end

    assign level = held;
    assign now   = s2;
    assign rise  = !rst && tick && !held &&  s2;
    assign fall  = !rst && tick &&  held && !s2;
endmodule

`default_nettype wire
