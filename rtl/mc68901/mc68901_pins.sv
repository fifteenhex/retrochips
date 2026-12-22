// mc68901_pins.sv - pad layer for the 48-pin DIP MC68901.
//
// Pin numbers from the PIN ASSIGNMENTS drawing, EXTRACTED with
// tools/dip_merge.py from two printings (data sheet ADI-984 p. 8-1 and
// the 1988 Technical Summary p. 8-66): 41 of the 48 from their text
// layers, seven (RS2, RS3, RS5, TC, SO, SI, I2) on neither and read from
// the renderings. The table and the command are in doc/mc68901.md and
// tools/pins/mc68901.sh.
//
// Pad drive types (data sheet 2.1 and Table 2-1; TS pp. 8-42..8-44):
//   D7..D0   three-state, driven on a read of this chip or while it passes
//            a vector
//   /DTACK   three-state ("active low, three-state output", TS): driven
//            low, then high for a moment as the cycle ends, then released
//   /IRQ     open drain ("active low, open-drain output", TS p. 8-42);
//            the board supplies the pull-up (Figure 7-1's test load)
//   I7..I0   each a "high-impedance input or a TTL-compatible output"
//            (2.1.5), "push-pull" when an output (4.2.3)
//   SO       three-state: high impedance with TSR H = L = 0 and after a
//            reset (Figure 6-4; TS p. 8-43)
//   /IEO, /RR, /TR, TAO, TBO, TCO, TDO: outputs
//   everything else: inputs
//
// This file has no logic: every decision is in mc68901_bus/mc68901.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc68901_pins (
    input  var logic   clk,       // core clock, not a package pin
    input  var logic   por,       // power-on reset, not a package pin
    input  var logic   RW,        // pin 1  (R/W)
    input  var logic [5:1] RS,    // pins 2..6 (RS1 = pin 2, RS5 = pin 6)
    input  var logic   TC,        // pin 7
    output tri         SO,        // pin 8, three-state
    input  var logic   SI,        // pin 9
    input  var logic   RC,        // pin 10
    // pin 11 VCC, pin 36 GND: supplies; pin 12 NC: not connected
    output var logic   TAO,       // pin 13
    output var logic   TBO,       // pin 14
    output var logic   TCO,       // pin 15
    output var logic   TDO,       // pin 16
    input  var logic   XTAL1,     // pin 17
    // pin 18 XTAL2: the crystal oscillator's other terminal; "XTAL1 can
    // be driven with a TTL-level clock while XTAL2 is not connected"
    // (2.1.6.1). Nothing digital.
    input  var logic   TAI,       // pin 19
    input  var logic   TBI,       // pin 20
    input  var logic   RESET_n,   // pin 21
    inout  tri   [7:0] I,         // pins 22..29 (I0 = pin 22, I7 = pin 29)
    output var logic   TR_n,      // pin 30
    output var logic   RR_n,      // pin 31
    output tri         IRQ_n,     // pin 32, open drain
    output var logic   IEO_n,     // pin 33
    input  var logic   IEI_n,     // pin 34
    input  var logic   CLK,       // pin 35
    inout  tri   [7:0] D,         // pins 37..44 (D0 = pin 37, D7 = pin 44)
    input  var logic   IACK_n,    // pin 45
    output tri         DTACK_n,   // pin 46, three-state
    input  var logic   DS_n,      // pin 47
    input  var logic   CS_n       // pin 48
);
    logic [7:0] d_out, gpip_out, gpip_oe;
    logic       d_oe, dtack_out, dtack_oe, irq_pull, so, so_oe;

    mc68901_bus u (
        .clk, .por, .clk_pin(CLK), .xtal1(XTAL1), .reset_n(RESET_n),
        .cs_n(CS_n), .ds_n(DS_n), .rw(RW), .rs(RS), .d_in(D),
        .d_out, .d_oe, .dtack_out, .dtack_oe,
        .iack_n(IACK_n), .iei_n(IEI_n), .ieo_n(IEO_n), .irq_pull,
        .gpip_in(I), .gpip_out, .gpip_oe,
        .tai(TAI), .tbi(TBI), .tao(TAO), .tbo(TBO), .tco(TCO), .tdo(TDO),
        .si(SI), .so, .so_oe, .rc(RC), .tc(TC), .rr_n(RR_n), .tr_n(TR_n)
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign D[i] = d_oe ? d_out[i] : 1'bz;
        assign I[i] = gpip_oe[i] ? gpip_out[i] : 1'bz;
    end
    assign DTACK_n = dtack_oe ? dtack_out : 1'bz;
    assign IRQ_n   = irq_pull ? 1'b0 : 1'bz;
    assign SO      = so_oe ? so : 1'bz;
endmodule

`default_nettype wire
