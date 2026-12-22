// am7990_pins.sv - pad layer for the 48-pin DIP Am7990 LANCE.
//
// Pin numbers from the Am79C90 data sheet's connection diagram (the
// C-LANCE, "pin-for-pin compatible" with the Am7990), EXTRACTED with
// tools/dip_supplies.py over tools/dip_ocr.py, not typed: all 48 pins
// found, each once, VSS twice. The Am7990 sheet's own drawing (a scan
// with no text) was rendered and agrees pin for pin; its overbars are
// the active-low names here. doc/am7990.md has the table.
//
// Drive types, from the Technical Manual's pin descriptions (1.7):
//   DAL15..0        I/O three-state (driven as master and as slave)
//   A23..16         output three-state, master only
//   READ, /DAS      I/O three-state: outputs as master, inputs as slave
//   ALE//AS, /DALI, /DALO, /BM0/BYTE   output three-state, master only
//   /BM1//BUSAKO    three-state /BM1 (BCON=0); /BUSAKO an output (BCON=1)
//   /HOLD//BUSRQ    open drain (the Am79C90 adds: with input sense)
//   /READY          I/O open drain: input as master, output as slave
//   /INTR           open drain
//   /CS, ADR, /HLDA, /RESET, TCLK, RCLK, RX, RENA, CLSN   inputs
//   TX, TENA        outputs
// The board supplies the pull-ups ("a 3.3K pull-up resistor should be
// used at the RESET pin"; /READY, /HOLD and /INTR are open drain).
//
// No logic here: am7990_bus decides every enable. `clk` is the FPGA
// clock, not a pin; SEED is the backoff generator's start value.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module am7990_pins #(
    parameter logic [15:0] SEED = 16'hACE1
) (
    input  var logic clk,
    // pin  1 VSS, pin 24 VSS, pin 48 VCC: supplies
    inout  tri [7:0] DAL_LO,     // pins 9..2: DAL0 = pin 9, DAL7 = pin 2
    inout  tri       READ,       // pin 10
    output tri       INTR_n,     // pin 11, open drain
    output tri       DALI_n,     // pin 12
    output tri       DALO_n,     // pin 13
    inout  tri       DAS_n,      // pin 14
    output tri       BM0_BYTE,   // pin 15: /BM0 (BCON=0) or BYTE (BCON=1)
    output tri       BM1_BUSAKO, // pin 16: /BM1 (BCON=0) or /BUSAKO (BCON=1)
    inout  tri       HOLD_n,     // pin 17: /HOLD or /BUSRQ, open drain
    output tri       ALE_AS,     // pin 18: ALE (ACON=0) or /AS (ACON=1)
    input  var logic HLDA_n,     // pin 19
    input  var logic CS_n,       // pin 20
    input  var logic ADR,        // pin 21
    inout  tri       READY_n,    // pin 22, open drain
    input  var logic RESET_n,    // pin 23
    input  var logic TCLK,       // pin 25
    output var logic TENA,       // pin 26
    input  var logic RCLK,       // pin 27
    input  var logic CLSN,       // pin 28
    output var logic TX,         // pin 29
    input  var logic RENA,       // pin 30
    input  var logic RX,         // pin 31
    output tri [7:0] A,          // pins 39..32: A16 = pin 39, A23 = pin 32
    inout  tri [7:0] DAL_HI      // pins 47..40: DAL8 = pin 47, DAL15 = pin 40
);
    logic [15:0] dal_out;
    logic [7:0]  a_out;
    logic        dal_oe, a_oe, read_out, read_oe, das_out, das_oe, ale_out, ale_oe;
    logic        dali_out, dalo_out, dalx_oe, p15_out, p15_oe, p16_out, p16_oe;
    logic        hold_pull, ready_pull, intr_pull, tx_o, tena_o;

    am7990_bus u (
        .clk, .seed(SEED),
        .reset_n(RESET_n), .tclk(TCLK), .rclk(RCLK), .rx(RX), .rena(RENA), .clsn(CLSN),
        .tx(tx_o), .tena(tena_o),
        .cs_n(CS_n), .adr(ADR),
        .read_in(READ), .read_out, .read_oe,
        .das_n_in(DAS_n), .das_n_out(das_out), .das_n_oe(das_oe),
        .dal_in({DAL_HI, DAL_LO}), .dal_out, .dal_oe,
        .a_out, .a_oe, .ale_out, .ale_oe,
        .dali_n_out(dali_out), .dalo_n_out(dalo_out), .dalx_oe,
        .pin15_out(p15_out), .pin15_oe(p15_oe), .pin16_out(p16_out), .pin16_oe(p16_oe),
        .hold_n_in(HOLD_n), .hold_pull, .hlda_n(HLDA_n),
        .ready_n_in(READY_n), .ready_pull, .intr_pull
    );

    for (genvar i = 0; i < 8; i++) begin : g_pads
        assign DAL_LO[i] = dal_oe ? dal_out[i]     : 1'bz;
        assign DAL_HI[i] = dal_oe ? dal_out[i + 8] : 1'bz;
        assign A[i]      = a_oe   ? a_out[i]       : 1'bz;
    end
    assign READ       = read_oe ? read_out : 1'bz;
    assign DAS_n      = das_oe  ? das_out  : 1'bz;
    assign ALE_AS     = ale_oe  ? ale_out  : 1'bz;
    assign DALI_n     = dalx_oe ? dali_out : 1'bz;
    assign DALO_n     = dalx_oe ? dalo_out : 1'bz;
    assign BM0_BYTE   = p15_oe  ? p15_out  : 1'bz;
    assign BM1_BUSAKO = p16_oe  ? p16_out  : 1'bz;
    assign HOLD_n     = hold_pull  ? 1'b0 : 1'bz;
    assign READY_n    = ready_pull ? 1'b0 : 1'bz;
    assign INTR_n     = intr_pull  ? 1'b0 : 1'bz;
    assign TX         = tx_o;
    assign TENA       = tena_o;
endmodule

`default_nettype wire
