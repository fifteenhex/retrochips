// mc68901_bus.sv - the MC68901 core behind its real bus: /CS /DS R/W
// /DTACK, the /IACK cycle with IEI and IEO, and CLK and XTAL1 as clocks.
//
// The bus (data sheet ADI-984 section 2.2 and the timing of 7.7, Figures
// 7-4..7-7; TS pp. 8-42..8-45):
//
//   * a register cycle is /CS and /DS low; R/W says which way. The MFP
//     recognises /CS on a FALLING edge of CLK ("CS, IACK Valid to Falling
//     Clock Setup Time", no. 4; note 1: "If the setup time is not met, CS
//     will not be recognized until the next falling clock") and asserts
//     /DTACK after the NEXT falling edge (no. 5 "Clock Low to DTACK Low",
//     drawn one clock after the recognising edge in Figures 7-4, 7-5).
//     Read data are driven from recognition ("Data Valid from CS Low",
//     no. 11) until /CS or /DS rises; a write is latched "on the rising
//     edge" of /DS (2.1.3.2), taking the data that stood on the bus while
//     /DS was still low.
//   * when /CS or /DS rises, /DTACK is driven high and then released
//     (2.2.1.1: "The MFP will drive DTACK high and place it in the
//     high-impedance state"; nos. 6 and 7 give 60 and 100 ns): high at
//     once, released when the synchronised strobe ends the cycle, three
//     core clocks later.
//   * an interrupt acknowledge is /IACK and /DS low. The MFPs of a daisy
//     chain "prioritize interrupts in parallel" (3.2); an MFP whose IEI
//     is low resolves its vector on the THIRD falling CLK edge of the
//     cycle (Figure 7-6: "Data Valid from Clock Low", no. 16, and "IEO
//     Valid from Clock Low", no. 15, both on the third falling edge), and
//     asserts /DTACK on the rising edge after the FOURTH (no. 18, "DTACK
//     Low from Clock High"). With IEI high it waits: Figure 7-7 puts
//     /DTACK on the rising edge after the falling edge that sees IEI low
//     (point A, or B a clock later if no. 14's set-up is missed). An MFP
//     with nothing to acknowledge drives IEO low instead and leaves the
//     data bus and /DTACK alone (note 1 of Figures 7-6, 7-7).
//   * consecutive cycles: "If this setup time is met (for consecutive
//     cycles), the minimum hold-off time of one clock cycle will be
//     obtained" (note 2 to 7.7, no. 24): a cycle is recognised only after
//     a rising CLK edge since the last one ended.
//
// UNVERIFIED: the clock counts are read off the timing diagrams, which
// are drawings, not a specification of states; and a vector resolved
// before IEI went low (Figure 7-7) is presented when the falling edge
// that sees IEI low is reached, not asynchronously as no. 20 ("Data
// Valid from IEI Low") allows.
//
// Every bus pin goes through the same two synchronising flops, so they
// stay aligned; the core clock must be several times CLK (4 MHz at most)
// and XTAL1, whose rising edge is the timer clock enable. RESET is
// synchronised and held into the core as `res`.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc68901_bus (
    input  var logic       clk,
    input  var logic       por,       // power-on reset (not a pin)
    input  var logic       clk_pin,   // CLK
    input  var logic       xtal1,     // XTAL1: the timer clock
    input  var logic       reset_n,   // RESET

    input  var logic       cs_n,
    input  var logic       ds_n,
    input  var logic       rw,
    input  var logic [4:0] rs,        // RS5..RS1
    input  var logic [7:0] d_in,
    output var logic [7:0] d_out,
    output var logic       d_oe,
    output var logic       dtack_out,
    output var logic       dtack_oe,

    input  var logic       iack_n,
    input  var logic       iei_n,
    output var logic       ieo_n,
    output var logic       irq_pull,  // 1 = pulling /IRQ low (open drain)

    input  var logic [7:0] gpip_in,
    output var logic [7:0] gpip_out,
    output var logic [7:0] gpip_oe,
    input  var logic       tai,
    input  var logic       tbi,
    output var logic       tao,
    output var logic       tbo,
    output var logic       tco,
    output var logic       tdo,
    input  var logic       si,
    output var logic       so,
    output var logic       so_oe,
    input  var logic       rc,
    input  var logic       tc,
    output var logic       rr_n,
    output var logic       tr_n
);
    // {clk_pin, xtal1, cs_n, ds_n, rw, iack_n, iei_n, rs, d}: 7 + 5 + 8
    logic [19:0] m1, m2;
    logic [7:0]  d_p;          // the data bus one clock older
    logic        clk_p, xtal_p, ds_p;
    logic [1:0]  res_s;
    always_ff @(posedge clk) begin
        m1    <= {clk_pin, xtal1, cs_n, ds_n, rw, iack_n, iei_n, rs, d_in};
        m2    <= m1;
        d_p   <= m2[7:0];
        clk_p <= m2[19];
        xtal_p <= m2[18];
        ds_p  <= m2[16];
        res_s <= {res_s[0], !reset_n};
    end
    wire       clk_s = m2[19], xtal_s = m2[18], cs_s = m2[17], ds_s = m2[16];
    wire       rw_s  = m2[15], iack_s = m2[14], iei_s = m2[13];
    wire [4:0] rs_s  = m2[12:8];

    wire clkf    = clk_p && !clk_s;
    wire clkr    = !clk_p && clk_s;
    wire xtal_en = !xtal_p && xtal_s;
    wire ds_rise = !ds_p && ds_s;

    wire sel = !cs_s && !ds_s;                 // a register cycle
    wire ia  = !iack_s && !ds_s && cs_s;       // an interrupt acknowledge

    logic       active, iactive, holdoff, resolved, has, arm, dtk;
    logic [2:0] fcnt;
    logic [4:0] rs_lat;
    logic       rw_lat;
    logic [7:0] hold, vhold;

    logic [7:0] core_dout;
    logic [7:0] core_vec;
    logic       core_irq;

    wire [2:0] fnext   = (fcnt == 3'd7) ? fcnt : fcnt + 3'd1;
    wire       start   = clkf && sel && !holdoff && !active && !iactive;
    wire       istart  = clkf && ia && !holdoff && !active && !iactive;
    wire       acc     = active && !sel;
    wire       iend    = iactive && !ia;
    // the acknowledge: resolve on a falling edge, the third or later, that
    // sees IEI low
    wire       ifall   = iactive && clkf;
    wire       resolve = ifall && !resolved && fnext >= 3'd3 && !iei_s;
    wire       pass    = resolve && core_irq;

    always_ff @(posedge clk) begin
        if (por) begin
            active <= 1'b0; iactive <= 1'b0; holdoff <= 1'b0;
            resolved <= 1'b0; has <= 1'b0; arm <= 1'b0;
            dtk <= 1'b0; fcnt <= 3'd0;
            rs_lat <= 5'd0; rw_lat <= 1'b1; hold <= 8'd0; vhold <= 8'd0;
        end else begin
            if (clkr)
                holdoff <= 1'b0;
            if (start) begin
                active <= 1'b1;
                fcnt   <= 3'd1;
                rs_lat <= rs_s;
                rw_lat <= rw_s;
                hold   <= core_dout;
            end else if (active) begin
                if (acc) begin
                    active  <= 1'b0;
                    dtk     <= 1'b0;
                    holdoff <= 1'b1;
                end else if (clkf) begin
                    fcnt <= fnext;
                    if (fnext >= 3'd2)
                        dtk <= 1'b1;
                end
            end
            if (istart) begin
                iactive  <= 1'b1;
                fcnt     <= 3'd1;
                resolved <= 1'b0;
                has      <= 1'b0;
                arm      <= 1'b0;
            end else if (iactive) begin
                if (iend) begin
                    iactive  <= 1'b0;
                    resolved <= 1'b0;
                    has      <= 1'b0;
                    arm      <= 1'b0;
                    dtk      <= 1'b0;
                    holdoff  <= 1'b1;
                end else begin
                    if (clkf)
                        fcnt <= fnext;
                    if (resolve) begin
                        resolved <= 1'b1;
                        has      <= core_irq;
                        vhold    <= core_vec;
                    end
                    if (ifall && !iei_s && fnext >= 3'd4 &&
                        ((resolved && has) || pass))
                        arm <= 1'b1;
                    if (clkr && arm)
                        dtk <= 1'b1;
                end
            end
        end
    end

    mc68901 core (
        .clk, .por, .res(res_s[1]), .xtal_en,
        .cs(acc), .acc, .rw(rw_lat),
        .addr(active ? rs_lat : rs_s), .din(d_p),
        .dout(core_dout), .dout_oe(), .ds_rise,
        .iack(pass), .vec(core_vec), .irq(core_irq),
        .gpip_in, .gpip_out, .gpip_oe,
        .tai, .tbi, .tao, .tbo, .tco, .tdo,
        .si, .so, .so_oe, .rc, .tc, .rr_n, .tr_n
    );
    assign irq_pull = core_irq;

    // Outputs are qualified with the raw pins as well, so they let go as
    // the strobe rises rather than two core clocks later.
    wire rd_drive = active && rw_lat && !cs_n && !ds_n && rw && sel;
    wire iv_drive = iactive && resolved && has && !iack_n && !ds_n && ia;
    assign d_out     = iactive ? vhold : hold;
    assign d_oe      = rd_drive || iv_drive;
    wire dtk_low     = dtk && ((active && !cs_n && !ds_n && sel) ||
                               (iactive && !iack_n && !ds_n && ia));
    assign dtack_out = !dtk_low;
    assign dtack_oe  = dtk;
    // IEO: low through an acknowledge this MFP has nothing for, once it
    // has looked (Figures 7-6, 7-7 note 1), and only while IEI is low
    assign ieo_n     = !(iactive && resolved && !has && !iei_s && !iack_n);
endmodule

`default_nettype wire
