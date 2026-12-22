// ym2149.sv - Yamaha YM2149 software-controlled sound generator (SSG),
// AY-3-8910 compatible, functional core.
//
// Sources: Yamaha data sheet, catalog LSI-2121492 (1992.9), cited as
// "YM p. n"; General Instrument AY-3-8910/8912/8913 data sheet in the 1982
// GI Microelectronics Data Catalog, cited as "GI p. 5-n". Everything
// neither settles is marked UNVERIFIED here and listed in doc/ym2149.md.
//
// ONE CLOCK. `clk_en` is true for one `clk` per period of the CLOCK pin.
// The master clock is CLOCK itself with /SEL high and CLOCK / 2 with /SEL
// low (YM p. 3, "SEL"); AY = 1 builds the AY-3-8910, which has no /SEL
// (its pin 26 is TEST 2) and always runs at CLOCK (GI p. 5-21: "counting
// down the input clock by 16").
//
// BUS. The BDIR/BC2/BC1 cycle is decoded in ym2149_bus.sv. Here it is a
// plain port: `lat` (one clk) is the end of an address mode, with the
// address on `din`, `a8`, `a9_n`; `wr` (one clk) is the end of a write
// mode with the data on `din`; `rd` is the read mode as a level. `dout`
// is combinational from the latched address whether or not `rd` is set.
//
// CHIP SELECT (YM p. 4-5, GI p. 5-19). The ten-bit address is A9, A8,
// DA7..DA0; DA3..DA0 select the register and A9 A8 DA7..DA4 must be
// 01 0000 (pin 24 is /A9, so "A9 = 0" is the pin low). DA7..DA4 are a
// mask option on the AY ("may be mask-programmed to any 4-bit code"),
// parameter UPPER here. A matching address mode latches the register
// number and selects the chip; a non-matching one leaves the register
// number alone and deselects it, so DA7..DA0 stay in high impedance
// (YM p. 5). A deselected chip also ignores writes: UNVERIFIED (the YM
// sheet says only that the bus is high impedance).
//
// GENERATORS (YM pp. 5-7). Tone fT = fMaster / (16 TP): the output
// toggles every 8 TP master clocks. Noise fN = fMaster / (16 NP): the
// shift register steps every 16 NP master clocks. Envelope fE = fMaster /
// (256 EP) for a whole pattern of 32 steps on the YM ("couts the envelope
// clock fEA 32 times", fEA = 32 fE), so one step every 8 EP master clocks;
// the AY's pattern is 16 steps (GI p. 5-21) of 16 EP clocks each.
// A period of 0 behaves as 1: UNVERIFIED (no document says).
//
// NOISE. Neither data sheet gives the shift register. This is the 17-bit
// LFSR emulators use (feedback = bit 0 XOR bit 3, output bit 0, seeded
// with 1): UNVERIFIED.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ym2149 #(
    parameter bit         AY    = 1'b0,   // 1 = AY-3-8910 (16-step envelope, 4-bit levels, no /SEL)
    parameter logic [3:0] UPPER = 4'h0    // DA7..DA4 chip-select code (a mask option)
) (
    input  var logic       clk,
    input  var logic       rst,      // /RESET pin low, synchronised
    input  var logic       clk_en,   // one clk per CLOCK pin period
    input  var logic       sel_n,    // /SEL pin level (1 = CLOCK undivided)

    // processor bus (see ym2149_bus.sv for BDIR/BC2/BC1)
    input  var logic       lat,      // end of an address mode (one clk)
    input  var logic       wr,       // end of a write mode (one clk)
    input  var logic       rd,       // read mode (level)
    input  var logic       a8,
    input  var logic       a9_n,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,  // this chip is driving DA7..DA0

    // I/O ports (R7 B6 = A, B7 = B; 1 = output)
    input  var logic [7:0] ioa_in,
    output var logic [7:0] ioa_out,
    output var logic [7:0] ioa_oe,
    input  var logic [7:0] iob_in,
    output var logic [7:0] iob_out,
    output var logic [7:0] iob_oe,

    // the three D/A converter inputs: 5-bit levels, 0 = silence. On an
    // AY build the 4-bit level is in bits 4..1 and bit 0 is 0.
    output var logic [4:0] lvl_a,
    output var logic [4:0] lvl_b,
    output var logic [4:0] lvl_c
);
    localparam logic [4:0] EMAX = AY ? 5'd15 : 5'd31;

    // ---- register array (YM Table 3, p. 5) -----------------------------
    logic [11:0] tp [3];      // R0..R5: tone periods A, B, C
    logic [4:0]  np;          // R6
    logic [7:0]  mix;         // R7: B7 IOB, B6 IOA, B5..3 noise C B A, B2..0 tone C B A
    logic [4:0]  amp [3];     // R8..RA: M, L3..L0
    logic [15:0] ep;          // RB, RC
    logic [3:0]  shape;       // RD: CONT ATT ALT HOLD
    logic [7:0]  ioa_r, iob_r;// RE, RF
    logic [3:0]  addr;
    logic        selected;

    wire match = a8 && !a9_n && (din[7:4] == UPPER);
    wire wr_ok = wr && selected;
    wire env_restart = wr_ok && (addr == 4'hD);

    always_ff @(posedge clk) begin
        if (rst) begin
            for (int i = 0; i < 3; i++) begin
                tp[i]  <= '0;
                amp[i] <= '0;
            end
            np <= '0; mix <= '0; ep <= '0; shape <= '0;
            ioa_r <= '0; iob_r <= '0;
            addr <= '0;
            selected <= 1'b0;   // UNVERIFIED: no address latched yet
        end else begin
            if (lat) begin
                if (match) addr <= din[3:0];
                selected <= match;
            end
            if (wr_ok) begin
                case (addr)
                    4'h0: tp[0][7:0]  <= din;
                    4'h1: tp[0][11:8] <= din[3:0];
                    4'h2: tp[1][7:0]  <= din;
                    4'h3: tp[1][11:8] <= din[3:0];
                    4'h4: tp[2][7:0]  <= din;
                    4'h5: tp[2][11:8] <= din[3:0];
                    4'h6: np          <= din[4:0];
                    4'h7: mix         <= din;
                    4'h8: amp[0]      <= din[4:0];
                    4'h9: amp[1]      <= din[4:0];
                    4'hA: amp[2]      <= din[4:0];
                    4'hB: ep[7:0]     <= din;
                    4'hC: ep[15:8]    <= din;
                    4'hD: shape       <= din[3:0];
                    4'hE: ioa_r       <= din;
                    4'hF: iob_r       <= din;
                endcase
            end
        end
    end

    // Read-back: unused bits read 0 (UNVERIFIED). A port register reads
    // the pins while the port is an input and the register while it is
    // an output (UNVERIFIED: GI p. 5-22 calls R16/R17 "intermediate data
    // storage" between the bus and the port).
    always_comb begin
        case (addr)
            4'h0: dout = tp[0][7:0];
            4'h1: dout = {4'h0, tp[0][11:8]};
            4'h2: dout = tp[1][7:0];
            4'h3: dout = {4'h0, tp[1][11:8]};
            4'h4: dout = tp[2][7:0];
            4'h5: dout = {4'h0, tp[2][11:8]};
            4'h6: dout = {3'h0, np};
            4'h7: dout = mix;
            4'h8: dout = {3'h0, amp[0]};
            4'h9: dout = {3'h0, amp[1]};
            4'hA: dout = {3'h0, amp[2]};
            4'hB: dout = ep[7:0];
            4'hC: dout = ep[15:8];
            4'hD: dout = {4'h0, shape};
            4'hE: dout = mix[6] ? ioa_r : ioa_in;
            default: dout = mix[7] ? iob_r : iob_in;
        endcase
    end
    assign dout_oe = rd && selected;

    assign ioa_out = ioa_r;
    assign ioa_oe  = {8{mix[6]}};
    assign iob_out = iob_r;
    assign iob_oe  = {8{mix[7]}};

    // ---- clocks: /SEL divider and the /8, /16 prescaler -----------------
    logic       half;
    logic [3:0] pre;
    wire mtick  = clk_en && (AY || sel_n || half);
    wire tick8  = mtick && (pre[2:0] == 3'd7);
    wire tick16 = mtick && (pre == 4'd15);
    always_ff @(posedge clk) begin
        if (rst) begin
            half <= 1'b0; pre <= '0;
        end else begin
            if (clk_en) half <= !half;
            if (mtick)  pre  <= pre + 4'd1;
        end
    end

    // ---- tone generators ------------------------------------------------
    logic [11:0] tcnt [3];
    logic [2:0]  tone;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 3; i++) begin
            if (rst) begin
                tcnt[i] <= '0; tone[i] <= 1'b0;
            end else if (tick8) begin
                if (tcnt[i] + 12'd1 >= ((tp[i] == 12'd0) ? 12'd1 : tp[i])) begin
                    tcnt[i] <= '0;
                    tone[i] <= !tone[i];
                end else
                    tcnt[i] <= tcnt[i] + 12'd1;
            end
        end
    end

    // ---- noise generator ------------------------------------------------
    logic [4:0]  ncnt;
    logic [16:0] lfsr;
    wire noise = lfsr[0];
    always_ff @(posedge clk) begin
        if (rst) begin
            ncnt <= '0; lfsr <= 17'd1;
        end else if (tick16) begin
            if (ncnt + 5'd1 >= ((np == 5'd0) ? 5'd1 : np)) begin
                ncnt <= '0;
                lfsr <= {lfsr[0] ^ lfsr[3], lfsr[16:1]};
            end else
                ncnt <= ncnt + 5'd1;
        end
    end

    // ---- envelope generator (YM Table 4 p. 8, GI Fig. 1, 2 p. 5-22) -----
    // `estep` counts 0..EMAX through one pattern; the level is estep on an
    // attack and EMAX - estep on a decay. At the end of a pattern HOLD
    // freezes it and ALT reverses the direction (and so, with HOLD, flips
    // the held level to the other end). CONT = 0 is HOLD = 1 with
    // ALT = ATT: shapes 00xx decay to 0 and stay, 01xx attack and drop to
    // 0 -- the two top rows of Table 4. Writing RD restarts the pattern
    // (UNVERIFIED: both sheets draw the shape from the write, neither
    // says it).
    logic [15:0] ecnt;
    logic [4:0]  estep;
    logic        att, holding;
    wire cont = shape[3], s_att = shape[2], s_alt = shape[1], s_hold = shape[0];
    wire e_hold = cont ? s_hold : 1'b1;
    wire e_alt  = cont ? s_alt  : s_att;
    wire etick  = AY ? tick16 : tick8;
    always_ff @(posedge clk) begin
        if (rst) begin
            ecnt <= '0; estep <= '0; att <= 1'b0; holding <= 1'b0;
        end else if (env_restart) begin
            ecnt <= '0; estep <= '0; att <= din[2]; holding <= 1'b0;
        end else if (etick) begin
            if (ecnt + 16'd1 >= ((ep == 16'd0) ? 16'd1 : ep)) begin
                ecnt <= '0;
                if (!holding) begin
                    if (estep == EMAX) begin
                        if (e_alt) att <= !att;
                        if (e_hold) holding <= 1'b1;
                        else estep <= '0;
                    end else
                        estep <= estep + 5'd1;
                end
            end else
                ecnt <= ecnt + 16'd1;
        end
    end
    wire [4:0] env = att ? estep : (EMAX - estep);

    // ---- mixer and level control (YM pp. 6-7) ---------------------------
    // A channel is on while (tone OR tone disabled) AND (noise OR noise
    // disabled). With both disabled it is on all the time, a constant
    // level (UNVERIFIED: YM p. 6 says "Nothing is output", which this
    // reads as no tone; sample playback on every machine depends on it).
    // A fixed level L is the 5-bit level 2L + 1 on the YM (Fig. 1, p. 8:
    // L = 15 is E = 31 and L = 14 is E = 29 on the same curve; L = 0 as
    // 1 is UNVERIFIED).
    function automatic logic [4:0] level(input logic [4:0] a, input logic on);
        logic [4:0] v;
        if (a[4]) v = AY ? {env[3:0], 1'b0} : env;
        else      v = AY ? {a[3:0], 1'b0}   : {a[3:0], 1'b1};
        return on ? v : 5'd0;
    endfunction
    wire [2:0] on = (tone | mix[2:0]) & ({3{noise}} | mix[5:3]);
    assign lvl_a = level(amp[0], on[0]);
    assign lvl_b = level(amp[1], on[1]);
    assign lvl_c = level(amp[2], on[2]);
endmodule

`default_nettype wire
