// i82072_mfm.sv - the 82072's serial side: an MFM data separator and
// decoder (RDDATA to bytes) and an MFM encoder with write
// precompensation (bytes to WRDATA). FM is not modelled (doc/i82072.md,
// Gaps).
//
// Source: Intel 82072 data sheet, order 290122-002, Nov 1986 (in the
// 1987 Microprocessor and Peripheral Handbook vol. 2, pp. 3-32..3-74);
// doc/i82072.md has the page for every rule and lists what is modelled
// without a document.
//
// TIME. Everything advances on `osc_en`, one per 24 MHz oscillator
// period (p. 3-37: "All internal timings are referenced to this clock").
// `half` is the length of one MFM cell (a clock or a data half of a bit)
// in oscillator periods: 4 x the internal clock t5 of p. 3-70 note 3,
// i.e. 12 at 1 Mbps, 24 at 500 kbps, 40 at 300 kbps, 48 at 250 kbps.
//
// READ. The real part has two analogue PLLs (pp. 3-44..3-46). This
// model has one digital PLL (below): it moves its cell window part way
// toward each transition and adjusts the window's length slowly, so it
// follows a drive's speed error and rides out jitter on single
// transitions. It is not the part's analogue loop, and its lock time,
// bandwidth and capture range are not the data sheet's (doc, Gaps).
//
// A sync mark is the raw cell pattern 4489h -- A1 with the clock missing
// between data bits 4 and 5 (System 34, Figure 12 p. 3-56), which no
// legal MFM data can produce. Each one re-frames the byte boundary and is
// delivered as a byte A1 with `rx_mark` set. After the first mark every
// sixteenth cell delivers a byte (its eight data cells); before it,
// nothing is delivered.
//
// WRITE. `tx_valid` with `tx_byte`/`tx_kind` offers the next byte; the
// encoder takes it (`tx_take`, one clock) at each byte boundary. While
// idle a valid byte starts a write: WE rises and the first cell begins.
// At a byte boundary with nothing valid the encoder stops: the cells in
// flight are emitted and WE falls after the last one. `tx_kind` 1 is an
// A1 sync mark (4489h), 2 is a C2 index mark (5224h, missing clock
// between bits 3 and 4); 0 is data, clocked by the MFM rule (a clock
// transition between two zero data bits).
//
// A one cell is a WRDATA pulse of WR_W oscillator periods (p. 3-69 t32:
// 80 ns minimum for the 82072, so two periods, 83 ns) starting
// `half`/2 into the cell. Precompensation (p. 3-46, Figure 11, Table 5)
// moves it `pc` periods (0..6, 41.67 ns each) early or late; the cell
// pattern decides which. The data sheet calls the patterns "well known"
// and does not list them; this model shifts a transition EARLY when the
// previous transition is two cells before it and the next at least
// three after (the pair pushes it later on the medium), LATE in the
// mirror case, and not at all otherwise (doc, Unverified facts).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82072_mfm #(
    parameter int unsigned WR_W = 2       // WRDATA pulse width, oscillator periods
) (
    input  var logic       clk,
    input  var logic       rst,
    input  var logic       osc_en,
    input  var logic [5:0] half,          // oscillator periods per MFM cell

    // read side
    input  var logic       rd_edge,       // a flux transition (any clock; held to osc_en)
    output var logic       rx_en,         // one clock: a byte
    output var logic [7:0] rx_byte,
    output var logic       rx_mark,       // that byte was an A1 sync mark

    // write side
    input  var logic       tx_valid,
    input  var logic [7:0] tx_byte,
    input  var logic [1:0] tx_kind,       // 0 data, 1 A1 mark, 2 C2 mark
    output var logic       tx_take,
    output var logic       tx_busy,       // WE
    input  var logic [2:0] pc,            // precompensation, oscillator periods (0..6)
    output var logic       wrdata
);

    // ---- read: data separator ------------------------------------------
    //
    // A second-order digital PLL in sixteenths of an oscillator period:
    // `ph` is the position in the current cell window, `per` the window's
    // length. A transition is wanted mid-window; each one moves the window
    // by an eighth of its error and the length by a 256th of it
    // (kept with eight fraction bits in `perf`: a plain arithmetic shift
    // would floor every small negative error and walk the length down),
    // held within 1/8 of nominal. Without transitions nothing changes.

    logic        edge_q;                  // a transition not yet consumed
    logic [10:0] ph;
    logic [18:0] perf;                    // the window length, 8 fraction bits
    logic [5:0]  half_q;                  // the rate the loop was set up for
    logic        seen;                    // a transition in this window
    logic [14:0] rsr;                     // the last fifteen cells
    logic        framed;
    logic [3:0]  rcnt;                    // cells since the byte boundary

    wire        edge_now = edge_q || rd_edge;
    wire [10:0] nom      = {1'b0, half, 4'd0};
    wire [10:0] per      = perf[18:8];
    wire signed [11:0] err = $signed({1'b0, ph}) - $signed({2'b0, per[10:1]});
    wire [10:0] ph_adv   = edge_now ? 11'($signed({1'b0, ph}) + 12'sd16 - (err >>> 3))
                                    : ph + 11'd16;
    wire        cell_end = osc_en && ph_adv >= per;
    wire        cell_v   = seen || edge_now;
    wire [15:0] rsr_n    = {rsr, cell_v};
    wire [10:0] per_lo   = nom - {4'd0, half, 1'b0};     // nominal - 1/8
    wire [10:0] per_hi   = nom + {4'd0, half, 1'b0};
    wire signed [19:0] per_try = $signed({1'b0, perf}) + 20'(err);

    always_ff @(posedge clk) begin
        if (rst || half != half_q) begin
            edge_q <= 1'b0;
            ph     <= 11'd0;
            perf   <= {nom, 8'd0};
            half_q <= half;
            seen   <= 1'b0;
            rsr    <= 15'd0;
            framed <= 1'b0;
            rcnt   <= 4'd0;
        end else begin
            if (osc_en)
                edge_q <= 1'b0;
            else if (rd_edge)
                edge_q <= 1'b1;
            if (osc_en) begin
                if (edge_now) begin
                    if (per_try < $signed({1'b0, per_lo, 8'd0}))
                        perf <= {per_lo, 8'd0};
                    else if (per_try > $signed({1'b0, per_hi, 8'd0}))
                        perf <= {per_hi, 8'd0};
                    else
                        perf <= 19'(per_try);
                end
                if (cell_end) begin
                    ph   <= ph_adv - per;
                    seen <= 1'b0;
                    rsr  <= rsr_n[14:0];
                    if (rsr_n == 16'h4489) begin
                        framed <= 1'b1;
                        rcnt   <= 4'd0;
                    end else if (framed)
                        rcnt <= rcnt + 4'd1;
                end else begin
                    ph <= ph_adv;
                    if (edge_now)
                        seen <= 1'b1;
                end
            end
        end
    end

    // a byte: a mark, or sixteen cells after the last boundary
    wire mark_now = cell_end && rsr_n == 16'h4489;
    assign rx_en   = mark_now || (cell_end && framed && rcnt == 4'd15);
    assign rx_mark = mark_now;
    assign rx_byte = {rsr_n[14], rsr_n[12], rsr_n[10], rsr_n[8],
                      rsr_n[6], rsr_n[4], rsr_n[2], rsr_n[0]};

    wire [5:0] hmid = {1'b0, half[5:1]};

    // ---- write: encoder ---------------------------------------------------
    //
    // `wsr` holds the cells of the byte being encoded (first cell in bit
    // 15). Cells leave it into a three-cell delay line `dl`; the cell
    // emitted is dl[1], with dl[2] the one before it and dl[0] the one
    // after, plus `nxt`, the cell after that, so both neighbours two cells
    // away are known when a one is placed.

    typedef enum logic [1:0] {W_IDLE, W_RUN, W_DRAIN} wst_t;
    wst_t       wst;
    logic [5:0] wph;                      // position in the cell
    logic [15:0] wsr;
    logic [4:0]  wleft;                   // cells left in wsr
    logic        last_d;                  // last data bit encoded
    logic [2:0]  dl;                      // cells in flight
    logic [2:0]  drain;                   // cells still to emit when draining
    logic        prev2;                   // a one two cells before dl[1]
    logic [5:0]  pcnt;                    // countdown to the pulse
    logic        parm;                    // a pulse is scheduled
    logic [2:0]  pw;                      // pulse width left

    function automatic logic [15:0] encode(input logic [7:0] b, input logic [1:0] kind,
                                           input logic prevd);
        logic [15:0] c;
        logic        p;
        p = prevd;
        for (int i = 7; i >= 0; i--) begin
            c[2*i+1] = !p && !b[i];
            c[2*i]   = b[i];
            p        = b[i];
        end
        if (kind == 2'd1)
            c = 16'h4489;
        else if (kind == 2'd2)
            c = 16'h5224;
        encode = c;
    endfunction

    wire wcell_end = osc_en && (wph == half - 6'd1);
    wire byte_end  = wcell_end && wleft == 5'd1;
    // the cell entering the delay line at this cell boundary: two cells
    // after the one emitted (dl[1]), as `prev2` is two cells before it
    wire cell_in   = (wst == W_RUN) ? wsr[15] : 1'b0;
    // a near neighbour on one side only moves the transition toward it
    wire early = prev2 && !cell_in;
    wire late  = !prev2 && cell_in;

    assign tx_take = (wst == W_IDLE && tx_valid && osc_en) ||
                     (wst == W_RUN && byte_end && tx_valid);
    assign tx_busy = wst != W_IDLE;

    always_ff @(posedge clk) begin
        if (rst) begin
            wst    <= W_IDLE;
            wph    <= 6'd0;
            wsr    <= 16'd0;
            wleft  <= 5'd0;
            last_d <= 1'b0;
            dl     <= 3'd0;
            drain  <= 3'd0;
            prev2  <= 1'b0;
            pcnt   <= 6'd0;
            parm   <= 1'b0;
            pw     <= 3'd0;
            wrdata <= 1'b0;
        end else begin
            // the pulse itself
            if (osc_en) begin
                if (parm) begin
                    if (pcnt == 6'd0) begin
                        parm   <= 1'b0;
                        wrdata <= 1'b1;
                        pw     <= 3'(WR_W - 1);
                    end else
                        pcnt <= pcnt - 6'd1;
                end
                if (wrdata) begin
                    if (pw == 3'd0)
                        wrdata <= 1'b0;
                    else
                        pw <= pw - 3'd1;
                end
            end

            case (wst)
                W_IDLE: if (tx_take) begin
                    wst    <= W_RUN;
                    wph    <= 6'd0;
                    wsr    <= encode(tx_byte, tx_kind, 1'b0);
                    last_d <= (tx_kind == 2'd1) ? 1'b1 : (tx_kind == 2'd2) ? 1'b0 : tx_byte[0];
                    wleft  <= 5'd16;
                    dl     <= 3'd0;
                    prev2  <= 1'b0;
                end
                default: if (osc_en) begin
                    wph <= wcell_end ? 6'd0 : wph + 6'd1;
                    if (wcell_end) begin
                        // emit dl[1]: schedule its pulse
                        if (dl[1]) begin
                            parm <= 1'b1;
                            if (early)
                                pcnt <= hmid - {3'd0, pc};
                            else if (late)
                                pcnt <= hmid + {3'd0, pc};
                            else
                                pcnt <= hmid;
                        end
                        prev2 <= dl[2];
                        dl    <= {dl[1:0], cell_in};
                        if (wst == W_RUN) begin
                            wsr   <= {wsr[14:0], 1'b0};
                            wleft <= wleft - 5'd1;
                            if (byte_end) begin
                                if (tx_valid) begin
                                    wsr    <= encode(tx_byte, tx_kind, last_d);
                                    last_d <= (tx_kind == 2'd1) ? 1'b1 :
                                              (tx_kind == 2'd2) ? 1'b0 : tx_byte[0];
                                    wleft  <= 5'd16;
                                end else begin
                                    wst   <= W_DRAIN;
                                    drain <= 3'd3;
                                end
                            end
                        end else begin
                            drain <= drain - 3'd1;
                            if (drain == 3'd1 && !parm && !wrdata)
                                wst <= W_IDLE;
                            else if (drain == 3'd1)
                                drain <= 3'd1;
                        end
                    end
                end
            endcase
        end
    end
endmodule

`default_nettype wire
