// msm6242b.sv - OKI MSM6242B real-time clock/calendar (the Amiga 2000,
// A501 and A1200 clock at $DC0000), functional core.
//
// Source: [DS] OKI Semiconductor MSM6242B data sheet, 18 pp.
// (/workspace/files/retrochips-refs/rtc/oki_msm6242b.pdf, page numbers
// are the PDF's): p. 3 register table, p. 8-9 the registers and the
// HOLD/BUSY flow (figure 10), p. 9-11 CD, CE, CF, p. 14 application note.
// What it does not settle is marked UNVERIFIED here and listed in
// doc/msm6242b.md.
//
// ONE CLOCK. The 32.768 kHz oscillator is the enable `osc_en`, true for
// one `clk` per oscillator period.
//
// MAP ([DS] p. 3). 0..C are the BCD digits (s1 s10 mi1 mi10 h1 h10 d1 d10
// mo1 mo10 y1 y10 week), D, E and F the control registers:
//   CD  D3 30-s ADJ   D2 IRQ FLAG  D1 BUSY (read only)  D0 HOLD
//   CE  D3 t1  D2 t0  D1 ITRPT/STND                     D0 MASK
//   CF  D3 TEST  D2 24/12  D1 STOP                      D0 REST
// The h10 nibble is D0 h10, D1 h20, D2 PM (1 = PM; 0 in the 24-hour mode;
// h20 reads 0 in the 12-hour mode).
//
// HOLD/BUSY ([DS] p. 8-9). HOLD = 1 stops the 1 Hz carry reaching the
// seconds; a carry that arrives is applied when HOLD goes 0. BUSY reads 1
// if HOLD was set while a carry was still rippling through the counters
// (the first RIPPLE oscillator periods after the seconds step: the data
// sheet gives 35 us in the 12-hour mode and 3 us in the 24-hour mode as
// the time to wait after a carry, p. 9), and stays 1 until HOLD is 0 for
// two oscillator periods (cleared by sampling HOLD at about 16 kHz,
// figure 10 note). While HOLD = 1 the clock registers do not change. CS1
// low clears HOLD and REST.
//
// STD.P ([DS] p. 10-11, figure 12, table 2). Every 1/64 s, second, minute
// or hour (t1 t0 = 00 01 10 11; the carry into that digit) with MASK = 0:
// in ITRPT/STND = 0 the pin is low for 7.8125 ms (64 periods of the 8192
// Hz stage) and the IRQ FLAG follows it; in ITRPT/STND = 1 the IRQ FLAG
// sets and the pin stays low until a 0 is written to the IRQ FLAG, and an
// event while the flag is set is ignored. A 0 written to the IRQ FLAG
// clears it in both modes (so write 1 there when writing HOLD or ADJ,
// p. 12). `stdp_pull` is the open-drain pin: 1 = pulling low. UNVERIFIED:
// MASK = 1 stops the flag setting at all (the data sheet says the interrupt
// "does not occur"); IRQ FLAG setting as a side effect of rewriting
// t1/t0/ITRPT (p. 14) is not modelled.
//
// STOP and REST. STOP = 1 stops the carry into the 8192 Hz stage: the
// divider above the first two stages freezes, and with it the STD.P pulse
// ([DS] p. 11). REST = 1 holds the divider at 0. TEST = 1 makes STOP and
// REST not inhibit counting; the rest of the test mode (the seconds counter
// fed from a faster divider stage) is not modelled. 24/12 can only be
// changed by a write with REST = 1 in it (p. 11 (c)).
//
// 30-s ADJ. A 1 written to CD D3 adjusts at once (seconds 00-29 to 00,
// 30-59 to 00 and a minute carry: UNVERIFIED for this part, taken from the
// RP5C01A's ADJ pin and p. 11 (f)) and reads 1 until ADJ_CYC periods (125
// ms) have passed.
//
// Host port: see rp5c01.sv; the same `pre_*` fields and `t_*` outputs.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module msm6242b #(
    parameter int RIPPLE  = 2,        // oscillator periods a carry takes to ripple (UNVERIFIED)
    parameter int ADJ_CYC = 4096      // 125 ms of 32.768 kHz
) (
    input  var logic       clk,
    input  var logic       rst,        // power on; there is no RAM to keep
    input  var logic       osc_en,     // one clk per 32.768 kHz period

    input  var logic       cs1,        // CS1 (active high)
    input  var logic       cs0_n,      // CS0 (active low)
    input  var logic       rd,         // RD low (level)
    input  var logic       wr,         // one clk: a write ends now (rising edge of WR)
    input  var logic [3:0] a,
    input  var logic [3:0] din,
    output var logic [3:0] dout,
    output var logic       dout_oe,

    output var logic       stdp_pull,  // STD.P, open drain: 1 = pulling low

    input  var logic       pre_load,
    input  var logic [6:0] pre_sec,
    input  var logic [6:0] pre_min,
    input  var logic [5:0] pre_hour,
    input  var logic [2:0] pre_dow,
    input  var logic [5:0] pre_day,
    input  var logic [4:0] pre_mon,
    input  var logic [7:0] pre_year,
    output var logic [7:0] t_sec,
    output var logic [7:0] t_min,
    output var logic [7:0] t_hour,
    output var logic [2:0] t_dow,
    output var logic [7:0] t_day,
    output var logic [7:0] t_mon,
    output var logic [7:0] t_year
);
    wire sel   = cs1 && !cs0_n;
    wire wr_do = wr && sel;

    // ---- control registers --------------------------------------------
    logic hold_q, busy_q, irq_q, adj_q;
    logic mask_q, itrpt_q, t0_q, t1_q;
    logic rest_q, stop_q, h24_q, test_q;

    wire stop_eff = stop_q && !test_q;
    wire rest_eff = rest_q && !test_q;

    // ---- divider -------------------------------------------------------
    // cnt[1:0] are the stages down to 8192 Hz, cnt[14:2] the rest; the
    // upper stages see a carry only while STOP is 0.
    logic [14:0] cnt;
    logic        pend;
    wire up_tick = osc_en && (cnt[1:0] == 2'd3) && !stop_eff;
    wire carry   = up_tick && (cnt[14:2] == 13'h1FFF);
    wire ev64    = up_tick && (cnt[8:2] == 7'h7F);
    wire sec_due = !hold_q && (carry || pend);

    always_ff @(posedge clk) begin
        if (rst || pre_load || rest_eff) cnt <= 15'd0;
        else if (osc_en) begin
            cnt[1:0] <= cnt[1:0] + 2'd1;
            if (up_tick) cnt[14:2] <= cnt[14:2] + 13'd1;
        end
        if (rst || pre_load)             pend <= 1'b0;
        else if (sec_due)                pend <= 1'b0;
        else if (carry)                  pend <= 1'b1;
    end

    // ---- the carry ripple and BUSY -------------------------------------
    logic [7:0] rip;
    logic [1:0] bclr;
    always_ff @(posedge clk) begin
        if (rst) begin
            rip <= 8'd0; busy_q <= 1'b0; bclr <= 2'd0;
        end else begin
            if (sec_due)                     rip <= 8'(RIPPLE);
            else if (osc_en && rip != 8'd0)  rip <= rip - 8'd1;
            if (hold_q) begin
                bclr <= 2'd0;
                if (rip != 8'd0) busy_q <= 1'b1;
            end else if (busy_q && osc_en) begin
                bclr <= bclr + 2'd1;
                if (bclr == 2'd1) busy_q <= 1'b0;
            end
        end
    end

    // ---- 30-second adjust ----------------------------------------------
    logic [12:0] adj_cnt;
    wire adj_go = wr_do && (a == 4'hD) && din[3] && !adj_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            adj_q <= 1'b0; adj_cnt <= 13'd0;
        end else if (adj_go) begin
            adj_q <= 1'b1; adj_cnt <= 13'(ADJ_CYC - 1);
        end else if (adj_q && osc_en) begin
            if (adj_cnt == 13'd0) adj_q <= 1'b0;
            else                  adj_cnt <= adj_cnt - 13'd1;
        end
    end

    // ---- the calendar ---------------------------------------------------
    wire in_time = (a <= 4'hC);
    logic [3:0] cal_q;
    logic       ev_sec, ev_min, ev_hour;
    logic [7:0] y;
    assign t_year = y;
    // year divisible by 4: 2 * y10 + y1 = 0 mod 4
    wire leap = (y[1:0] == {y[4], 1'b0});

    rc_rtc_cal #(.PM_BIT(2)) u_cal (
        .clk(clk), .rst(rst), .h24(h24_q),
        .sec_inc(sec_due), .adj(adj_go), .leap(leap),
        .wr_en(wr_do && in_time), .wr_f(a), .wr_d(din),
        .rd_f(a), .rd_q(cal_q),
        .pre_load(pre_load), .pre_sec(pre_sec), .pre_min(pre_min),
        .pre_hour(pre_hour), .pre_dow(pre_dow), .pre_day(pre_day),
        .pre_mon(pre_mon), .pre_year(pre_year),
        .t_sec(t_sec), .t_min(t_min), .t_hour(t_hour), .t_dow(t_dow),
        .t_day(t_day), .t_mon(t_mon), .t_year(y),
        .t_h10(), .t_h1(),
        .ev_sec(ev_sec), .ev_min(ev_min), .ev_hour(ev_hour), .ev_year()
    );

    // ---- STD.P and the IRQ FLAG ----------------------------------------
    logic ev;
    always_comb begin
        case ({t1_q, t0_q})
            2'd0:    ev = ev64;
            2'd1:    ev = ev_sec;
            2'd2:    ev = ev_min;
            default: ev = ev_hour;
        endcase
    end
    logic [5:0] pw;
    wire irq_clr = wr_do && (a == 4'hD) && !din[2];
    always_ff @(posedge clk) begin
        if (rst) begin
            irq_q <= 1'b0; pw <= 6'd0;
        end else begin
            if (irq_clr) irq_q <= 1'b0;
            if (up_tick && !itrpt_q && irq_q) begin
                pw <= pw + 6'd1;
                if (pw == 6'd63) irq_q <= 1'b0;
            end
            if (ev && !mask_q) begin
                irq_q <= 1'b1;
                pw    <= 6'd0;
            end
        end
    end
    assign stdp_pull = irq_q && !mask_q;

    // ---- register writes -------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            hold_q <= 1'b0; mask_q <= 1'b0; itrpt_q <= 1'b0;
            t0_q <= 1'b0; t1_q <= 1'b0;
            rest_q <= 1'b0; stop_q <= 1'b0; test_q <= 1'b0;
            h24_q <= 1'b1;                 // UNVERIFIED power-on state
        end else begin
            if (!cs1) begin
                hold_q <= 1'b0;
                rest_q <= 1'b0;
            end
            if (wr_do) begin
                if (a == 4'hD) hold_q <= din[0];
                if (a == 4'hE) begin
                    mask_q <= din[0]; itrpt_q <= din[1];
                    t0_q <= din[2];   t1_q <= din[3];
                end
                if (a == 4'hF) begin
                    rest_q <= din[0]; stop_q <= din[1]; test_q <= din[3];
                    if (din[0]) h24_q <= din[2];
                end
            end
        end
    end

    // ---- reads ---------------------------------------------------------
    always_comb begin
        case (a)
            4'hD:    dout = {adj_q, irq_q, busy_q, hold_q};
            4'hE:    dout = {t1_q, t0_q, itrpt_q, mask_q};
            4'hF:    dout = {test_q, h24_q, stop_q, rest_q};
            default: dout = cal_q;
        endcase
    end
    assign dout_oe = sel && rd;
endmodule
