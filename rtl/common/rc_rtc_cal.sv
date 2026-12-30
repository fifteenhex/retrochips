// rc_rtc_cal.sv - the BCD calendar both Amiga clocks share (RP5C01A and
// MSM6242B): seconds to years, day of week, 12/24-hour, month lengths and
// the 30-second adjust. Not a part: the two chips wrap it with their own
// register maps, control bits and alarm or interrupt logic.
//
// Fields (`wr_f`/`rd_f`), each a 4-bit nibble of the BCD digits:
//   0 s1  1 s10(3)  2 mi1  3 mi10(3)  4 h1  5 h10  6 d1  7 d10(2)
//   8 mo1  9 mo10(1)  10 y1  11 y10  12 week(3)
// A bit a field does not have reads 0 and is ignored on a write.
//
// HOURS are kept as the digits the processor wrote, plus a PM bit, and
// `h24` only chooses how they count: 0..23 in the 24-hour mode; in the
// 12-hour mode 12, 1..11, 12, 1..11 with PM flipping on 11 -> 12 (as the
// MSM6242B's figure 13 shows: PM 12:00 then PM 1:00). Changing `h24`
// converts nothing (UNVERIFIED for both parts). Where the PM bit lives in
// the h10 nibble is the parameter PM_BIT: 1 (RP5C01A: D1) or 2 (MSM6242B:
// D2, with D1 the h20 bit, which reads 0 in the 12-hour mode).
//
// DAYS. A carry into the day makes it 1 when it is already the last day
// of the month, so a day the month does not have (Feb 29 in a common
// year, Nov 31) passes to the 1st of the next month at that carry
// (MSM6242B data sheet p. 32 (e)); the same is done for the RP5C01A
// (UNVERIFIED). `leap` says whether the current year is one.
//
// A value out of range wraps at the next carry (UNVERIFIED: "can result
// in erroneous clock data" is all the data sheet says).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module rc_rtc_cal #(
    parameter int PM_BIT = 1
) (
    input  var logic        clk,
    input  var logic        rst,        // synchronous: 00:00:00 Sunday 1 January, year 00
    input  var logic        h24,        // 1 = 24-hour counting
    input  var logic        sec_inc,    // one clk: a second is due
    input  var logic        adj,        // one clk: 30-second adjust
    input  var logic        leap,       // the current year is a leap year

    input  var logic        wr_en,      // one clk: a nibble is written
    input  var logic [3:0]  wr_f,
    input  var logic [3:0]  wr_d,
    input  var logic [3:0]  rd_f,
    output var logic [3:0]  rd_q,

    input  var logic        pre_load,   // one clk: load the whole time (24-hour digits)
    input  var logic [6:0]  pre_sec,    // BCD; the digits that exist
    input  var logic [6:0]  pre_min,
    input  var logic [5:0]  pre_hour,
    input  var logic [2:0]  pre_dow,
    input  var logic [5:0]  pre_day,
    input  var logic [4:0]  pre_mon,
    input  var logic [7:0]  pre_year,

    output var logic [7:0]  t_sec,
    output var logic [7:0]  t_min,
    output var logic [7:0]  t_hour,     // the hour in 24-hour BCD, whichever way it counts
    output var logic [2:0]  t_dow,
    output var logic [7:0]  t_day,
    output var logic [7:0]  t_mon,
    output var logic [7:0]  t_year,
    output var logic [1:0]  t_h10,      // what the h10 nibble reads (PM in place), for an alarm compare
    output var logic [3:0]  t_h1,

    output var logic        ev_sec,     // one clk: the seconds counter is carried into
    output var logic        ev_min,     // ... the minutes
    output var logic        ev_hour,    // ... the hours
    output var logic        ev_year     // ... the year (a carry out of December)
);
    // ---- state ---------------------------------------------------------
    logic [6:0] sec, min;
    logic [5:0] hr;          // h10[1:0], h1[3:0]
    logic       pm;
    logic [2:0] dow;
    logic [5:0] day;
    logic [4:0] mon;
    logic [7:0] year;

    assign t_sec  = {1'b0, sec};
    assign t_min  = {1'b0, min};
    assign t_dow  = dow;
    assign t_day  = {2'b00, day};
    assign t_mon  = {3'b000, mon};
    assign t_year = year;

    // ---- BCD helpers ---------------------------------------------------
    // last value, then the value after it; anything at or past `last` wraps
    function automatic logic [7:0] bcd_next(input logic [7:0] v, input logic [7:0] last,
                                            input logic [7:0] first);
        if (v >= last)           bcd_next = first;
        else if (v[3:0] >= 4'd9) bcd_next = {v[7:4] + 4'd1, 4'd0};
        else                     bcd_next = {v[7:4], v[3:0] + 4'd1};
    endfunction

    function automatic logic [7:0] mlen(input logic [4:0] m, input logic lp);
        case (m)
            5'h04, 5'h06, 5'h09, 5'h11: mlen = 8'h30;
            5'h02:                      mlen = lp ? 8'h29 : 8'h28;
            default:                    mlen = 8'h31;
        endcase
    endfunction

    // 24-hour BCD to binary and back, for the preset port and `t_hour`
    function automatic logic [5:0] hb(input logic [5:0] v);
        hb = 6'(v[5:4]) * 6'd10 + 6'(v[3:0]);
    endfunction
    function automatic logic [5:0] hd(input logic [5:0] b);
        hd = {2'(b / 6'd10), 4'(b % 6'd10)};
    endfunction
    wire [5:0] hb24 = hb(hr);
    wire [5:0] hmod = (hb24 >= 6'd12) ? hb24 - 6'd12 : hb24;
    assign t_hour = {2'b00, h24 ? hr : hd(hmod + (pm ? 6'd12 : 6'd0))};

    // the preset's 24-hour hour in the form the counter is in
    wire [5:0] pb   = hb(pre_hour);
    wire       p_pm = (pb >= 6'd12);
    wire [5:0] p12  = (pb >= 6'd12) ? pb - 6'd12 : pb;
    wire [5:0] p_hd = (p12 == 6'd0) ? 6'h12 : hd(p12);

    // ---- one tick ------------------------------------------------------
    wire s_inc = sec_inc;
    wire adj_c = adj && (sec >= 7'h30);               // the 30-second adjust rounds up

    wire [6:0] sec_n = 7'(bcd_next({1'b0, sec}, 8'h59, 8'h00));
    wire [6:0] min_n = 7'(bcd_next({1'b0, min}, 8'h59, 8'h00));
    logic [6:0] n_sec, n_min;
    logic [5:0] n_hr;
    logic       n_pm, hour_ovf;
    always_comb begin
        n_sec = sec;
        if (adj)        n_sec = 7'h00;
        else if (s_inc) n_sec = sec_n;
    end
    wire m_inc = (s_inc && (sec >= 7'h59)) || adj_c;
    always_comb n_min = m_inc ? min_n : min;
    wire h_inc = m_inc && (min >= 7'h59);

    wire [5:0] hr_n24 = 6'(bcd_next({2'b00, hr}, 8'h23, 8'h00));
    wire [5:0] hr_n12 = 6'(bcd_next({2'b00, hr}, 8'h12, 8'h01));
    always_comb begin
        n_hr = hr;
        n_pm = pm;
        hour_ovf = 1'b0;
        if (h_inc) begin
            if (h24) begin
                n_hr = hr_n24;
                n_pm = 1'b0;
                hour_ovf = (hr >= 6'h23);
            end else if (hr == 6'h11) begin       // 11 -> 12, PM flips
                n_hr = 6'h12;
                n_pm = !pm;
                hour_ovf = pm;                    // 11 PM -> 12 AM
            end else if (hr >= 6'h12) begin       // 12 -> 1
                n_hr = 6'h01;
            end else begin
                n_hr = hr_n12;
            end
        end
    end

    wire d_inc = hour_ovf;
    wire [7:0] ml = mlen(mon, leap);
    wire       last_day = ({2'b00, day} >= ml);
    wire       mo_inc = d_inc && last_day;
    wire       mo_last = (mon >= 5'h12);
    wire       y_inc = mo_inc && mo_last;

    assign ev_sec  = s_inc;
    assign ev_min  = m_inc;
    assign ev_hour = h_inc;
    assign ev_year = y_inc;

    wire [5:0] d_n = 6'(bcd_next({2'b00, day}, 8'h39, 8'h01));
    wire [4:0] m_n = 5'(bcd_next({3'b000, mon}, 8'h12, 8'h01));

    // ---- registers: tick, then a bus write over it ---------------------
    logic [6:0] w_sec, w_min;
    logic [5:0] w_hr;
    logic       w_pm;
    logic [2:0] w_dow;
    logic [5:0] w_day;
    logic [4:0] w_mon;
    logic [7:0] w_year;

    always_comb begin
        w_sec = n_sec;
        w_min = n_min;
        w_hr  = n_hr;
        w_pm  = n_pm;
        w_dow = d_inc ? ((dow >= 3'd6) ? 3'd0 : dow + 3'd1) : dow;
        w_day = d_inc ? (last_day ? 6'h01 : d_n) : day;
        w_mon = mo_inc ? (mo_last ? 5'h01 : m_n) : mon;
        w_year = y_inc ? bcd_next(year, 8'h99, 8'h00) : year;
        if (wr_en) begin
            case (wr_f)
                4'd0:  w_sec[3:0] = wr_d;
                4'd1:  w_sec[6:4] = wr_d[2:0];
                4'd2:  w_min[3:0] = wr_d;
                4'd3:  w_min[6:4] = wr_d[2:0];
                4'd4:  w_hr[3:0]  = wr_d;
                4'd5:  begin
                    if (h24) begin
                        w_hr[5:4] = wr_d[1:0];
                        w_pm = 1'b0;
                    end else begin
                        w_hr[5:4] = {1'b0, wr_d[0]};
                        w_pm = wr_d[PM_BIT];
                    end
                end
                4'd6:  w_day[3:0] = wr_d;
                4'd7:  w_day[5:4] = wr_d[1:0];
                4'd8:  w_mon[3:0] = wr_d;
                4'd9:  w_mon[4]   = wr_d[0];
                4'd10: w_year[3:0] = wr_d;
                4'd11: w_year[7:4] = wr_d;
                4'd12: w_dow = wr_d[2:0];
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            sec <= 7'h00; min <= 7'h00; hr <= 6'h00; pm <= 1'b0;
            dow <= 3'd0; day <= 6'h01; mon <= 5'h01; year <= 8'h00;
        end else if (pre_load) begin
            sec <= pre_sec; min <= pre_min;
            hr <= h24 ? pre_hour : p_hd; pm <= !h24 && p_pm;
            dow <= pre_dow; day <= pre_day; mon <= pre_mon; year <= pre_year;
        end else begin
            sec <= w_sec; min <= w_min; hr <= w_hr; pm <= w_pm;
            dow <= w_dow; day <= w_day; mon <= w_mon; year <= w_year;
        end
    end

    // ---- what the bus reads --------------------------------------------
    assign t_h10 = h24 ? hr[5:4] : {pm, hr[4]};
    assign t_h1  = hr[3:0];

    always_comb begin
        case (rd_f)
            4'd0:  rd_q = sec[3:0];
            4'd1:  rd_q = {1'b0, sec[6:4]};
            4'd2:  rd_q = min[3:0];
            4'd3:  rd_q = {1'b0, min[6:4]};
            4'd4:  rd_q = hr[3:0];
            4'd5:  begin
                rd_q = 4'h0;
                if (PM_BIT == 2) rd_q = h24 ? {2'b00, hr[5:4]} : {1'b0, pm, 1'b0, hr[4]};
                else             rd_q = {2'b00, t_h10};
            end
            4'd6:  rd_q = day[3:0];
            4'd7:  rd_q = {2'b00, day[5:4]};
            4'd8:  rd_q = mon[3:0];
            4'd9:  rd_q = {3'b000, mon[4]};
            4'd10: rd_q = year[3:0];
            4'd11: rd_q = year[7:4];
            4'd12: rd_q = {1'b0, dow};
            default: rd_q = 4'h0;
        endcase
    end
endmodule
