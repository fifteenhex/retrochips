// rp5c01.sv - Ricoh RP5C01A / RF5C01A real-time clock with 26 x 4 bits of
// RAM (the Amiga 3000, 4000 and 4000T clock at $DC0000), functional core.
//
// Source: [DS] Ricoh RP/RF5C01A data sheet, EK-086-9804, June 1995, 10 pp.
// (/workspace/files/retrochips-refs/rtc/ricoh_rp5c01a.pdf): p. 1 block
// diagram, p. 2 pins, p. 5 address mapping, p. 6 MODE register, 12/24
// select, leap year counter and reset controller, p. 7 test settings.
// Everything it does not settle is marked UNVERIFIED here and listed in
// doc/rp5c01.md.
//
// ONE CLOCK. The 32.768 kHz oscillator is the enable `osc_en`, true for
// one `clk` per oscillator period.
//
// MAP ([DS] p. 5). A3..A0 select a nibble. Address D is the MODE register
// (Timer EN, Alarm EN, M1 M0) and selects what 0..C are: bank 0 the time,
// bank 1 the alarm (minute, hour, day of week, day), the 12/24 select at A
// and the leap year counter at B, banks 2 and 3 thirteen nibbles of RAM
// each. E (test) and F (reset controller, clocks) are write only and exist
// in every bank. Bits a register does not have read 0. The RAM, the
// alarm registers and the clock all live on the battery.
//
// TIMER EN ([DS] p. 6): 0 stops the seconds counter and everything above
// it; the divider goes on, and a carry that arrives while stopped is held
// (one second at most, UNVERIFIED beyond that) and applied when the bit
// goes 1.
//
// ALARM. The pin ALARM (open drain: `alarm_pull` 1 = pulling low) gives
// the alarm when Alarm EN is set and minute, hour, day of week and day all
// equal their alarm registers, and the 16 Hz and 1 Hz clocks while F D2 /
// D3 are 0 ([DS] p. 6, "16Hz or 1Hz signals are not affected" by Alarm
// EN). UNVERIFIED: no don't-care codes exist in the data sheet so all four
// must match; the alarm is held for as long as they do (the whole minute);
// the duty and phase of the 16 Hz and 1 Hz clocks (here 50 %, low in the
// second half of the period). F D0 written 1 clears every alarm register;
// F D1 holds the divider reset while it is 1 (level; the data sheet does
// not say level or pulse).
//
// ADJ ([DS] p. 2): seconds 00-29 to 00, 30-59 to 00 with a minute carry,
// on the rising edge of the pin (UNVERIFIED: edge, and the divider is not
// touched).
//
// Host port. `pre_load` (one clk) loads the clock from the `pre_*` fields
// (24-hour BCD, whichever way the chip counts) and the leap counter; the
// `t_*` outputs give the clock back. `ram_*` reads or writes the 26 RAM
// nibbles (ram_a 0..12 block 10, 13..25 block 11). Not on this port: the
// alarm registers and the control registers.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module rp5c01 (
    input  var logic       clk,
    input  var logic       rst,        // battery connected / power on; RAM is kept
    input  var logic       osc_en,     // one clk per 32.768 kHz period

    input  var logic       cs1,        // CS (active high)
    input  var logic       cs0_n,      // CS (active low)
    input  var logic       rd,         // RD low (level)
    input  var logic       wr,         // one clk: a write ends now
    input  var logic [3:0] a,
    input  var logic [3:0] din,
    output var logic [3:0] dout,
    output var logic       dout_oe,

    input  var logic       adj,        // ADJ pin
    output var logic       alarm_pull, // ALARM pin, open drain: 1 = pulling low

    input  var logic       pre_load,
    input  var logic [6:0] pre_sec,
    input  var logic [6:0] pre_min,
    input  var logic [5:0] pre_hour,
    input  var logic [2:0] pre_dow,
    input  var logic [5:0] pre_day,
    input  var logic [4:0] pre_mon,
    input  var logic [7:0] pre_year,
    input  var logic [1:0] pre_leap,
    output var logic [7:0] t_sec,
    output var logic [7:0] t_min,
    output var logic [7:0] t_hour,
    output var logic [2:0] t_dow,
    output var logic [7:0] t_day,
    output var logic [7:0] t_mon,
    output var logic [7:0] t_year,
    output var logic [1:0] t_leap,

    input  var logic [4:0] ram_a,
    input  var logic       ram_we,
    input  var logic [3:0] ram_d,
    output var logic [3:0] ram_q,
    output var logic [3:0] test_o      // the TEST register (no function documented)
);
    wire sel   = cs1 && !cs0_n;
    wire wr_do = wr && sel;

    // ---- registers ----------------------------------------------------
    logic [3:0] mode_q;          // Timer EN, Alarm EN, M1, M0
    logic [3:1] f_q;             // F: D3 1 Hz off, D2 16 Hz off, D1 divider reset
    logic [3:0] test_q;
    logic       h24_q;
    logic [1:0] leap_q;
    logic [6:0] a_min;
    logic [5:0] a_hr;
    logic [2:0] a_dow;
    logic [5:0] a_day;
    logic [3:0] ram [26];

    wire       timer_en = mode_q[3];
    wire       alarm_en = mode_q[2];
    wire [1:0] bank     = mode_q[1:0];
    wire       div_rst  = f_q[1];

    assign test_o = test_q;
    assign t_leap = leap_q;

    // ---- divider and the second ---------------------------------------
    logic [14:0] cnt;
    logic        pend;
    wire carry   = osc_en && !div_rst && (cnt == 15'h7FFF);
    wire sec_due = timer_en && (carry || pend);

    always_ff @(posedge clk) begin
        if (rst || pre_load || div_rst) cnt <= 15'd0;
        else if (osc_en)                cnt <= cnt + 15'd1;
        if (rst || pre_load || div_rst) pend <= 1'b0;
        else if (sec_due)               pend <= 1'b0;
        else if (carry)                 pend <= 1'b1;
    end

    // ---- ADJ -----------------------------------------------------------
    logic adj_rise;
    rc_sync u_adj (.clk(clk), .rst(rst), .tick(1'b1), .pin(adj),
                   .level(), .now(), .rise(adj_rise), .fall());

    // ---- the calendar ---------------------------------------------------
    wire in_time = (bank == 2'd0) && (a <= 4'hC);
    wire [3:0] fld = (a == 4'd6) ? 4'd12 : (a > 4'd6) ? a - 4'd1 : a;
    logic [3:0] cal_q;
    logic       ev_year;
    logic [1:0] t_h10;
    logic [3:0] t_h1;

    rc_rtc_cal #(.PM_BIT(1)) u_cal (
        .clk(clk), .rst(rst), .h24(h24_q),
        .sec_inc(sec_due), .adj(adj_rise), .leap(leap_q == 2'd0),
        .wr_en(wr_do && in_time), .wr_f(fld), .wr_d(din),
        .rd_f(fld), .rd_q(cal_q),
        .pre_load(pre_load), .pre_sec(pre_sec), .pre_min(pre_min),
        .pre_hour(pre_hour), .pre_dow(pre_dow), .pre_day(pre_day),
        .pre_mon(pre_mon), .pre_year(pre_year),
        .t_sec(t_sec), .t_min(t_min), .t_hour(t_hour), .t_dow(t_dow),
        .t_day(t_day), .t_mon(t_mon), .t_year(t_year),
        .t_h10(t_h10), .t_h1(t_h1),
        .ev_sec(), .ev_min(), .ev_hour(), .ev_year(ev_year)
    );

    // ---- alarm ---------------------------------------------------------
    wire match = (a_min == t_min[6:0]) && (a_hr == {t_h10, t_h1})
              && (a_dow == t_dow) && (a_day == t_day[5:0]);
    assign alarm_pull = (alarm_en && match)
                     || (!f_q[2] && cnt[10])     // 16 Hz
                     || (!f_q[3] && cnt[14]);    // 1 Hz

    // ---- RAM -----------------------------------------------------------
    wire in_ram = bank[1] && (a <= 4'hC);
    wire [4:0] ridx = bank[0] ? 5'(a) + 5'd13 : 5'(a);

    // ---- writes --------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            mode_q <= 4'b1000;       // UNVERIFIED power-on state: counting, no alarm output, bank 0
            f_q    <= 3'b110;        // both clock outputs off, divider running
            test_q <= 4'h0;
            h24_q  <= 1'b1;
            leap_q <= 2'd0;
            a_min <= 7'h00; a_hr <= 6'h00; a_dow <= 3'd0; a_day <= 6'h00;
        end else begin
            if (pre_load) leap_q <= pre_leap;
            else if (ev_year) leap_q <= leap_q + 2'd1;
            if (wr_do) begin
                if (a == 4'hD) mode_q <= din;
                if (a == 4'hE) test_q <= din;
                if (a == 4'hF) begin
                    f_q <= din[3:1];
                    if (din[0]) begin
                        a_min <= 7'h00; a_hr <= 6'h00; a_dow <= 3'd0; a_day <= 6'h00;
                    end
                end
                if (bank == 2'd1) begin
                    case (a)
                        4'd2: a_min[3:0] <= din;
                        4'd3: a_min[6:4] <= din[2:0];
                        4'd4: a_hr[3:0]  <= din;
                        4'd5: a_hr[5:4]  <= din[1:0];
                        4'd6: a_dow      <= din[2:0];
                        4'd7: a_day[3:0] <= din;
                        4'd8: a_day[5:4] <= din[1:0];
                        4'hA: h24_q      <= din[0];
                        4'hB: leap_q     <= din[1:0];
                        default: ;
                    endcase
                end
            end
        end
        if (wr_do && in_ram) ram[ridx] <= din;
        else if (ram_we && ram_a < 5'd26) ram[ram_a] <= ram_d;
    end

    assign ram_q = (ram_a < 5'd26) ? ram[ram_a] : 4'h0;

    // ---- reads ---------------------------------------------------------
    logic [3:0] alm_q;
    always_comb begin
        case (a)
            4'd2:    alm_q = a_min[3:0];
            4'd3:    alm_q = {1'b0, a_min[6:4]};
            4'd4:    alm_q = a_hr[3:0];
            4'd5:    alm_q = {2'b00, a_hr[5:4]};
            4'd6:    alm_q = {1'b0, a_dow};
            4'd7:    alm_q = a_day[3:0];
            4'd8:    alm_q = {2'b00, a_day[5:4]};
            4'hA:    alm_q = {3'b000, h24_q};
            4'hB:    alm_q = {2'b00, leap_q};
            default: alm_q = 4'h0;
        endcase
    end

    always_comb begin
        dout = 4'h0;
        if (a == 4'hD)           dout = mode_q;
        else if (in_time)        dout = cal_q;
        else if (bank == 2'd1)   dout = alm_q;
        else if (in_ram)         dout = ram[ridx];
    end
    assign dout_oe = sel && rd;
endmodule
