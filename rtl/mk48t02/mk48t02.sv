// mk48t02.sv - Mostek / SGS-Thomson MK48T02 ZEROPOWER/TIMEKEEPER RAM
// (2K x 8 SRAM whose top eight bytes are a clock), functional core.
// Built with ABITS = 13, KICK_START = 0, CAL_CYCLES = 256 it is the
// MK48T08 (8K x 8, the same clock registers at 1FF8..1FFF).
//
// Sources (doc/mk48t02.md has the list and the page numbers):
//   [DS88] SGS-Thomson MK48T02/12(B) data sheet, June 1988, 14 pp.
//   [DS87] Thomson Components-Mostek MK48T02/12/03/13 data sheet, 1987.
//   [AN89] SGS-Thomson Zero Power application notes, Feb 1989 (pages of
//          mk48t02_appnotes_sgs-thomson_1989.pdf): "MK48T02
//          TIMEKEEPER clocked RAM", "TIMEKEEPER calibration (MK48T02)".
//   [T08]  SGS-Thomson MK48T08(B) data sheet, June 1988 (advance data).
// Everything no document settles is marked UNVERIFIED here and listed in
// the doc.
//
// ONE CLOCK. The 32.768 kHz oscillator is the enable `osc_en`, true for
// one `clk` per oscillator period, so the core runs at any FPGA clock.
//
// THE REGISTERS ARE NOT THE COUNTERS ([DS88] p. 2, [AN89] p. 2). The top
// eight bytes are "BiPORT read/write Static RAM memory locations"; "a
// clock control circuit ... once every second, dumps the counters into
// the BiPORT RAM". Here: `treg` holds the bytes the processor sees, the
// counters are separate, and once a second the counters advance and,
// unless the Read or Write bit is set, are copied into `treg`.
//
// CONTROL (7F8, [DS88] p. 5 Figure 5 and text). W (bit 7) and R (bit 6)
// each halt the dump; the clock keeps counting. Clearing W "transfers
// those values [the registers] to the actual TIMEKEEPER counters", and
// "all counters in the 32.768khz to 1 second divider chain start from
// zero as soon as the write bit is released" ([AN89] p. 8). The control
// byte is plain RAM otherwise -- "the calibration data is not refreshed
// with a clock update" -- and "when setting the write bit, data
// contained in the calibration bits will be entered into the calibration
// circuitry" ([AN89] p. 8): here every write of the control byte with
// W set loads the calibration latch (UNVERIFIED: whether only the write
// that sets W does).
//
// ST, KS, FT. The stop bit (7F9 bit 7), kick start (7FB bit 7, MK48T02
// only) and frequency test (7FC bit 6) are set "using the same method
// used to set the clock, using the Write bit" ([DS88] pp. 6-7), so they
// are latched by the same transfer, and the dump writes them back.
// ST = 1 stops the oscillator: nothing counts, nothing is dumped. KS is
// latched and read back and does nothing else (UNVERIFIED: the real
// oscillator may not restart without it; see Gaps). FT = 1 puts a 512 Hz
// square wave on DQ0 of the seconds register when it is read with R
// clear ([DS88] p. 6); the 512 Hz is divider stage 6 and so is not moved
// by calibration, as the data sheet says. "Failure to reset the FT bit
// will result in gross timekeeping errors" ([AN89] p. 8) is not
// modelled (UNVERIFIED).
//
// CALIBRATION ([DS88] p. 5, [T08] p. 8). "Calibration occurs within a 64
// minute cycle. The first 62 minutes in the cycle may, once per minute,
// have one second either shortened or lengthened by 128 oscillator
// cycles" (256 on the MK48T08); a calibration value n modifies the first
// 2n minutes; sign 1 is positive (shortens: "adding count speeds the
// clock up"). Here a 6-bit minute counter counts the 64-minute cycle and
// the modified second is the one in which the seconds counter reads 00
// (UNVERIFIED: which second of the minute, and where the 64-minute cycle
// starts).
//
// CALENDAR ([DS88] pp. 2, 5). BCD: seconds 00-59, minutes 00-59, hours
// 00-23, day 01-07, date 01-31, month 01-12, year 00-99; "Corrections
// for 28, 29 (Leap Year), 30 and 31 day months are made automatically".
// No document gives the leap year rule; the only one a two-digit year
// can carry is "divisible by four", 00 included, which is what this does
// (UNVERIFIED). A count at or above its last value wraps (UNVERIFIED:
// what the part does with a value out of range).
//
// POWER ([DS88] p. 7). `vcc_ok` low is Vcc below VPFD: the part deselects
// itself (no read drives, no write lands) and the clock runs on. On each
// rise of `vcc_ok`, a low `bat_ok` sets the Battery-Not-OK flag: "the
// first write attempted will be blocked. The flag is automatically
// cleared after first write".
//
// BUS. Here a plain port: `cs` (E low), `oe` (G low), `we` (W low) are
// levels; `wr` is one clk, the instant a write ends, with `addr` and
// `din`. A read is synchronous: `dout` is the byte at the `addr` of the
// clock before. The asynchronous E/G/W cycle is mk48t02_bus.sv.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mk48t02 #(
    parameter int ABITS      = 11,    // 11: MK48T02 (2K); 13: MK48T08 (8K)
    parameter bit KICK_START = 1'b1,  // hours bit 7 is KS (MK48T02); unused on the MK48T08
    parameter int CAL_CYCLES = 128    // cycles a calibrated second gains or loses
) (
    input  var logic             clk,
    input  var logic             rst,      // battery connected; synchronous
    input  var logic             osc_en,   // one clk per 32.768 kHz period

    input  var logic             vcc_ok,   // Vcc above VPFD (the voltage monitor)
    input  var logic             bat_ok,   // battery above its threshold

    input  var logic             cs,       // E low (level)
    input  var logic             oe,       // G low (level)
    input  var logic             we,       // W low (level)
    input  var logic             wr,       // one clk: a write ends now
    input  var logic [ABITS-1:0] addr,
    input  var logic [7:0]       din,
    output var logic [7:0]       dout,
    output var logic             dout_oe
);
    localparam int RAMSZ = (1 << ABITS) - 8;
    localparam logic [15:0] SEC_LAST = 16'd32767;
    localparam logic [15:0] CAL      = 16'(CAL_CYCLES);

    // ---- storage -------------------------------------------------------
    logic [7:0] mem [RAMSZ];   // the SRAM below the clock (no reset)
    logic [7:0] ctrl;          // 7F8: W R S cal4..0 (plain RAM)
    logic [7:0] treg [1:7];    // 7F9..7FF as the processor sees them

    // ---- the counters --------------------------------------------------
    logic [6:0] sec, min;
    logic [5:0] hour, date;
    logic [2:0] day;
    logic [4:0] month;
    logic [7:0] year;
    logic       st_l, ks_l, ft_l;   // stop, kick start, frequency test
    logic       pend;               // a dump the Read bit held off
    logic [5:0] cal_l;              // sign, value: the calibration circuit
    logic [15:0] div;               // oscillator periods into this second
    logic [5:0] calmin;             // minute in the 64-minute cycle
    logic       bok;                // Battery-Not-OK: block the next write
    logic       vcc_q;

    // ---- decode --------------------------------------------------------
    wire        top_w = &addr[ABITS-1:3];
    wire [2:0]  idx_w = addr[2:0];
    wire        wr_ok = wr && vcc_ok;
    wire        wr_go = wr_ok && !bok;
    wire        w_rel = wr_go && top_w && (idx_w == 3'd0) && ctrl[7] && !din[7];

    // ---- one second ----------------------------------------------------
    wire        cal_on  = (cal_l[4:0] != 5'd0) && (calmin < {cal_l[4:0], 1'b0}) &&
                          (sec == 7'h00);
    wire [15:0] last    = !cal_on ? SEC_LAST : cal_l[5] ? SEC_LAST - CAL : SEC_LAST + CAL;
    wire        run     = osc_en && !st_l;
    wire        sec_end = run && (div >= last);

    function automatic logic [7:0] bcd_inc(input logic [7:0] v);
        bcd_inc = (v[3:0] >= 4'd9) ? {v[7:4] + 4'd1, 4'd0} : v + 8'd1;
    endfunction

    // leap: year divisible by four (tens even: 0, 4, 8; tens odd: 2, 6)
    wire leap = year[4] ? (year[3:0] == 4'd2 || year[3:0] == 4'd6)
                        : (year[3:0] == 4'd0 || year[3:0] == 4'd4 || year[3:0] == 4'd8);
    logic [5:0] mlen;
    always_comb begin
        unique case (month)
            5'h02:                         mlen = leap ? 6'h29 : 6'h28;
            5'h04, 5'h06, 5'h09, 5'h11:   mlen = 6'h30;
            default:                       mlen = 6'h31;
        endcase
    end

    // the counters one second on
    logic [6:0] n_sec, n_min;
    logic [5:0] n_hour, n_date;
    logic [2:0] n_day;
    logic [4:0] n_month;
    logic [7:0] n_year;
    logic       c_min;
    always_comb begin
        n_sec = sec; n_min = min; n_hour = hour; n_day = day;
        n_date = date; n_month = month; n_year = year; c_min = 1'b0;
        if (sec >= 7'h59) begin
            n_sec = 7'h00; c_min = 1'b1;
            if (min >= 7'h59) begin
                n_min = 7'h00;
                if (hour >= 6'h23) begin
                    n_hour = 6'h00;
                    n_day  = (day >= 3'd7) ? 3'd1 : day + 3'd1;
                    if (date >= mlen) begin
                        n_date = 6'h01;
                        if (month >= 5'h12) begin
                            n_month = 5'h01;
                            n_year  = (year >= 8'h99) ? 8'h00 : bcd_inc(year);
                        end else
                            n_month = 5'(bcd_inc({3'b0, month}));
                    end else
                        n_date = 6'(bcd_inc({2'b0, date}));
                end else
                    n_hour = 6'(bcd_inc({2'b0, hour}));
            end else
                n_min = 7'(bcd_inc({1'b0, min}));
        end else
            n_sec = 7'(bcd_inc({1'b0, sec}));
    end

    wire ks_v = KICK_START ? ks_l : 1'b0;

    always_ff @(posedge clk) begin
        if (rst) begin
            ctrl <= '0;
            for (int i = 1; i < 8; i++) treg[i] <= '0;
            sec <= '0; min <= '0; hour <= '0; day <= '0;
            date <= '0; month <= '0; year <= '0;
            st_l <= 1'b0; ks_l <= 1'b0; ft_l <= 1'b0; cal_l <= '0;
            div <= '0; calmin <= '0; bok <= 1'b0; vcc_q <= 1'b0; pend <= 1'b0;
        end else begin
            vcc_q <= vcc_ok;
            if (vcc_ok && !vcc_q) bok <= !bat_ok;
            else if (wr_ok && bok) bok <= 1'b0;   // the blocked write

            // the clock: count, and dump unless halted
            if (run) div <= sec_end ? 16'd0 : div + 16'd1;
            if (sec_end) begin
                sec <= n_sec; min <= n_min; hour <= n_hour; day <= n_day;
                date <= n_date; month <= n_month; year <= n_year;
                if (c_min) calmin <= calmin + 6'd1;
                // ST is always 0 here: a stopped oscillator dumps nothing
                // A dump the Read bit holds off is made when R is
                // cleared (below): "When the READ bit is reset to 0, the
                // registers are updated within a second" ([DS88] p. 5).
                if (ctrl[6] && !ctrl[7]) pend <= 1'b1;
                if (!ctrl[7] && !ctrl[6]) begin
                    treg[1] <= {1'b0, n_sec};
                    treg[2] <= {1'b0, n_min};
                    treg[3] <= {ks_v, 1'b0, n_hour};
                    treg[4] <= {1'b0, ft_l, 3'b000, n_day};
                    treg[5] <= {2'b00, n_date};
                    treg[6] <= {3'b000, n_month};
                    treg[7] <= n_year;
                end
            end

            // the processor: a write lands after the clock's own update
            if (wr_go && top_w) begin
                if (idx_w == 3'd0) begin
                    ctrl <= din;
                    if (din[7]) cal_l <= din[5:0];
                    // R released with a second gone by while it was set:
                    // the registers are updated now, not at the next
                    // second -- which a reader that holds R for most of
                    // each second would never see (167Bug's MPU clock
                    // measurement, docs/mk48t02.md: UNVERIFIED)
                    if (ctrl[6] && !din[6] && !din[7] && pend && !sec_end) begin
                        treg[1] <= {1'b0, sec};
                        treg[2] <= {1'b0, min};
                        treg[3] <= {ks_v, 1'b0, hour};
                        treg[4] <= {1'b0, ft_l, 3'b000, day};
                        treg[5] <= {2'b00, date};
                        treg[6] <= {3'b000, month};
                        treg[7] <= year;
                    end
                    if (!din[6]) pend <= 1'b0;
                end else
                    treg[idx_w] <= din;
            end
            // releasing W loads the counters from the registers and
            // restarts the divider chain
            if (w_rel) begin
                sec <= treg[1][6:0]; st_l <= treg[1][7];
                min <= treg[2][6:0];
                hour <= treg[3][5:0]; ks_l <= treg[3][7];
                day <= treg[4][2:0]; ft_l <= treg[4][6];
                date <= treg[5][5:0];
                month <= treg[6][4:0];
                year <= treg[7];
                div <= '0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (wr_go && !top_w) mem[addr] <= din;
    end

    // ---- read: synchronous ---------------------------------------------
    logic [7:0]       mem_q;
    logic [ABITS-1:0] a_q;
    always_ff @(posedge clk) begin
        mem_q <= mem[addr];
        a_q   <= addr;
    end
    wire       top_r = &a_q[ABITS-1:3];
    wire [2:0] idx_r = a_q[2:0];
    always_comb begin
        if (!top_r)                        dout = mem_q;
        else if (idx_r == 3'd0)            dout = ctrl;
        else if (idx_r == 3'd1 && ft_l && !ctrl[6])
                                           dout = {treg[1][7:1], div[5]};
        else                               dout = treg[idx_r];
    end
    assign dout_oe = cs && oe && !we && vcc_ok;
endmodule

`default_nettype wire
