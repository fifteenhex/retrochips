// mc146818.sv - Motorola MC146818 real-time clock plus RAM, functional core.
//
// Source: Motorola data sheet ADI-856-R1 (1983 8-Bit Microprocessor and
// Peripheral Data book, pp. 3-699..3-718). Page numbers below are the
// book's printed ones. Everything the document does not settle is
// marked UNVERIFIED here and listed in doc/mc146818.md.
//
// ONE CLOCK. The time base is the enable `osc_en`, true for one `clk` per
// OSC1 period, so the core runs at any FPGA clock faster than OSC1.
//
// BUS. The multiplexed AS/DS cycle and its MOTEL decoding live in
// mc146818_bus.sv. Here the bus is a plain port: `cs` says the chip is
// being accessed at `addr` (a level, held for the whole data phase), and
// `acc` (one clk, with `cs`) is the instant the access completes -- the
// trailing edge of DS or of /RD or /WR. A read's side effects (clearing
// register C, setting VRT) and a write's store happen on `acc`. `dout`
// is combinational from `addr` whether or not `cs` is set, so a host can
// look without side effects.
//
// TWO RESETS. `rst` is power-on (the battery going in): everything to a
// defined state, which the real part does not have. `reset_n` is the
// RESET pin, which the data sheet says leaves the clock, calendar and
// RAM alone and clears only PIE, AIE, UIE, SQWE, PF, AF, UF and IRQF;
// while it is low the part is not accessible (p. 3-708/9).
//
// THE DIVIDER (p. 3-711/2, Tables 4 and 5). 22 binary stages from a
// 4.194304 MHz (2^22 Hz) time base to 1 Hz. The 1.048576 MHz and
// 32.768 kHz time bases bypass the first 2 and 7 stages, so here `div`
// is one 22-bit count advanced by 1, 4 or 128 per OSC1 period; bit k is
// then a square wave of 2^(21-k) Hz on every time base, and bit 21 is the
// 1 Hz output. DV2..0 = 11x holds the divider reset (all zero).
//
// THE UPDATE CYCLE (p. 3-713, Table 6, Figure 16). The divider reset is
// released at a count of zero and "the first update cycle begins
// one-half second later", so the update begins as bit 21 rises (count
// 2^21). UIP rises tBUC = 244 us before it: 2^10 counts of 2^22 Hz,
// 244.14 us. The update takes tUC = 248 us at the two fast time bases
// and 1984 us at 32.768 kHz; both are 65 periods of the clock after the
// bypassed stages, capped at 262.144 kHz (65 x 3.815 us = 248.0 us,
// 65 x 30.52 us = 1983.6 us), which is how it is counted here
// (UNVERIFIED: the data sheet gives the times, not the count). The time
// bytes advance, UF and AF set and UIP falls together at its end.
//
// PERIODIC INTERRUPT AND SQW (Table 5). RS3..0 = n picks tap n+5 of the
// divider (RS = 1 is 32.768 kHz on the fast time bases); on 32.768 kHz,
// RS = 1 and 2 give 256 Hz and 128 Hz, the taps RS = 8 and 9 pick. SQW
// is the tap itself. PF sets on its RISING edge, which puts the update
// cycle half way between two periodic flags as Figure 16 draws it and
// the first flag tPI/2 after the divider leaves reset (UNVERIFIED: the
// data sheet says only "a particular edge").
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc146818 (
    input  var logic       clk,
    input  var logic       rst,      // power-on, synchronous, active high
    input  var logic       osc_en,   // one clk per OSC1 period
    input  var logic       osc1,     // OSC1 level, for CKOUT = OSC1 only

    input  var logic       reset_n,  // RESET pin, synchronised
    input  var logic       ps,       // PS pin, synchronised
    input  var logic       ckfs,     // CKFS pin

    // processor bus (see mc146818_bus.sv for the real cycle)
    input  var logic       cs,       // being accessed at addr (level)
    input  var logic       acc,      // the access completes now (one clk)
    input  var logic       rw,       // 1 = read
    input  var logic [5:0] addr,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,  // this chip is driving AD7..AD0

    output var logic       irq_pull, // 1 = pulling /IRQ low (open drain)
    output var logic       sqw,
    output var logic       ckout
);
    // ---- the 64 bytes (Figure 15, p. 3-710) ----------------------------
    // 0 seconds, 1 seconds alarm, 2 minutes, 3 minutes alarm, 4 hours,
    // 5 hours alarm, 6 day of week, 7 date, 8 month, 9 year, A..D the
    // registers, 0E..3F user RAM.
    localparam logic [5:0] R_SEC = 6'h00, R_A = 6'h0A, R_B = 6'h0B,
                           R_C = 6'h0C, R_D = 6'h0D;

    logic [7:0] tm [10];       // seconds .. year
    logic [7:0] ram [50];      // 0x0E..0x3F, not reset (no defined state)
    logic [6:0] reg_a;         // DV2..0, RS3..0 (bit 7 is UIP)
    logic [7:0] reg_b;         // SET PIE AIE UIE SQWE DM 24/12 DSE
    logic [2:0] flags, pend;   // PF AF UF, and those held during a C read
    logic       vrt;

    wire [2:0] dv   = reg_a[6:4];
    wire [3:0] rsel = reg_a[3:0];
    wire set  = reg_b[7], pie = reg_b[6], aie = reg_b[5], uie = reg_b[4];
    wire sqwe = reg_b[3], bin = reg_b[2], h24 = reg_b[1], dse = reg_b[0];

    // ---- divider (Table 4) ---------------------------------------------
    logic [21:0] div;
    wire        dv_run = (dv == 3'b000) || (dv == 3'b001) || (dv == 3'b010);
    wire        dv_rst = (dv[2:1] == 2'b11);
    wire [21:0] dinc   = (dv == 3'b000) ? 22'd1 : (dv == 3'b001) ? 22'd4 : 22'd128;
    wire [21:0] div_n  = div + dinc;
    wire        adv    = osc_en && dv_run;

    // Table 5's taps. 4'd0 = none.
    logic [4:0] tap;
    always_comb begin
        if (dv == 3'b010 && (rsel == 4'd1 || rsel == 4'd2))
            tap = {1'b0, rsel} + 5'd12;
        else
            tap = {1'b0, rsel} + 5'd5;
    end
    wire tap_now  = div[tap];
    wire tap_rise = adv && (rsel != 4'd0) && !div[tap] && div_n[tap];

    // update timing
    localparam logic [6:0] UC_LAST = 7'd64;   // 65 update clocks: 0..64
    wire sec_edge = adv && !div[21] && div_n[21];
    wire pre_edge = adv && (div[21:10] == 12'h7FE) && (div_n[21:10] == 12'h7FF);
    wire uclk     = adv && (div_n[21:4] != div[21:4]);   // <= 262.144 kHz
    logic       upd, uip_pre;
    logic [6:0] ucnt;
    wire        upd_end = upd && uclk && (ucnt == UC_LAST);
    wire        uip     = uip_pre || upd;

    // ---- bus decode ------------------------------------------------------
    wire live  = reset_n;                 // not accessible while RESET is low
    wire wr    = live && cs && acc && !rw;
    wire rd    = live && cs && acc && rw;
    wire rd_c  = live && cs && rw && (addr == R_C);     // a C read in progress
    wire tbyte = (addr < 6'd10);
    // SET written now: stops an update on this very clock
    wire set_now = wr && (addr == R_B) && din[7];

    // ---- calendar arithmetic (Table 3, p. 3-710) ---------------------------
    function automatic logic [7:0] incv(input logic [7:0] v, input logic b);
        if (b) incv = v + 8'd1;
        else if (v[3:0] == 4'd9) incv = {v[7:4] + 4'd1, 4'd0};
        else incv = {v[7:4], v[3:0] + 4'd1};
    endfunction
    // a constant in the current data mode: its binary and BCD spellings
    function automatic logic [7:0] k(input logic [7:0] vbin, input logic [7:0] vbcd,
                                     input logic b);
        k = b ? vbin : vbcd;
    endfunction
    function automatic logic [6:0] bcd2bin(input logic [7:0] v);
        bcd2bin = {3'b0, v[7:4]} * 7'd10 + {3'b0, v[3:0]};
    endfunction

    wire [7:0] sec = tm[0], min = tm[2], hr = tm[4], dow = tm[6];
    wire [7:0] date = tm[7], mon = tm[8], yr = tm[9];
    wire [6:0] mon_b = bin ? mon[6:0] : bcd2bin(mon);
    // UNVERIFIED: a leap year is one divisible by four. In BCD,
    // 10 = 2 (mod 4), so the year mod 4 is (2 x tens + ones) mod 4.
    wire [1:0] yr_m4 = bin ? yr[1:0] : yr[1:0] + {yr[4], 1'b0};
    wire       leap  = (yr_m4 == 2'd0);
    logic [7:0] dim;
    always_comb begin
        case (mon_b)
            7'd2:                      dim = leap ? k(8'd29, 8'h29, bin) : k(8'd28, 8'h28, bin);
            7'd4, 7'd6, 7'd9, 7'd11:   dim = k(8'd30, 8'h30, bin);
            default:                   dim = k(8'd31, 8'h31, bin);
        endcase
    end

    wire s_wrap = (sec == k(8'd59, 8'h59, bin));
    wire m_wrap = (min == k(8'd59, 8'h59, bin));
    wire h_c    = s_wrap && m_wrap;               // the hour advances
    // DSE (p. 3-714): last Sunday in April, 1:59:59 AM -> 3:00:00 AM;
    // last Sunday in October, 1:59:59 AM -> 1:00:00 AM the first time.
    wire sunday = (dow == 8'd1);
    wire one_am = (hr == 8'h01);                  // 1 AM in either format
    wire dst_fwd = dse && h_c && one_am && sunday && (mon == k(8'd4, 8'h4, bin)) &&
                   (date >= k(8'd24, 8'h24, bin));
    wire dst_back = dse && h_c && one_am && sunday && (mon == k(8'd10, 8'h10, bin)) &&
                    (date >= k(8'd25, 8'h25, bin));
    logic dst_done;   // the October hour has been repeated once today

    wire [6:0] h12  = bin ? 7'd12 : 7'h12;
    wire [6:0] h11  = bin ? 7'd11 : 7'h11;
    wire [7:0] hinc = incv({1'b0, hr[6:0]}, bin);   // bit 7 stays 0 for 1..11
    logic [7:0] hr_n;
    logic       d_c;  // the day advances
    always_comb begin
        d_c = 1'b0;
        if (h24) begin
            if (hr == k(8'd23, 8'h23, bin)) begin hr_n = 8'd0; d_c = h_c; end
            else hr_n = incv(hr, bin);
        end else begin
            // {PM, 1..12}: 11 -> 12 flips AM/PM; 12 -> 1 keeps it
            if (hr[6:0] == h12) hr_n = {hr[7], 7'd1};
            else if (hr[6:0] == h11) begin
                hr_n = {!hr[7], h12};
                d_c  = h_c && hr[7];
            end else hr_n = {hr[7], 7'd0} | hinc;
        end
        if (!h_c) hr_n = hr;
        if (dst_fwd) hr_n = 8'h03;
        if (dst_back && !dst_done) hr_n = 8'h01;
    end

    wire       dt_wrap = (date == dim);
    wire       mo_wrap = (mon == k(8'd12, 8'h12, bin));
    wire [7:0] sec_n  = s_wrap ? 8'd0 : incv(sec, bin);
    wire [7:0] min_n  = !s_wrap ? min : m_wrap ? 8'd0 : incv(min, bin);
    wire [7:0] dow_n  = !d_c ? dow : (dow == 8'd7) ? 8'd1 : incv(dow, bin);
    wire [7:0] date_n = !d_c ? date : dt_wrap ? 8'd1 : incv(date, bin);
    wire       mo_c   = d_c && dt_wrap;
    wire [7:0] mon_n  = !mo_c ? mon : mo_wrap ? 8'd1 : incv(mon, bin);
    wire [7:0] yr_n   = !(mo_c && mo_wrap) ? yr :
                        (yr == k(8'd99, 8'h99, bin)) ? 8'd0 : incv(yr, bin);

    // alarm (p. 3-711): each of the three matches, or is 11xxxxxx
    function automatic logic amatch(input logic [7:0] a, input logic [7:0] t);
        amatch = (a[7:6] == 2'b11) || (a == t);
    endfunction
    wire alarm = amatch(tm[1], sec_n) && amatch(tm[3], min_n) &&
                 amatch(tm[5], hr_n);

    // ---- flags (register C, p. 3-711 and 3-714) ----------------------------
    wire       ev_pf = tap_rise;
    wire       ev_uf = upd_end && !set && !set_now;
    wire       ev_af = upd_end && !set && !set_now && alarm;
    wire [2:0] ev    = {ev_pf, ev_af, ev_uf};
    wire       irqf  = |(flags & {pie, aie, uie});

    always_ff @(posedge clk) begin
        if (rst) begin
            div <= '0; reg_a <= '0; reg_b <= '0; flags <= '0; pend <= '0;
            vrt <= 1'b0; upd <= 1'b0; uip_pre <= 1'b0; ucnt <= '0;
            dst_done <= 1'b0;
            for (int i = 0; i < 10; i++) tm[i] <= '0;
        end else begin
            // divider
            // held reset by the bits themselves, not on a time-base edge
            if (dv_rst) div <= '0;
            else if (adv) div <= div_n;

            // update cycle
            if (set || set_now || !dv_run) begin
                upd <= 1'b0; uip_pre <= 1'b0;
            end else begin
                if (pre_edge) uip_pre <= 1'b1;
                if (sec_edge) begin
                    uip_pre <= 1'b0; upd <= 1'b1; ucnt <= '0;
                end else if (upd && uclk) begin
                    ucnt <= ucnt + 7'd1;
                    if (upd_end) upd <= 1'b0;
                end
            end
            if (upd_end && !set && !set_now) begin
                tm[0] <= sec_n; tm[2] <= min_n; tm[4] <= hr_n;
                tm[6] <= dow_n; tm[7] <= date_n; tm[8] <= mon_n; tm[9] <= yr_n;
                // set by the repeated hour, cleared by the next hour that
                // is not repeated (the second 1:59:59 going on to 2:00)
                if (dst_back) dst_done <= !dst_done;
                else if (h_c) dst_done <= 1'b0;
            end

            // register C, double latched: while a read of C is in
            // progress new events wait in `pend`, and the read clears only
            // what it showed.
            if (!reset_n) begin
                flags <= '0; pend <= '0;
            end else if (rd_c && acc) begin
                flags <= pend | ev; pend <= '0;
            end else if (rd_c) begin
                pend <= pend | ev;
            end else begin
                flags <= flags | pend | ev; pend <= '0;
            end

            // register D: PS low clears VRT, a read of D sets it
            if (!ps) vrt <= 1'b0;
            else if (rd && addr == R_D) vrt <= 1'b1;

            // writes
            if (wr) begin
                if (tbyte) begin
                    if (!upd) tm[addr[3:0]] <= (addr == R_SEC) ? {1'b0, din[6:0]} : din;
                end else if (addr == R_A) begin
                    reg_a <= din[6:0];
                end else if (addr == R_B) begin
                    reg_b <= din;
                    // "the SET bit going high clears the UIE bit"
                    if (din[7] && !set) reg_b[4] <= 1'b0;
                end
            end

            // the RESET pin (p. 3-708/9)
            if (!reset_n) begin
                reg_b[6] <= 1'b0; reg_b[5] <= 1'b0; reg_b[4] <= 1'b0;
                reg_b[3] <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (wr && addr >= 6'h0E)
            ram[addr - 6'h0E] <= din;
    end

    // ---- read path ---------------------------------------------------------
    always_comb begin
        if (tbyte)
            // switched off the bus during the update: the data sheet says
            // "undefined"; this model reads all ones (UNVERIFIED)
            dout = upd ? 8'hFF : tm[addr[3:0]];
        else case (addr)
            R_A:     dout = {uip, reg_a};
            R_B:     dout = reg_b;
            R_C:     dout = {irqf, flags, 4'b0000};
            R_D:     dout = {vrt, 7'b0};
            default: dout = ram[addr - 6'h0E];
        endcase
    end
    assign dout_oe = live && cs && rw;

    // ---- pins ------------------------------------------------------------
    assign irq_pull = irqf;
    assign sqw      = sqwe && (rsel != 4'd0) && tap_now;

    // CKOUT (Table 2): OSC1 itself with CKFS high, OSC1 / 4 with it low
    logic [1:0] ckq;
    always_ff @(posedge clk) begin
        if (rst) ckq <= '0;
        else if (osc_en) ckq <= ckq + 2'd1;
    end
    assign ckout = ckfs ? osc1 : ckq[1];
endmodule

`default_nettype wire
