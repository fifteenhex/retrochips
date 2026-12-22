// wd1772.sv - Western Digital WD1772 (and WD1770) floppy disk controller.
//
// Source: "WD1770/1772 5 1/4 inch Floppy Disk Controller/Formatter",
// Western Digital 1984 Storage Management Products handbook, pp. 43-66,
// and the WD1770/72/73 Family Application Notes, pp. 71-72 (doc/wd1772.md
// gives the page for every rule and lists what is modelled without one).
//
// One clock. `tick` is one period of the part's CLK pin (8 MHz, p. 44);
// every disk-side time is counted in ticks: a half bit cell is 16 ticks in
// MFM and 32 in FM (250 and 125 kbit/s, p. 43), a byte 16 half cells.
//
// HOST PORT. `addr` selects the register (p. 47: 0 status/command,
// 1 track, 2 sector, 3 data). `rd` is a read cycle in progress (a level:
// `dout` is the register at `addr`, `dout_oe` = `rd`); `rd_end` is the
// clock its /CS rises, when the read's side effects happen (p. 61, "DRQ
// and INTRQ reset are from rising edge (lagging) of RE"). `wr_begin` is the
// clock a write cycle's /CS falls (p. 61: "resets are from falling edge
// (leading) of WE"), `wr_end` the clock it rises, with `din` the data
// held while it was low (TDS 150 ns before, TDH 0 after the rise). The
// bus layer (wd1772_bus.sv) makes all four from the pins.
//
// DRIVE PORT. Inputs are the pin levels (`*_n` active low), taken through
// rc_sync at the tick rate. Outputs are levels: STEP, DIRC, MO, WG, WD.
//
// The disk side is three engines: the data separator and address mark
// detector (`reader`), the encoder with write precompensation (`writer`)
// and the command sequencer that the flowcharts of pp. 49-57 describe.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd1772 #(
    // stepping rates (p. 48): the WD1772's 2/3/5/6 ms, or the WD1770's
    // 6/12/20/30 ms. Nothing else differs (p. 71, "Follow on devices").
    parameter bit WD1770 = 1'b0
) (
    input  var logic       clk,
    input  var logic       rst,        // /MR asserted
    input  var logic       tick,       // one CLK pin period

    input  var logic [1:0] addr,
    input  var logic       rd,
    input  var logic       rd_end,
    input  var logic       wr_begin,
    input  var logic       wr_end,
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,
    output var logic       drq,
    output var logic       intrq,

    input  var logic       rd_n,       // RD: raw read pulses
    input  var logic       ip_n,       // IP: index
    input  var logic       tr00_n,     // TR00
    input  var logic       wprt_n,     // WPRT
    input  var logic       dden_n,     // DDEN: 0 = MFM
    output var logic       step,
    output var logic       dirc,
    output var logic       mo,
    output var logic       wg,
    output var logic       wd
);
    // ---- pins ------------------------------------------------------------
    logic rd_lv, rd_fall, ip_lv, ip_fall, tr00_lv, wprt_lv, dden_lv;
    /* verilator lint_off PINCONNECTEMPTY */
    rc_sync s_rd   (.clk, .rst, .tick, .pin(rd_n),   .level(rd_lv),   .now(), .rise(), .fall(rd_fall));
    rc_sync s_ip   (.clk, .rst, .tick, .pin(ip_n),   .level(ip_lv),   .now(), .rise(), .fall(ip_fall));
    rc_sync s_tr00 (.clk, .rst, .tick, .pin(tr00_n), .level(tr00_lv), .now(), .rise(), .fall());
    rc_sync s_wprt (.clk, .rst, .tick, .pin(wprt_n), .level(wprt_lv), .now(), .rise(), .fall());
    rc_sync s_dden (.clk, .rst, .tick, .pin(dden_n), .level(dden_lv), .now(), .rise(), .fall());
    /* verilator lint_on PINCONNECTEMPTY */
    wire unused_rd_lv = rd_lv;
    wire mfm   = !dden_lv;                         // p. 44: DDEN = 0 is MFM
    wire at_t0 = !tr00_lv;
    wire index = !ip_lv;
    wire wprot = !wprt_lv;
    wire idx   = ip_fall;                          // leading edge of an index pulse
    wire [5:0] hc = mfm ? 6'd16 : 6'd32;           // half cell in ticks

    function automatic logic [15:0] crc_byte(input logic [15:0] c, input logic [7:0] b);
        // CRC-CCITT, G(x) = x^16 + x^12 + x^5 + 1, MSB first (p. 45)
        logic [15:0] r;
        r = c;
        for (int i = 7; i >= 0; i--)
            r = {r[14:0], 1'b0} ^ ((r[15] ^ b[i]) ? 16'h1021 : 16'h0000);
        crc_byte = r;
    endfunction

    // ---- reader: data separator, address mark detector, byte assembly -----
    //
    // The separator is "a ring shift register and data window detection
    // logic" (p. 46) and nothing more is documented. Here a window counter
    // runs a half cell at a time; a read pulse marks its window as a one
    // and pulls the window halfway towards centring on the pulse.
    logic [5:0]  wc;
    logic        win1;
    logic [15:0] rsh;
    logic [3:0]  bitcnt;
    logic [15:0] rcrc;
    logic        r_a1;          // the last byte was an A1 sync
    logic        rb_v, rb_am, rb_crc0, rb_after_a1;
    logic        am_en;         // the mark detector may resynchronise
    logic [7:0]  rb;

    wire        hb     = win1;
    wire [15:0] rnew   = {rsh[14:0], hb};
    // a raw word is clock, data, clock, data ... from bit 15
    function automatic logic [7:0] cells(input logic [15:0] r, input logic clock);
        logic [7:0] o;
        for (int i = 0; i < 8; i++) o[i] = clock ? r[2 * i + 1] : r[2 * i];
        cells = o;
    endfunction
    wire [7:0] rnd = cells(rnew, 1'b0);
    wire [7:0] rnc = cells(rnew, 1'b1);
    // MFM: A1 and C2 with a missing clock (p. 55 footnotes). FM: a byte
    // with clock C7 (F8..FB, FE) or D7 (FC) (pp. 55, 57).
    wire r_sync_a1 = mfm && (rnew == 16'h4489);
    wire r_sync_c2 = mfm && (rnew == 16'h5224);
    wire r_fm_mark = !mfm && (((rnc == 8'hC7) && ((rnd[7:2] == 6'b111110) || (rnd == 8'hFE)))
                              || ((rnc == 8'hD7) && (rnd == 8'hFC)));
    // Off inside a field the sequencer is reading: 5224 can appear in MFM
    // data at the other cell phase, and a resync there would misframe
    // every byte after it.
    wire r_mark = am_en && (r_sync_a1 || r_sync_c2 || r_fm_mark);
    wire [15:0] rcrc_next = (r_mark && r_sync_a1 && !r_a1) ? crc_byte(16'hFFFF, rnd)
                          : (r_mark && r_fm_mark)          ? crc_byte(16'hFFFF, rnd)
                          :                        crc_byte(rcrc, rnd);

    always_ff @(posedge clk) begin
        rb_v <= 1'b0;
        if (rst) begin
            wc <= '0; win1 <= 1'b0; rsh <= '0; bitcnt <= '0;
            rcrc <= 16'hFFFF; r_a1 <= 1'b0;
            rb <= '0; rb_am <= 1'b0; rb_crc0 <= 1'b0; rb_after_a1 <= 1'b0;
        end else if (tick) begin
            if (rd_fall) begin
                win1 <= 1'b1;
                // halfway to centring: p -> (p + hc/2) / 2, then the tick
                wc <= 6'(({1'b0, wc} + {2'b0, hc[5:1]}) >> 1) + 6'd1;
            end else if (wc >= hc - 6'd1) begin
                wc <= '0;
                win1 <= 1'b0;
                rsh <= rnew;
                bitcnt <= bitcnt + 4'd1;
                if (r_mark || bitcnt == 4'd15) begin
                    bitcnt <= '0;
                    rb_v <= 1'b1;
                    rb <= rnd;
                    rb_am <= r_mark;
                    rb_after_a1 <= r_a1;
                    rb_crc0 <= (rcrc_next == 16'h0000);
                    rcrc <= rcrc_next;
                    r_a1 <= r_mark && r_sync_a1;
                end
            end else
                wc <= wc + 6'd1;
        end
    end

    // ---- writer: encoder, write precompensation, WG and WD -------------------
    localparam logic [2:0] K_DATA = 3'd0, K_A1 = 3'd1, K_C2 = 3'd2, K_C7 = 3'd3,
                           K_D7 = 3'd4, K_CRC1 = 3'd5, K_CRC2 = 3'd6;
    logic        w_act;         // shifting raw half cells
    logic [5:0]  wt;            // tick within the half cell
    logic [15:0] wraw;
    logic [3:0]  wpos;
    logic        wprev;         // last data bit encoded (a new write starts after a 0)
    logic        w_a1;          // last byte loaded was an A1
    logic [15:0] wcrc;
    logic [7:0]  wnext;         // the byte after the one being shifted, filled
                                // on w_need, as that byte's last half cell begins
    logic [2:0]  wnkind;
    logic        wnstop;        // ... or the end of the write
    logic        w_start, w_need;
    logic [6:0]  pipe, pclk;    // output pipeline: [0] newest, [3] being written
    logic        w_out;         // the output stage is running
    logic [2:0]  w_drain;
    logic [1:0]  w_rise;
    logic        w_pre;         // precompensation enabled for this write

    function automatic logic [15:0] mfm_enc(input logic [7:0] d, input logic p);
        logic [15:0] r;
        logic        q;
        q = p;
        for (int i = 7; i >= 0; i--) begin
            r[2 * i + 1] = !q && !d[i];
            r[2 * i]     = d[i];
            q = d[i];
        end
        mfm_enc = r;
    endfunction
    function automatic logic [15:0] fm_enc(input logic [7:0] d, input logic [7:0] c);
        logic [15:0] r;
        for (int i = 7; i >= 0; i--) begin
            r[2 * i + 1] = c[i];
            r[2 * i]     = d[i];
        end
        fm_enc = r;
    endfunction

    // the byte the next load puts on the disk, and its encoding
    wire [7:0] wbyte = (wnkind == K_A1)   ? 8'hA1
                     : (wnkind == K_C2)   ? 8'hC2
                     : (wnkind == K_CRC1) ? wcrc[15:8]
                     : (wnkind == K_CRC2) ? wcrc[7:0]
                     :                      wnext;
    wire [15:0] wenc = (wnkind == K_A1) ? 16'h4489
                     : (wnkind == K_C2) ? 16'h5224
                     : mfm              ? mfm_enc(wbyte, wprev && !w_start)
                     : (wnkind == K_C7) ? fm_enc(wbyte, 8'hC7)
                     : (wnkind == K_D7) ? fm_enc(wbyte, 8'hD7)
                     :                    fm_enc(wbyte, 8'hFF);
    wire [15:0] wcrc_next = (wnkind == K_A1) ? (w_a1 ? crc_byte(wcrc, 8'hA1) : crc_byte(16'hFFFF, 8'hA1))
                          : (wnkind == K_C7) ? crc_byte(16'hFFFF, wbyte)
                          : (wnkind == K_CRC1) ? wcrc
                          : crc_byte(wcrc, wbyte);
    wire hc_end = tick && (wt == hc - 6'd1);

    // Write precompensation (p. 47): data bits two back, one back, the one
    // being sent and the next. With the half cell being written at pipe[3]:
    // a clock cell's bits are pipe[6], pipe[4], pipe[2], pipe[0]; a data
    // cell's are pipe[5], pipe[3], pipe[1].
    wire c_is_clk = pclk[3];
    wire early = w_pre && mfm && (c_is_clk ? (!pipe[6] && !pipe[4] && !pipe[2] &&  pipe[0])
                                           : ( pipe[5] && !pipe[1]));
    wire late  = w_pre && mfm && (c_is_clk ? ( pipe[6] && !pipe[4] && !pipe[2] && !pipe[0])
                                           : (!pipe[5] &&  pipe[1]));
    // pulse 6 ticks (MFM nominal, 690 ns at p. 64), 11 in FM (1380 ns);
    // early starts a tick sooner, late a tick later, the end fixed (p. 63)
    wire [5:0] wd_start = early ? 6'd3 : late ? 6'd5 : 6'd4;
    wire [5:0] wd_stop  = mfm ? 6'd10 : 6'd15;
    assign wd = w_out && pipe[3] && (wt >= wd_start) && (wt < wd_stop);

    always_ff @(posedge clk) begin
        w_need <= 1'b0;
        if (rst) begin
            w_act <= 1'b0; w_out <= 1'b0; wt <= '0; wraw <= '0; wpos <= '0;
            wprev <= 1'b0; w_a1 <= 1'b0; wcrc <= 16'hFFFF;
            pipe <= '0; pclk <= '0; w_drain <= '0; w_rise <= '0; wg <= 1'b0;
        end else begin
            if (w_start) begin
                // the first byte is in wnext: load it at once
                w_act <= 1'b1; w_out <= 1'b1; wt <= '0; wpos <= '0;
                pipe <= '0; pclk <= '0;
                wraw <= wenc; wprev <= wenc[0]; w_a1 <= (wnkind == K_A1);
                wcrc <= wcrc_next;
                w_rise <= 2'd3; w_drain <= '0;
            end else if (tick && w_out) begin
                wt <= hc_end ? 6'd0 : wt + 6'd1;
                if (hc_end) begin
                    // WG rises three half cells after the encoder starts,
                    // one before the first cell is written (p. 64 Twg)
                    if (w_rise != 0) begin
                        w_rise <= w_rise - 2'd1;
                        if (w_rise == 2'd1) wg <= 1'b1;
                    end
                    pipe <= {pipe[5:0], w_act && wraw[15]};
                    pclk <= {pclk[5:0], w_act && !wpos[0]};
                    if (w_act) begin
                        wraw <= {wraw[14:0], 1'b0};
                        wpos <= wpos + 4'd1;
                        // the last half cell begins: the sequencer decides
                        // what follows, from DR as it is now (p. 1-12)
                        if (wpos == 4'd14 && !wnstop) w_need <= 1'b1;
                        if (wpos == 4'd15) begin
                            if (wnstop) begin
                                w_act <= 1'b0;
                                w_drain <= 3'd4;
                            end else begin
                                wraw <= wenc; wprev <= wenc[0];
                                w_a1 <= (wnkind == K_A1);
                                wcrc <= wcrc_next;
                            end
                        end
                    end else if (w_drain != 0) begin
                        // the last cell leaves pipe[3] after three more
                        // half cells; WG falls one later (p. 64 Twf)
                        w_drain <= w_drain - 3'd1;
                        if (w_drain == 3'd1) begin
                            wg <= 1'b0; w_out <= 1'b0;
                        end
                    end
                end
            end
        end
    end

    // ---- registers -----------------------------------------------------------
    logic [7:0] tr, sr, dr, cmd, dsr;
    logic       busy, t1view;
    logic       s_wp, s_rec, s_rnf, s_crc, s_lost, s_spun;
    logic       sticky, idx_int;

    wire [7:0] status = t1view
        ? {mo, wprot, s_spun, s_rnf, s_crc, at_t0, index, busy}     // p. 60, Type I
        : {mo, s_wp, s_rec, s_rnf, s_crc, s_lost, drq, busy};       // Types II and III
    always_comb begin
        case (addr)
            2'd0: dout = status;
            2'd1: dout = tr;
            2'd2: dout = sr;
            default: dout = dr;
        endcase
    end
    assign dout_oe = rd;

    // ---- the sequencer -------------------------------------------------------
    typedef enum logic [4:0] {
        S_IDLE, S_SPIN, S_SETTLE, S_T1, S_T1_STEP, S_T1_DIR, S_T1_PULSE, S_T1_RATE,
        S_VERIFY, S_WPCHK, S_SEARCH, S_ID, S_DAM, S_RDATA, S_WGAP, S_WDATA,
        S_RT_IDX, S_RT, S_WT_DRQ, S_WT_IDX, S_WT, S_WEND
    } st_t;
    st_t st;
    assign am_en = (st != S_ID) && (st != S_RDATA);
    logic [17:0] tmr;
    logic [3:0]  icnt;          // index pulses in this wait
    logic [3:0]  idle_idx;      // index pulses while idle (motor off at 10)
    logic [10:0] fcnt;          // bytes in a field
    logic [2:0]  idf;           // ID field byte
    logic [7:0]  id_tr, id_sec;
    logic [1:0]  id_len;
    logic        first_step;
    logic [1:0]  wphase;        // write sector: 0 = gap, 1 = A1s/zeros, 2 = data, 3 = CRC and FF
    logic        pend_crc2, wt_idx;

    wire [2:0] ctype = !cmd[7] ? 3'd1 : !cmd[6] ? 3'd2 : 3'd3;
    wire is_write = (ctype == 3'd2) ? cmd[5] : (ctype == 3'd3 && cmd[5:4] == 2'b11);
    // stepping rates (WD177X-00 p. 1-6): 6/12/20/30 ms, the WD1772's
    // 6/12/2/3 ms (the 1984 preliminary sheet's 2/3/5/6 was superseded)
    wire [17:0] rate = WD1770 ? ((cmd[1:0] == 2'd0) ? 18'd48000 : (cmd[1:0] == 2'd1) ? 18'd96000
                                 : (cmd[1:0] == 2'd2) ? 18'd160000 : 18'd240000)
                              : ((cmd[1:0] == 2'd0) ? 18'd48000 : (cmd[1:0] == 2'd1) ? 18'd96000
                                 : (cmd[1:0] == 2'd2) ? 18'd16000 : 18'd24000);
    // head settling (WD177X-00 p. 1-6): 30 ms, 15 ms on the WD1772
    localparam logic [17:0] SETTLE = WD1770 ? 18'd240000 : 18'd120000;
    wire [17:0] byte_t = mfm ? 18'd256 : 18'd512;
    wire [10:0] seclen = 11'd128 << id_len;
    // address marks as the sequencer sees them
    wire m_id  = rb_v && (mfm ? (rb_after_a1 && !rb_am && rb == 8'hFE) : (rb_am && rb == 8'hFE));
    wire m_dam = rb_v && (rb[7:2] == 6'b111110) && (mfm ? (rb_after_a1 && !rb_am) : rb_am);

    wire wr_cmd = wr_end && (addr == 2'd0);
    wire fi     = (din[7:4] == 4'hD);

    // translate a Write Track byte (p. 55)
    logic [2:0] wt_kind;
    always_comb begin
        wt_kind = K_DATA;
        if (mfm) begin
            case (dr)
                8'hF5: wt_kind = K_A1;
                8'hF6: wt_kind = K_C2;
                8'hF7: wt_kind = K_CRC1;
                default: ;
            endcase
        end else begin
            case (dr)
                8'hF7: wt_kind = K_CRC1;
                8'hF8, 8'hF9, 8'hFA, 8'hFB, 8'hFE: wt_kind = K_C7;
                8'hFC: wt_kind = K_D7;
                default: ;
            endcase
        end
    end

    task automatic finish();
        busy <= 1'b0;
        intrq <= 1'b1;
        st <= S_IDLE;
        step <= 1'b0;
    endtask

    always_ff @(posedge clk) begin
        w_start <= 1'b0;
        if (rst) begin
            tr <= '0; sr <= '0; dr <= '0; cmd <= '0; dsr <= '0;
            busy <= 1'b0; t1view <= 1'b1; drq <= 1'b0; intrq <= 1'b0;
            s_wp <= 1'b0; s_rec <= 1'b0; s_rnf <= 1'b0; s_crc <= 1'b0; s_lost <= 1'b0;
            s_spun <= 1'b0; sticky <= 1'b0; idx_int <= 1'b0;
            st <= S_IDLE; tmr <= '0; icnt <= '0; idle_idx <= '0; fcnt <= '0; idf <= '0;
            id_tr <= '0; id_sec <= '0; id_len <= '0; first_step <= 1'b0;
            step <= 1'b0; dirc <= 1'b0; mo <= 1'b0;
            wnext <= '0; wnkind <= K_DATA; wnstop <= 1'b0; wphase <= '0;
            pend_crc2 <= 1'b0; wt_idx <= 1'b0; w_pre <= 1'b0;
        end else begin
            // ---- host side ----
            if (rd_end && addr == 2'd0 && !sticky) intrq <= 1'b0;   // p. 47
            if (rd_end && addr == 2'd3) drq <= 1'b0;                 // p. 58
            if (wr_begin && addr == 2'd0 && !sticky) intrq <= 1'b0;  // p. 47
            if (wr_begin && addr == 2'd3) drq <= 1'b0;               // p. 58
            // "not loaded when the device is busy" (WD177X-00 p. 1-3)
            if (wr_end && addr == 2'd1 && !busy) tr <= din;
            if (wr_end && addr == 2'd2 && !busy) sr <= din;
            if (wr_end && addr == 2'd3) dr <= din;

            // ---- index: motor off after nine idle revolutions ----
            if (idx && !busy && mo) begin
                idle_idx <= idle_idx + 4'd1;
                if (idle_idx == 4'd8) begin     // nine (WD177X-00 p. 1-7)
                    mo <= 1'b0;
                    s_spun <= 1'b0;
                end
            end
            if (idx && idx_int) intrq <= 1'b1;                       // p. 58, I2

            // ---- the command ----
            case (st)
            S_IDLE: ;
            S_SPIN: if (idx) begin
                icnt <= icnt + 4'd1;
                if (icnt == 4'd5) begin
                    s_spun <= 1'b1;
                    icnt <= '0;
                    st <= (ctype == 3'd1) ? S_T1 : S_SETTLE;
                    tmr <= SETTLE;
                end
            end
            S_T1: begin
                // the head of the Type I flow (p. 49)
                first_step <= 1'b1;
                case (cmd[7:5])
                    3'b000: begin
                        if (!cmd[4]) begin           // restore
                            tr <= 8'hFF; dr <= 8'h00; dsr <= 8'h00;
                        end else
                            dsr <= dr;               // seek
                        st <= S_T1_STEP;
                    end
                    default: begin
                        // step, step in, step out (p. 50)
                        if (cmd[6]) dirc <= !cmd[5];
                        if (cmd[4])
                            tr <= (cmd[6] ? !cmd[5] : dirc) ? tr + 8'd1 : tr - 8'd1;
                        st <= S_T1_DIR;
                    end
                endcase
            end
            S_T1_STEP: begin
                // A: does TR = DSR? then B
                if (tr == dsr) begin
                    st <= S_VERIFY;
                    tmr <= SETTLE;
                end else begin
                    dirc <= (dsr > tr);
                    tr <= (dsr > tr) ? tr + 8'd1 : tr - 8'd1;
                    st <= S_T1_DIR;
                end
            end
            S_T1_DIR: begin
                // C: at track 0 stepping out ends it
                if (at_t0 && !dirc) begin
                    tr <= 8'h00;
                    st <= S_VERIFY;
                    tmr <= SETTLE;
                end else begin
                    // direction valid 24 us (MFM) / 48 us (FM) before the
                    // first pulse (pp. 48, 64)
                    tmr <= first_step ? (mfm ? 18'd192 : 18'd384) : 18'd0;
                    st <= S_T1_PULSE;
                    step <= 1'b0;
                end
            end
            S_T1_PULSE: if (tick) begin
                if (tmr != 0)
                    tmr <= tmr - 18'd1;
                else begin
                    step <= 1'b1;
                    first_step <= 1'b0;
                    tmr <= rate - 18'd1;
                    st <= S_T1_RATE;
                end
            end
            S_T1_RATE: if (tick) begin
                // STEP is 4 us (MFM) / 8 us (FM) wide (p. 64)
                if (tmr == rate - (mfm ? 18'd32 : 18'd64)) step <= 1'b0;
                if (tmr != 0)
                    tmr <= tmr - 18'd1;
                else begin
                    step <= 1'b0;
                    if (cmd[7:5] == 3'b000) st <= S_T1_STEP;
                    else begin
                        st <= S_VERIFY;
                        tmr <= SETTLE;
                    end
                end
            end
            S_VERIFY: begin
                // D (p. 50): V = 0 ends; else 30 ms, then look for an ID
                if (!cmd[2]) finish();
                else if (tick) begin
                    if (tmr != 0) tmr <= tmr - 18'd1;
                    else begin
                        icnt <= '0;
                        st <= S_SEARCH;
                    end
                end
            end
            S_SETTLE: begin
                // Types II and III: E = 1 adds 30 ms (p. 51)
                if (!cmd[2]) st <= S_WPCHK;
                else if (tick) begin
                    if (tmr != 0) tmr <= tmr - 18'd1;
                    else st <= S_WPCHK;
                end
            end
            S_WPCHK: begin
                icnt <= '0;
                if (is_write && wprot) begin
                    s_wp <= 1'b1;                  // p. 51 / p. 56
                    finish();
                end else if (ctype == 3'd3) begin
                    case (cmd[5:4])
                        2'b11: begin               // write track: DRQ, 3 bytes
                            drq <= 1'b1;
                            tmr <= 18'd3 * byte_t;
                            st <= S_WT_DRQ;
                        end
                        2'b10: st <= S_RT_IDX;     // read track
                        default: st <= S_SEARCH;   // read address
                    endcase
                end else
                    st <= S_SEARCH;
            end
            S_SEARCH: begin
                // ID field search: verify gives up after six index holes
                // (p. 50), Types II and III after five (p. 52)
                if (idx) begin
                    icnt <= icnt + 4'd1;
                    if (icnt == ((ctype == 3'd1) ? 4'd5 : 4'd4)) begin
                        s_rnf <= 1'b1;
                        finish();
                    end
                end
                if (m_id) begin
                    idf <= '0;
                    st <= S_ID;
                end
            end
            S_ID: begin
                if (idx) begin
                    icnt <= icnt + 4'd1;
                    if (icnt == ((ctype == 3'd1) ? 4'd5 : 4'd4)) begin
                        s_rnf <= 1'b1;
                        finish();
                    end
                end
                if (rb_v) begin
                    idf <= idf + 3'd1;
                    case (idf)
                        3'd0: id_tr <= rb;
                        3'd2: id_sec <= rb;
                        3'd3: id_len <= rb[1:0];
                        default: ;
                    endcase
                    if (ctype == 3'd3) begin
                        // read address: all six bytes to the host (p. 55)
                        if (drq) s_lost <= 1'b1;
                        dr <= rb;
                        drq <= 1'b1;
                    end
                    if (idf == 3'd5) begin
                        st <= S_SEARCH;
                        if (ctype == 3'd3) begin
                            sr <= id_tr;
                            s_crc <= !rb_crc0;
                            finish();
                        end else if (ctype == 3'd1) begin
                            if (id_tr == tr) begin
                                if (rb_crc0) begin
                                    s_crc <= 1'b0;
                                    finish();
                                end else
                                    s_crc <= 1'b1;
                            end
                        end else if (id_tr == tr && id_sec == sr) begin
                            if (!rb_crc0)
                                s_crc <= 1'b1;
                            else begin
                                s_crc <= 1'b0;
                                if (cmd[5]) begin
                                    st <= S_WGAP;
                                    wphase <= 2'd0;
                                    tmr <= 18'd2 * byte_t;
                                end else begin
                                    st <= S_DAM;
                                    tmr <= mfm ? 18'd43 * byte_t : 18'd30 * byte_t;
                                end
                            end
                        end
                    end
                end
            end
            S_DAM: begin
                // the data mark within 43 (MFM) / 30 (FM) bytes (p. 51)
                if (idx) icnt <= icnt + 4'd1;
                if (m_dam) begin
                    s_rec <= !rb[1];               // F8 deleted, FB data (p. 51)
                    fcnt <= '0;
                    st <= S_RDATA;
                end else if (tick) begin
                    if (tmr != 0) tmr <= tmr - 18'd1;
                    else st <= S_SEARCH;
                end
            end
            S_RDATA: if (rb_v) begin
                fcnt <= fcnt + 11'd1;
                if (fcnt < seclen) begin
                    if (drq) s_lost <= 1'b1;
                    dr <= rb;
                    drq <= 1'b1;
                end
                if (fcnt == seclen + 11'd1) begin
                    if (!rb_crc0) begin
                        s_crc <= 1'b1;
                        finish();
                    end else if (cmd[4]) begin
                        sr <= sr + 8'd1;
                        icnt <= '0;
                        st <= S_SEARCH;
                    end else
                        finish();
                end
            end
            S_WGAP: if (tick) begin
                // p. 54: 2 bytes, DRQ, 9 bytes, serviced?, 1 byte; MFM 11 more
                if (tmr != 0)
                    tmr <= tmr - 18'd1;
                else begin
                    wphase <= wphase + 2'd1;
                    case (wphase)
                        2'd0: begin
                            drq <= 1'b1;
                            tmr <= 18'd9 * byte_t;
                        end
                        2'd1: begin
                            if (drq) begin
                                s_lost <= 1'b1;
                                finish();
                            end else
                                tmr <= 18'd1 * byte_t;
                        end
                        2'd2: begin
                            if (mfm) tmr <= 18'd11 * byte_t;
                            else tmr <= 18'd0;
                        end
                        default: begin
                            // WG on: 12 (MFM) / 6 (FM) bytes of zeros
                            wnext <= 8'h00; wnkind <= K_DATA; wnstop <= 1'b0;
                            w_start <= 1'b1;
                            w_pre <= !cmd[1];          // P = 0 enables (p. 48)
                            fcnt <= 11'd1;
                            wphase <= 2'd1;
                            st <= S_WDATA;
                        end
                    endcase
                end
            end
            S_WDATA: if (w_need) begin
                // fill the byte after the one now being written
                fcnt <= fcnt + 11'd1;
                case (wphase)
                    2'd1: begin
                        // zeros, then A1 A1 A1 (MFM), then the mark
                        if (fcnt < (mfm ? 11'd12 : 11'd6)) begin
                            wnext <= 8'h00; wnkind <= K_DATA;
                        end else if (mfm && fcnt < 11'd15) begin
                            wnkind <= K_A1;
                        end else begin
                            wnext <= cmd[0] ? 8'hF8 : 8'hFB;   // p. 52, a0
                            wnkind <= mfm ? K_DATA : K_C7;
                            wphase <= 2'd2;
                            fcnt <= '0;
                        end
                    end
                    2'd2: begin
                        // data: DR to DSR, DRQ; not loaded = lost, zeros (p. 54)
                        wnkind <= K_DATA;
                        if (fcnt != 0 && drq) begin
                            s_lost <= 1'b1;
                            wnext <= 8'h00;
                        end else
                            wnext <= dr;
                        if (fcnt < seclen - 11'd1) drq <= 1'b1;
                        if (fcnt == seclen - 11'd1) begin
                            wphase <= 2'd3;
                            fcnt <= '0;
                        end
                    end
                    default: begin
                        // CRC, one byte of FF, WG off
                        case (fcnt[1:0])
                            2'd0: wnkind <= K_CRC1;
                            2'd1: wnkind <= K_CRC2;
                            2'd2: begin wnext <= 8'hFF; wnkind <= K_DATA; end
                            default: begin
                                // the FF's last half cell: INTRQ 24 us after
                                // the CRC is on the disk (p. 1-13), 48 us
                                // in FM; the CRC's last cell left the
                                // encoder 15 half cells ago and leaves the
                                // output stage 4 after that
                                wnstop <= 1'b1;
                                tmr <= mfm ? 18'd13 : 18'd29;
                                st <= S_WEND;
                            end
                        endcase
                    end
                endcase
            end
            S_WEND: if (tick) begin
                if (tmr != 0)
                    tmr <= tmr - 18'd1;
                else if (cmd[4]) begin
                    sr <= sr + 8'd1;
                    icnt <= '0;
                    st <= S_SEARCH;
                end else
                    finish();
            end
            S_RT_IDX: if (idx) st <= S_RT;           // p. 55: from an index
            S_RT: begin
                if (idx) finish();
                else if (rb_v) begin
                    if (drq) s_lost <= 1'b1;
                    dr <= rb;
                    drq <= 1'b1;
                end
            end
            S_WT_DRQ: if (tick) begin
                // p. 56: DRQ, three byte times, serviced?
                if (tmr != 0) tmr <= tmr - 18'd1;
                else if (drq) begin
                    s_lost <= 1'b1;
                    finish();
                end else
                    st <= S_WT_IDX;
            end
            S_WT_IDX: if (idx) begin
                wnext <= dr; wnkind <= wt_kind; wnstop <= 1'b0;
                pend_crc2 <= (wt_kind == K_CRC1);
                drq <= 1'b1;
                w_start <= 1'b1;
                w_pre <= !cmd[1];
                wt_idx <= 1'b0;
                st <= S_WT;
            end
            S_WT: begin
                // p. 57: to the next index; a byte not loaded is zeros
                if (idx) wt_idx <= 1'b1;
                if (w_need) begin
                    if (wt_idx || idx) begin
                        wnstop <= 1'b1;
                        finish();
                    end else if (pend_crc2) begin
                        wnkind <= K_CRC2;
                        pend_crc2 <= 1'b0;
                    end else if (drq) begin
                        s_lost <= 1'b1;
                        wnext <= 8'h00; wnkind <= K_DATA;
                    end else begin
                        wnext <= dr; wnkind <= wt_kind;
                        pend_crc2 <= (wt_kind == K_CRC1);
                        drq <= 1'b1;
                    end
                end
            end
            default: st <= S_IDLE;
            endcase

            // ---- a command written (after the sequencer, so it wins) ----
            if (wr_cmd && fi) begin
                // Type IV (p. 58)
                cmd <= din;
                if (busy) begin
                    busy <= 1'b0;
                    st <= S_IDLE;
                    step <= 1'b0;
                    wnstop <= 1'b1;
                end else begin
                    t1view <= 1'b1;
                    s_rnf <= 1'b0; s_crc <= 1'b0;
                end
                idx_int <= din[2];
                sticky <= din[3];
                if (din[3]) intrq <= 1'b1;
            end else if (wr_cmd && !busy) begin
                cmd <= din;
                busy <= 1'b1;
                idx_int <= 1'b0;
                idle_idx <= '0;
                mo <= 1'b1;
                drq <= 1'b0;
                if (!din[7]) begin
                    // p. 49: reset CRC, seek error, DRQ, INTRQ
                    t1view <= 1'b1;
                    s_crc <= 1'b0; s_rnf <= 1'b0;
                end else begin
                    // p. 51 / p. 56: reset DRQ, lost data, RNF, bits 5 and 6
                    t1view <= 1'b0;
                    s_lost <= 1'b0; s_rnf <= 1'b0; s_rec <= 1'b0; s_wp <= 1'b0;
                    if (din[7:4] == 4'hC) s_crc <= 1'b0;
                end
                // h = 0 and the motor off: spin up for six revolutions
                // (p. 48 flag summary, p. 71)
                icnt <= '0;
                if (!din[3] && !mo) begin
                    s_spun <= 1'b0;
                    st <= S_SPIN;
                end else
                    st <= din[7] ? S_SETTLE : S_T1;
                tmr <= SETTLE;                // 30 / 15 ms (p. 1-6)
            end

        end
    end
    wire unused = &{1'b0, rsh[15], cmd[3], pclk[6]};
endmodule

`default_nettype wire
