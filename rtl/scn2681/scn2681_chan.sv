// scn2681_chan.sv - one SCN2681 channel: MR1/MR2 with their pointer,
// the command register, the status register, the transmitter (holding
// and shift registers) and the receiver (shift register, three-deep FIFO
// with its status bits, and the character that waits in the shift
// register when the FIFO is full).
//
// Source: the SCN2681 data sheet, Signetics 1986 Microprocessor data
// manual pp. 2-189..2-207 ("p." below); doc/scn2681.md has every fact
// with its page and the lists of what is unverified and what is a gap.
//
// The clocks arrive as one-clk ticks from scn2681_clksel: `rx_tick` is a
// receiver 16X clock edge (or, with `rx_1x`, a 1X sampling edge), and
// `tx_tick` the same for the transmitter. Register accesses are one-clk
// strobes from scn2681.sv, already decoded.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module scn2681_chan (
    input  var logic       clk,
    input  var logic       rst,

    // register strobes (one clk each)
    input  var logic       wr_mr,
    input  var logic       rd_mr,
    input  var logic       wr_cr,
    input  var logic       wr_thr,
    input  var logic       rd_rhr,
    input  var logic [7:0] din,
    output var logic [7:0] mr_q,     // MR1 or MR2, as the pointer says
    output var logic [7:0] sr,
    output var logic [7:0] rhr,      // the character at the top of the FIFO

    // clocks from the selectors
    input  var logic       rx_tick,
    input  var logic       rx_1x,
    input  var logic       tx_tick,
    input  var logic       tx_1x,

    // pins and the other side of the part
    input  var logic       rxd,
    input  var logic       cts_n,    // IP0 (A) / IP1 (B), as a level
    output var logic       txd,
    output var logic       tx_bit,   // one clk: a transmitter 1X clock edge
    output var logic       tx1x_lvl, // the transmitter 1X clock (16X modes)
    output var logic       rx1x_lvl, // the receiver 1X clock (16X modes)
    output var logic       isr_rx,   // RxRDY or FFULL as MR1[6] selects
    output var logic       txrdy,
    output var logic       dbrk,     // change in break (ISR[2] / ISR[6])
    output var logic       rts_hold, // receiver flow control: negate RTSN
    output var logic       rts_off   // one clk: reset OPR[0] / OPR[1]
);
    // ---- mode registers (p. 2-195..2-198) --------------------------------

    logic [7:0] mr1, mr2;
    logic       mr_ptr;               // 0 = MR1, 1 = MR2

    wire [1:0] chmode  = mr2[7:6];     // 00 normal, 01 echo, 10 local, 11 remote
    wire       echo    = chmode == 2'b01;
    wire       local_l = chmode == 2'b10;
    wire       remote  = chmode == 2'b11;
    wire [1:0] pmode   = mr1[4:3];     // 00 parity, 01 force, 10 none, 11 multidrop
    wire       has_par = pmode != 2'b10;
    wire       mdrop   = pmode == 2'b11;
    wire [2:0] last    = {1'b1, mr1[1:0]};   // 4..7: data bits - 1

    assign mr_q      = mr_ptr ? mr2 : mr1;

    // stop bit length in 16ths of a bit (MR2[3:0], p. 2-196, p. 2-198):
    // 9/16..16/16 for 0..7, 25/16..32/16 for 8..F; half a bit more for
    // 0..7 at five bits per character.
    wire [5:0] stop16 = mr2[3] ? 6'd17 + {2'b00, mr2[3:0]}
                               : 6'd9 + {2'b00, mr2[3:0]} + (mr1[1:0] == 2'b00 ? 6'd8 : 6'd0);

    // ---- command decode (p. 2-198, p. 2-199) -----------------------------

    wire [2:0] misc     = din[6:4];
    wire       c_rx_en  = wr_cr && din[0];
    wire       c_rx_dis = wr_cr && din[1];
    wire       c_tx_en  = wr_cr && din[2];
    wire       c_tx_dis = wr_cr && din[3];
    wire       c_ptr    = wr_cr && misc == 3'b001;
    wire       c_rx_rst = wr_cr && misc == 3'b010;
    wire       c_tx_rst = wr_cr && misc == 3'b011;
    wire       c_err    = wr_cr && misc == 3'b100;
    wire       c_dbrk   = wr_cr && misc == 3'b101;
    wire       c_sbrk   = wr_cr && misc == 3'b110;
    wire       c_ebrk   = wr_cr && misc == 3'b111;

    always_ff @(posedge clk) begin
        if (rst) begin
            mr1    <= 8'h00;
            mr2    <= 8'h00;
            mr_ptr <= 1'b0;
        end else begin
            if (wr_mr) begin
                if (mr_ptr) mr2 <= din;
                else        mr1 <= din;
            end
            if (wr_mr || rd_mr)
                mr_ptr <= 1'b1;
            if (c_ptr)
                mr_ptr <= 1'b0;
        end
    end

    // ---- transmitter (p. 2-193, p. 2-194, p. 2-199) ----------------------

    typedef enum logic [2:0] {T_IDLE, T_START, T_DATA, T_PAR, T_STOP, T_BRK} tst_t;
    tst_t       tst;
    logic       tx_en, thr_full, brk_req, rts_arm, tline;
    logic [7:0] thr, tsr;
    logic [5:0] tcnt;
    logic [2:0] tbit;

    wire tx_en_n = (tx_en || c_tx_en) && !c_tx_dis && !c_tx_rst;

    // CTS (MR2[4], p. 2-198): checked each time a character is ready to go
    wire cts_ok   = !mr2[4] || !cts_n;
    wire bit_end  = tx_1x || tcnt[3:0] == 4'd15;
    wire stop_end = tx_1x ? tcnt[0] == mr2[3] : tcnt == stop16 - 6'd1;
    wire tx_go    = thr_full && cts_ok;

    // parity, even = 0 / odd = 1 (MR1[2]); force parity and the multidrop
    // A/D bit send MR1[2] itself (p. 2-194, p. 2-197)
    logic [7:0] tmask;
    always_comb
        unique case (mr1[1:0])
            2'b00: tmask = 8'h1f;
            2'b01: tmask = 8'h3f;
            2'b10: tmask = 8'h7f;
            default: tmask = 8'hff;
        endcase
    wire tpar = pmode == 2'b00 ? (^(tsr & tmask)) ^ mr1[2] : mr1[2];

    // MR2[5]: OPR[0]/[1] is reset at the first bit boundary of an idle,
    // disabled transmitter after a character (p. 2-198), combinationally so
    // that it lands on that 1X edge
    assign rts_off = tx_tick && tst == T_IDLE && bit_end && !tx_go && !brk_req &&
                     rts_arm && !tx_en && mr2[5] && !rst && !c_tx_rst;

    always_ff @(posedge clk) begin
        if (rst || c_tx_rst) begin
            tst      <= T_IDLE;
            tx_en    <= 1'b0;
            thr_full <= 1'b0;
            brk_req  <= 1'b0;
            rts_arm  <= 1'b0;
            tline    <= 1'b1;
            tcnt     <= 6'd0;
            tbit     <= 3'd0;
        end else begin
            tx_en <= tx_en_n;
            if (c_sbrk && tx_en_n)
                brk_req <= 1'b1;
            if (c_ebrk || c_tx_dis)
                brk_req <= 1'b0;
            if (tx_tick) begin
                tcnt <= tcnt + 6'd1;
                unique case (tst)
                    T_IDLE: if (bit_end) begin
                        tcnt <= 6'd0;
                        if (tx_go) begin
                            tst      <= T_START;
                            tsr      <= thr;
                            thr_full <= 1'b0;
                            rts_arm  <= 1'b1;
                            tline    <= 1'b0;
                        end else if (brk_req) begin
                            tst   <= T_BRK;
                            tline <= 1'b0;
                        end else if (rts_off) begin
                            rts_arm <= 1'b0;
                        end
                    end
                    T_START: if (bit_end) begin
                        tcnt  <= 6'd0;
                        tst   <= T_DATA;
                        tbit  <= 3'd0;
                        tline <= tsr[0];
                    end
                    T_DATA: if (bit_end) begin
                        tcnt <= 6'd0;
                        if (tbit == last) begin
                            tst   <= has_par ? T_PAR : T_STOP;
                            tline <= has_par ? tpar : 1'b1;
                        end else begin
                            tbit  <= tbit + 3'd1;
                            tline <= tsr[tbit + 3'd1];
                        end
                    end
                    T_PAR: if (bit_end) begin
                        tcnt  <= 6'd0;
                        tst   <= T_STOP;
                        tline <= 1'b1;
                    end
                    T_STOP: if (stop_end) begin
                        tcnt <= 6'd0;
                        if (tx_go) begin
                            tst      <= T_START;
                            tsr      <= thr;
                            thr_full <= 1'b0;
                            tline    <= 1'b0;
                        end else begin
                            tst <= T_IDLE;
                        end
                    end
                    default: if (bit_end) begin    // T_BRK
                        // stop break: mark from this 1X edge; the next
                        // character can start one bit time later at the
                        // earliest, at the next idle bit boundary
                        tcnt <= 6'd0;
                        if (!brk_req) begin
                            tst   <= T_IDLE;
                            tline <= 1'b1;
                        end
                    end
                endcase
            end
            // a write lands after a transfer on the same clock
            if (wr_thr && tx_en) begin
                thr      <= din;
                thr_full <= 1'b1;
            end
        end
    end

    wire tx_empty = !thr_full && (tst == T_IDLE || tst == T_BRK);
    assign txrdy    = tx_en && !thr_full && !echo;
    wire   txemt    = tx_en && tx_empty && !echo;
    assign tx_bit   = tx_tick && (tst == T_STOP ? stop_end : bit_end);
    assign tx1x_lvl = tcnt[3];

    // ---- receiver (p. 2-194, p. 2-199) -----------------------------------
    //
    // Local loopback feeds the receiver from the transmitter and clocks it
    // with the transmit clock (p. 2-197).

    wire r_tick = local_l ? tx_tick : rx_tick;
    wire r_1x   = local_l ? tx_1x   : rx_1x;
    wire r_in   = local_l ? tline   : rxd;

    typedef enum logic [2:0] {R_IDLE, R_START, R_DATA, R_PAR, R_STOP, R_BRK, R_FE} rst_t;
    rst_t       rs;
    logic       rx_en, armed, rpar;
    logic [3:0] rcnt;
    logic [2:0] rbit;
    logic [7:0] rsr;

    wire rx_en_n = (rx_en || c_rx_en) && !c_rx_dis && !c_rx_rst;
    // multidrop receives while disabled (p. 2-194); local loopback needs
    // only the transmitter enabled (p. 2-197)
    wire r_act   = rx_en || mdrop || local_l;

    always_ff @(posedge clk)
        if (rst)
            rx_en <= 1'b0;
        else
            rx_en <= rx_en_n;
    wire r_samp  = r_1x || rcnt == 4'd15;

    // the character as it completes, at the stop bit's sample
    wire        rz   = (rsr & tmask) == 8'h00;
    wire        rbrk = rz && !r_in;
    wire        rfe  = !r_in && !rz;
    wire        rpe  = mdrop ? rpar
                     : (pmode == 2'b00 ? rpar != ((^(rsr & tmask)) ^ mr1[2])
                     : (pmode == 2'b01 ? rpar != mr1[2] : 1'b0));
    logic       start_ok, done, brk_end;

    always_ff @(posedge clk) begin
        // disable needs no reset here: a disabled receiver stops (r_act)
        // and enabling it restarts the search, so the character is lost
        if (rst || c_rx_rst || (c_rx_en && !mdrop)) begin
            rs    <= R_IDLE;
            armed <= 1'b0;
            rcnt  <= 4'd0;
            rbit  <= 3'd0;
        end else if (r_tick && r_act) begin
            rcnt <= rcnt + 4'd1;
            unique case (rs)
                R_IDLE: begin
                    if (r_in) begin
                        armed <= 1'b1;
                    end else if (armed) begin
                        armed <= 1'b0;
                        rsr   <= 8'h00;
                        rbit  <= 3'd0;
                        rcnt  <= r_1x ? 4'd0 : 4'd1;
                        rs    <= r_1x ? R_DATA : R_START;
                    end
                end
                R_START: begin                   // 16X: the next 7 clocks
                    if (r_in) begin
                        rs    <= R_IDLE;
                        armed <= 1'b1;
                    end else if (rcnt == 4'd7) begin
                        rs   <= R_DATA;
                        rcnt <= 4'd0;
                    end
                end
                R_DATA: if (r_samp) begin
                    rsr[rbit] <= r_in;
                    rbit      <= rbit + 3'd1;
                    if (rbit == last)
                        rs <= has_par ? R_PAR : R_STOP;
                end
                R_PAR: if (r_samp) begin
                    rpar <= r_in;
                    rs   <= R_STOP;
                end
                R_STOP: if (r_samp) begin
                    rcnt <= 4'd0;
                    if (r_in) begin
                        rs    <= R_IDLE;
                        armed <= 1'b1;
                    end else if (rz) begin
                        rs <= R_BRK;
                    end else begin
                        // framing error; 1X: the next low sample starts
                        rs    <= r_1x ? R_IDLE : R_FE;
                        armed <= 1'b1;
                    end
                end
                R_BRK: begin                     // wait for half a bit of mark
                    if (!r_in)
                        rcnt <= 4'd0;
                    else if (r_1x || rcnt == 4'd7) begin
                        rs    <= R_IDLE;
                        armed <= 1'b1;
                    end
                end
                default: begin                   // R_FE: low for half a bit = a start
                    if (r_in) begin
                        rs <= R_IDLE;
                    end else if (rcnt == 4'd7) begin
                        rs   <= R_START;
                        rsr  <= 8'h00;
                        rbit <= 3'd0;
                        rcnt <= 4'd1;
                    end
                end
            endcase
        end
    end

    always_comb begin
        start_ok = 1'b0;
        done     = 1'b0;
        brk_end  = 1'b0;
        if (r_tick && r_act && !rst) begin
            if (rs == R_IDLE && !r_in && armed && r_1x) start_ok = 1'b1;
            if (rs == R_START && !r_in && rcnt == 4'd7) start_ok = 1'b1;
            if (rs == R_STOP && r_samp) done = 1'b1;
            if (rs == R_BRK && r_in && (r_1x || rcnt == 4'd7)) brk_end = 1'b1;
        end
    end

    // auto echo and remote loopback: the received line, reclocked on the
    // receive clock, goes straight back out (p. 2-197)
    logic echo_q;
    always_ff @(posedge clk)
        if (rst)
            echo_q <= 1'b1;
        else if (rx_tick)
            echo_q <= rxd;

    assign txd      = (echo || remote) ? echo_q : (local_l ? 1'b1 : tline);
    assign rx1x_lvl = rcnt[3];

    // ---- receive FIFO (p. 2-194, p. 2-199) --------------------------------
    //
    // Three positions, each the data and its {break, framing, parity}
    // status; the fourth character waits in the shift register ("hold").
    // Overrun: a valid start bit while the FIFO is full and a character is
    // already waiting loses the waiting one (p. 2-199, SRA[4]).

    logic [10:0] f0, f1, f2, hold;
    logic [1:0]  cnt;
    logic        hold_v, oe;
    logic [2:0]  acc;                    // block-mode accumulation

    // a finished character goes to the CPU unless: remote loopback, or
    // multidrop with the receiver disabled and the A/D bit zero (p. 2-194)
    wire         keep  = done && !remote && !(mdrop && !rx_en && !rpar);
    wire [10:0]  newc  = {rbrk, rfe, rpe, rsr & tmask};
    wire         pop   = rd_rhr && cnt != 2'd0;

    logic [1:0]  n;
    logic [10:0] e0, e1, e2, h;
    logic        hv, oe_n, rts_n;

    always_comb begin
        n = cnt; e0 = f0; e1 = f1; e2 = f2; h = hold; hv = hold_v;
        oe_n = oe;
        if (pop) begin
            e0 = e1; e1 = e2; n = n - 2'd1;
        end
        // the waiting character moves up as soon as there is room
        if (hv && n != 2'd3) begin
            unique case (n)
                2'd0: e0 = h;
                2'd1: e1 = h;
                default: e2 = h;
            endcase
            n  = n + 2'd1;
            hv = 1'b0;
        end
        if (start_ok && n == 2'd3 && hv) begin
            hv   = 1'b0;
            oe_n = 1'b1;
        end
        if (keep) begin
            if (n != 2'd3) begin
                unique case (n)
                    2'd0: e0 = newc;
                    2'd1: e1 = newc;
                    default: e2 = newc;
                endcase
                n = n + 2'd1;
            end else if (!hv) begin
                h  = newc;
                hv = 1'b1;
            end else begin
                oe_n = 1'b1;
            end
        end
        if (c_err) begin
            e0[10:8] = 3'b000; e1[10:8] = 3'b000; e2[10:8] = 3'b000; h[10:8] = 3'b000;
            oe_n = 1'b0;
        end
        // MR1[7]: negate RTSN on a valid start bit with the FIFO full,
        // assert it again when a position is free (p. 2-195)
        if (start_ok && mr1[7] && cnt == 2'd3)
            rts_n = 1'b1;
        else
            rts_n = rts_hold && n == 2'd3;
    end

    always_ff @(posedge clk) begin
        if (rst || c_rx_rst) begin
            cnt      <= 2'd0;
            hold_v   <= 1'b0;
            oe       <= 1'b0;
            acc      <= 3'b000;
            rts_hold <= 1'b0;
        end else begin
            f0 <= e0; f1 <= e1; f2 <= e2; hold <= h;
            hold_v   <= hv;
            cnt      <= n;
            oe       <= oe_n;
            rts_hold <= rts_n;
            // block mode: OR of the status of every character that has
            // come to the top since the last reset error command
            if (c_err)
                acc <= 3'b000;
            else if (cnt != 2'd0)
                acc <= acc | f0[10:8];
        end
    end

    // ---- change in break (ISR[2] / ISR[6], p. 2-199, p. 2-200) ------------

    always_ff @(posedge clk) begin
        if (rst)
            dbrk <= 1'b0;
        else if ((done && rbrk) || brk_end)
            dbrk <= 1'b1;
        else if (c_dbrk)
            dbrk <= 1'b0;
    end

    // ---- status register (Table 2, p. 2-196; p. 2-199) --------------------

    wire [2:0] top  = cnt != 2'd0 ? f0[10:8] : 3'b000;
    wire [2:0] errs = remote ? 3'b000 : (mr1[5] ? acc | top : top);
    wire       ffull = cnt == 2'd3;
    wire       rxrdy = cnt != 2'd0;

    assign sr     = {errs, oe && !remote, txemt, txrdy, ffull, rxrdy};
    assign rhr    = f0[7:0];
    assign isr_rx = mr1[6] ? ffull : rxrdy;
endmodule

`default_nettype wire
