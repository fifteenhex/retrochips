// mc68901_usart.sv - the MC68901's USART: one full-duplex channel.
//
// Sources: Motorola MC68901 data sheet ADI-984 (Jan 1984) section 6,
// pp. 6-1..6-8, and the 1988 Technical Summary (M68000 Family Reference
// pp. 8-52..8-55), which corrects it in places. doc/mc68901.md has every
// fact with its page and lists what neither settles.
//
// CLOCKS. The receiver and transmitter are clocked by their own pins, RC
// and TC, which arrive here as one-`clk` edge pulses. "The receiver will
// sample the serial data on the rising edge of the receiver clock" (6.1);
// the transmitter's output changes on the FALLING edge of TC (Table 7.7,
// no. 42 "Serial Output Data Valid from Falling Edge of TC"). UCR bit 7
// selects divide-by-one (one bit per clock) or divide-by-16. In loopback
// (TSR H = L = 1) the receiver takes the transmitter's line and TC
// (6.3.2), sampling on TC's rising edge.
//
// RECEIVER, asynchronous, divide-by-16 (6.1, 6.1.1). A falling edge on
// the line is state 0; "any transition must be stable for three positive
// receive clock edges to be considered valid" (CIP sets there) "then a
// valid zero-to-one transition must not occur for at least eight
// additional positive clock edges", so a line that goes high before state
// 8 is a false start. Every bit is sampled at state 8 of its cell_len. The
// resynchronisation logic: "when a valid transition is detected, an
// internal counter is reset to state zero. Transition checking is then
// inhibited until state four", so a transition at state 4 or later
// restarts the cell_len (UNVERIFIED: whether a mid-character transition must
// also be stable for three edges; here one sample is enough). Divide-by-
// one: the first low sample is the start bit and each later rising edge a
// bit. Only the first stop bit is checked.
//
// A complete word goes to the receive buffer unless the buffer is full
// (overrun: the word is lost and OE sets when the buffer is next read,
// 6.2.2 OE) or OE is waiting to be read ("New data words will not be
// assembled until the RSR is read"). A break -- "an all zero data word
// with no stop bit" (6.2.2 B) -- sets B instead, and the receiver waits
// for the line to go high; B clears, with a second interrupt, once the
// line has gone high AND the RSR has been read since the break began. A
// break that arrives while the buffer is full sets B when it is read
// (6.2.3). (UNVERIFIED: a break word does not set BF; the data sheet
// says only that B is set "when the word transferred to the receive
// buffer is a break indication".)
//
// RECEIVER INTERRUPTS (6.2.1, and the Technical Summary's list, which
// adds the frame error the 1984 text left out): one per word, on the
// ERROR channel when the word has an error (PE, FE) or the event is an
// error (overrun, break, end of break, sync found) and that channel is
// enabled (`err_en`), else on the BUFFER FULL channel.
//
// TRANSMITTER (6.3, 6.3.2 TSR). Writing TE = 1 forces SO to the H/L
// state for a bit time, then "a one bit will be transmitted before the
// transmission of the word in the transmit shift register is begun"; the
// buffer is then looked at every bit time. A word moves to the shift
// register at a bit boundary (BE sets: the buffer-empty interrupt), goes
// out start, data LSB first, parity, stop(s), and a word waiting at the
// end of the stop bits follows at once. A word that ends with the buffer
// empty is an UNDERRUN (UE, transmit-error interrupt). Clearing TE lets a
// word in progress finish, then sets END (transmit-error interrupt); with
// nothing in progress END sets at once. With AT set the receiver is then
// enabled and AT clears. B sends zeros with no stop bit, after the word
// in progress, at once if there is none, with a transmit-error interrupt
// at every character boundary (the Technical Summary: "the contents of
// the TSR are not affected"); clearing B sends one stop bit and resumes.
// TE cleared during a break stops it at the next boundary with no stop
// bit.
//
// SYNCHRONOUS FORMAT (UCR ST1,ST0 = 00; 6.1.2, RSR F/S, M, SS). Words of
// the word length plus parity, no start or stop bits. The receiver
// searches (F/S = 0) by comparing every bit position against SCR; a match
// sets F/S (an error-channel interrupt) and starts the word counter.
// Words matching SCR set M and are dropped unless SS is set. The
// transmitter sends SCR while it has nothing else, flagging the first
// such word after data as an underrun. With parity, a word length of
// eight gets a computed parity bit and a shorter one sends SCR's next bit
// as its parity (6.1.2). UNVERIFIED: F/S is cleared by a word that does
// not match (Figure 6-3 says so) while the word counter carries on; the
// receiver searches again only when F/S is written zero.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module mc68901_usart (
    input  var logic       clk,
    input  var logic       por,       // power-on: everything defined
    input  var logic       rst,       // power-on or RESET pin
    input  var logic       tc_rise,   // TC rising edge (one clk)
    input  var logic       tc_fall,   // TC falling edge (one clk)
    input  var logic       rc_rise,   // RC rising edge (one clk)
    input  var logic       si,        // SI level, synchronised

    input  var logic [7:0] din,
    input  var logic       wr_scr,
    input  var logic       wr_ucr,
    input  var logic       wr_rsr,
    input  var logic       wr_tsr,
    input  var logic       wr_udr,
    input  var logic       rd_rsr,    // side effects of reads (one clk)
    input  var logic       rd_tsr,
    input  var logic       rd_udr,
    input  var logic       err_en,    // receive-error channel enabled (IERA bit 3)

    output var logic [7:0] scr,
    output var logic [7:0] ucr,
    output var logic [7:0] rsr,
    output var logic [7:0] tsr,
    output var logic [7:0] rbuf,

    output var logic       so,
    output var logic       so_oe,
    output var logic       rr_n,      // receiver ready: the buffer is full
    output var logic       tr_n,      // transmitter ready: the buffer is empty

    output var logic       ev_rx_full,
    output var logic       ev_rx_err,
    output var logic       ev_tx_empty,
    output var logic       ev_tx_err
);
    // ---- format (UCR, Figure 6-2) --------------------------------------
    logic [6:0] ucr_q;                       // UCR bits 7..1
    assign ucr = {ucr_q, 1'b0};
    wire       clk16 = ucr_q[6];
    wire [3:0] nbits = 4'd8 - {2'b00, ucr_q[5:4]};
    wire [1:0] st    = ucr_q[3:2];
    wire       sync  = st == 2'b00;
    wire       pen   = ucr_q[1];
    wire       even  = ucr_q[0];
    wire [3:0] wlen  = nbits + {3'b000, pen};  // a synchronous word
    wire [7:0] dmask = 8'hFF >> (4'd8 - nbits);

    function automatic logic par_of(input logic [7:0] d, input logic [7:0] m,
                                    input logic ev);
        // odd parity: the bit that makes the ones odd (E/O = 0)
        par_of = ev ? ^(d & m) : ~^(d & m);
    endfunction

    // ---- registers -----------------------------------------------------
    logic be, ue, at, endf, brk, h, l, te;
    assign tsr = {be, ue, at, endf, brk, h, l, te};
    wire lb = h && l;

    logic bf, oe, pe_f, fe_f, b_f, fs, m_f, cip, ss, re;
    assign rsr = {bf, oe, pe_f, fe_f, sync ? fs : b_f, sync ? m_f : cip, ss, re};
    assign rr_n = !bf;
    assign tr_n = !be;

    logic [7:0] tbuf;

    // ---- transmitter ---------------------------------------------------
    typedef enum logic [3:0] {
        T_OFF, T_LEAD, T_MARK, T_IDLE, T_START, T_DATA, T_PAR, T_STOP,
        T_BRK, T_BSTOP, T_SYNC
    } tst_t;
    tst_t       tst;
    logic [4:0] tph;          // TC falling edges into the current bit
    logic [3:0] tbit;
    logic [8:0] tsh;          // the word being sent, LSB first
    logic [8:0] bcnt;         // TC edges into a break character
    logic       tline;
    logic       had_data;     // the last synchronous word was data

    wire [4:0] cell_len     = clk16 ? 5'd16 : 5'd1;
    wire [5:0] stop_len = clk16 ? (st == 2'b01 ? 6'd16 : st == 2'b10 ? 6'd24 : 6'd32)
                                : (st == 2'b11 ? 6'd2 : 6'd1);
    // TC falling edges in one character: start, data, parity, stop(s)
    wire [8:0] char_len = ({5'd0, 4'd1 + nbits + {3'b000, pen}}) * {4'd0, cell_len} +
                          {3'd0, stop_len};
    wire [5:0] cur_len  = (tst == T_STOP) ? stop_len : {1'b0, cell_len};
    wire       bit_end  = tc_fall && ({1'b0, tph} == cur_len - 6'd1);

    // the next word for the synchronous transmitter, and its parity bit
    wire [7:0] sync_w   = !be ? tbuf : scr;
    wire       sync_par = (be && nbits != 4'd8) ? scr[nbits[2:0]]
                                                : par_of(sync_w, dmask, even);

    wire te_set = wr_tsr && din[0] && !te;

    always_ff @(posedge clk) begin
        if (rst) begin
            tst      <= T_OFF;
            tph      <= 5'd0;
            tbit     <= 4'd0;
            tline    <= 1'b1;
            bcnt     <= 9'd0;
            had_data <= 1'b0;
        end else begin
            if (tc_fall)
                tph <= bit_end ? 5'd0 : tph + 5'd1;
            case (tst)
                T_OFF:
                    if (te_set) begin
                        tst <= T_LEAD;
                        tph <= 5'd0;
                    end
                T_LEAD:
                    if (!te) tst <= T_OFF;
                    else if (bit_end) begin
                        tst   <= T_MARK;
                        tline <= 1'b1;
                    end
                T_MARK:
                    if (!te) tst <= T_OFF;
                    else if (bit_end) begin
                        tbit <= 4'd0;
                        if (sync) begin
                            tst   <= T_SYNC;
                            tsh   <= {sync_par, sync_w};
                            tline <= sync_w[0];
                            had_data <= !be;
                        end else if (brk) begin
                            tst   <= T_BRK;
                            tline <= 1'b0;
                            bcnt  <= 9'd0;
                        end else if (!be) begin
                            tst   <= T_START;
                            tsh   <= {1'b0, tbuf};
                            tline <= 1'b0;
                        end else
                            tst <= T_IDLE;
                    end
                T_IDLE:
                    if (!te) tst <= T_OFF;
                    else if (brk) begin
                        tst   <= T_BRK;
                        tline <= 1'b0;
                        tph   <= 5'd0;
                        bcnt  <= 9'd0;
                    end else if (bit_end && !be) begin
                        tst   <= T_START;
                        tsh   <= {1'b0, tbuf};
                        tline <= 1'b0;
                    end
                T_START:
                    if (bit_end) begin
                        tst   <= T_DATA;
                        tbit  <= 4'd0;
                        tline <= tsh[0];
                    end
                T_DATA:
                    if (bit_end) begin
                        if (tbit + 4'd1 == nbits) begin
                            tst   <= pen ? T_PAR : T_STOP;
                            tline <= pen ? par_of(tsh[7:0], dmask, even) : 1'b1;
                        end else begin
                            tbit  <= tbit + 4'd1;
                            tline <= tsh[tbit + 4'd1];
                        end
                    end
                T_PAR:
                    if (bit_end) begin
                        tst   <= T_STOP;
                        tline <= 1'b1;
                    end
                T_STOP, T_BSTOP:
                    if (bit_end) begin
                        if (!te) begin
                            tst <= T_OFF;
                        end else if (brk) begin
                            tst   <= T_BRK;
                            tline <= 1'b0;
                            bcnt  <= 9'd0;
                        end else if (!be) begin
                            tst   <= T_START;
                            tsh   <= {1'b0, tbuf};
                            tline <= 1'b0;
                        end else begin
                            tst   <= T_IDLE;
                            tline <= 1'b1;
                        end
                    end
                T_BRK:
                    if (tc_fall) begin
                        if (bcnt + 9'd1 == char_len) begin
                            bcnt <= 9'd0;
                            if (!te)
                                tst <= T_OFF;
                            else if (!brk) begin
                                tst   <= T_BSTOP;
                                tline <= 1'b1;
                                tph   <= 5'd0;
                            end
                        end else
                            bcnt <= bcnt + 9'd1;
                    end
                T_SYNC:
                    if (bit_end) begin
                        if (tbit + 4'd1 == wlen) begin
                            tbit <= 4'd0;
                            if (!te)
                                tst <= T_OFF;
                            else begin
                                tsh      <= {sync_par, sync_w};
                                tline    <= sync_w[0];
                                had_data <= !be;
                            end
                        end else begin
                            tbit  <= tbit + 4'd1;
                            tline <= tsh[tbit + 4'd1];
                        end
                    end
                default: tst <= T_OFF;
            endcase
        end
    end

    // Events of the transmitter, decided from the state on the clock they
    // happen (the same conditions as the transitions above).
    wire tx_word_end = (tst == T_STOP || tst == T_BSTOP) && bit_end;
    wire sync_word_end = tst == T_SYNC && bit_end && tbit + 4'd1 == wlen;
    wire load_async = te && !brk && !be &&
                      (((tst == T_IDLE || tst == T_MARK) && bit_end && !sync) ||
                       tx_word_end);
    wire load_sync  = te && !be &&
                      ((tst == T_MARK && bit_end && sync) || sync_word_end);
    wire xfer       = load_async || load_sync;
    // an underrun: a word ends and nothing is waiting
    wire underrun   = te && ((tx_word_end && !brk && be && tst == T_STOP) ||
                             (tst == T_BSTOP && bit_end && be) ||
                             (sync_word_end && be && had_data));
    wire brk_char   = tst == T_BRK && tc_fall && bcnt + 9'd1 == char_len;
    wire went_off   = (tst != T_OFF) && (
                         ((tst == T_LEAD || tst == T_MARK || tst == T_IDLE) && !te) ||
                         (tx_word_end && !te) ||
                         (brk_char && !te) ||
                         (sync_word_end && !te));

    assign ev_tx_empty = xfer;
    assign ev_tx_err   = underrun || went_off || brk_char;

    always_ff @(posedge clk) begin
        if (por) begin
            be <= 1'b1; ue <= 1'b0; at <= 1'b0; endf <= 1'b1;
            brk <= 1'b0; h <= 1'b0; l <= 1'b0; te <= 1'b0;
            tbuf <= 8'd0;
        end else if (rst) begin
            // RESET leaves the TSR alone but disables the transmitter
            // (2.2.3; TE "CLEARED b) Reset", Figure 6-4)
            te <= 1'b0; ue <= 1'b0; at <= 1'b0; endf <= 1'b1;
        end else begin
            if (wr_udr) begin
                tbuf <= din;
                be   <= 1'b0;
            end
            if (xfer)
                be <= 1'b1;
            if (rd_tsr)
                ue <= 1'b0;
            if (underrun)
                ue <= 1'b1;
            if (wr_tsr) begin
                at  <= din[5];
                brk <= din[3];
                h   <= din[2];
                l   <= din[1];
                te  <= din[0];
                if (!din[0])
                    ue <= 1'b0;
                if (din[0] && !te)
                    endf <= 1'b0;
            end
            if (went_off) begin
                endf <= 1'b1;
                at   <= 1'b0;
            end
        end
    end
    wire turnaround = went_off && at;

    // SO: the H/L state while the transmitter is off and through its
    // first bit time; loopback holds it high (6.3.2).
    // "This output is in a high-impedance state after a device reset"
    // (TS p. 8-43) although RESET leaves H and L alone: held so until the
    // TSR is next written (UNVERIFIED).
    logic so_hiz;
    always_ff @(posedge clk) begin
        if (rst)
            so_hiz <= 1'b1;
        else if (wr_tsr)
            so_hiz <= 1'b0;
    end
    always_comb begin
        if (so_hiz) begin
            so    = 1'b1;
            so_oe = 1'b0;
        end else if (tst == T_OFF || tst == T_LEAD) begin
            so    = h;
            so_oe = h || l;
        end else begin
            so    = tline;
            so_oe = 1'b1;
        end
    end

    // ---- receiver ------------------------------------------------------
    wire rclk  = lb ? tc_rise : rc_rise;
    wire rline = lb ? tline   : si;

    typedef enum logic [2:0] { R_IDLE, R_START, R_BITS, R_BRK, R_SYNC } rst_t;
    rst_t       rs;
    logic [3:0] rph;
    logic [3:0] rbit;
    logic [7:0] rsh;
    logic       rpar;
    logic       rprev;        // the line at the previous receive clock
    logic [7:0] ssh;          // synchronous: the last eight bits, newest on top
    logic       synced;       // synchronous: the word counter is running
    logic       ovr_pend, brk_pend, brk_read, brk_high;

    // divide-by-16 cell_len phase: a transition at state 4 or later restarts
    // the cell_len; a sample is taken as the phase reaches 8
    wire       trans   = rline != rprev;
    wire [3:0] rph_nxt = (clk16 && trans && rph >= 4'd4) ? 4'd0 : rph + 4'd1;
    wire       sample  = rclk && (clk16 ? rph_nxt == 4'd8 : 1'b1);

    // the word as received when its last bit is sampled now
    wire [7:0] wdata   = rsh & dmask;
    wire       w_pe    = pen && (rpar != par_of(wdata, dmask, even));
    wire       w_stop  = rline;
    wire       w_brk   = wdata == 8'd0 && !w_stop && !(pen && rpar);
    wire       last_async = rs == R_BITS && sample && rbit == nbits + {3'b000, pen};

    // synchronous words
    wire [8:0] snew    = {rline, ssh};
    wire [8:0] sword   = snew >> (4'd9 - wlen);
    // a word of eight bits with parity is compared on its data bits; a
    // shorter one carries its parity in SCR and is compared whole
    wire [8:0] smask   = (nbits == 4'd8) ? 9'h0FF : (9'h1FF >> (4'd9 - wlen));
    wire       s_match = (sword & smask) == ({1'b0, scr} & smask);
    wire       s_bit   = rs == R_SYNC && sample;
    wire       s_found = s_bit && !synced && s_match;
    wire       s_word  = s_bit && synced && rbit + 4'd1 == wlen;
    wire [7:0] s_data  = sword[7:0] & dmask;
    wire       s_pe    = pen && (sword[nbits] != par_of(s_data, dmask, even));

    wire hold_off = oe || ovr_pend;
    // a word for the buffer: asynchronous, or synchronous and not stripped
    wire a_word  = last_async && !w_brk;
    wire s_load  = s_word && (!s_match || ss);
    wire got     = a_word || s_load;
    wire g_pe    = a_word ? w_pe : s_pe;
    wire g_fe    = a_word && !w_stop;
    wire [7:0] g_data = a_word ? wdata : s_data;
    wire load    = got && !hold_off && !bf;
    wire overrun = got && !hold_off && bf;
    wire brk_new = last_async && w_brk && !b_f && !brk_pend;
    wire brk_end = b_f && brk_read && brk_high;
    wire rd_sets_oe = rd_udr && bf && ovr_pend;
    wire rd_sets_b  = rd_udr && bf && brk_pend;

    wire err_word  = load && (g_pe || g_fe);
    wire err_other = (brk_new && !bf) || brk_end || rd_sets_oe || rd_sets_b || s_found;
    assign ev_rx_err  = re && err_en && (err_word || err_other);
    assign ev_rx_full = re && ((load && !(g_pe || g_fe)) ||
                               (!err_en && (err_word || err_other)));

    wire re_now = re && !(wr_rsr && !din[0]);

    always_ff @(posedge clk) begin
        if (rst || !re_now) begin
            rs       <= R_IDLE;
            rph      <= 4'd0;
            rbit     <= 4'd0;
            synced   <= 1'b0;
            bf <= 1'b0; oe <= 1'b0; pe_f <= 1'b0; fe_f <= 1'b0;
            b_f <= 1'b0; fs <= 1'b0; m_f <= 1'b0; cip <= 1'b0;
            ovr_pend <= 1'b0; brk_pend <= 1'b0;
            brk_read <= 1'b0; brk_high <= 1'b0;
            rprev    <= 1'b1;
            rsh      <= 8'd0;
            rpar     <= 1'b0;
            ssh      <= 8'd0;
        end else begin
            if (rclk)
                rprev <= rline;
            case (rs)
                R_IDLE:
                    if (sync) begin
                        rs  <= R_SYNC;
                        rph <= 4'd0;
                    end else if (rclk && !rline) begin
                        rph  <= 4'd0;
                        rbit <= 4'd0;
                        // divide-by-one: this sample is the start bit
                        rs   <= R_START;
                        if (!clk16) begin
                            rs  <= R_BITS;
                            cip <= 1'b1;
                        end
                    end
                R_START:
                    if (rclk) begin
                        rph <= rph + 4'd1;
                        if (rline) begin
                            rs  <= R_IDLE;          // a false start
                            cip <= 1'b0;
                        end else if (rph + 4'd1 == 4'd2)
                            cip <= 1'b1;            // stable for three edges
                        else if (rph + 4'd1 == 4'd8)
                            rs  <= R_BITS;
                    end
                R_BITS:
                    if (rclk) begin
                        rph <= rph_nxt;
                        if (sample) begin
                            if (rbit < nbits)
                                rsh[rbit[2:0]] <= rline;
                            else if (pen && rbit == nbits)
                                rpar <= rline;
                            rbit <= rbit + 4'd1;
                            if (last_async) begin
                                cip <= 1'b0;
                                rs  <= w_brk ? R_BRK : R_IDLE;
                            end
                        end
                    end
                R_BRK:
                    if (rclk && rline) begin
                        brk_high <= 1'b1;
                        rs       <= R_IDLE;
                    end
                R_SYNC:
                    if (!sync)
                        rs <= R_IDLE;
                    else if (rclk) begin
                        rph <= rph_nxt;
                        if (sample) begin
                            ssh <= snew[8:1];
                            if (s_found) begin
                                synced <= 1'b1;
                                rbit   <= 4'd0;
                            end else if (synced)
                                rbit <= (rbit + 4'd1 == wlen) ? 4'd0 : rbit + 4'd1;
                        end
                    end
                default: rs <= R_IDLE;
            endcase
            if (rs == R_START || rs == R_IDLE)
                rsh <= 8'd0;

            // ---- RSR flags ----
            if (rd_udr) begin
                bf <= 1'b0;
                if (bf && ovr_pend) begin
                    oe       <= 1'b1;
                    ovr_pend <= 1'b0;
                end
                if (bf && brk_pend) begin
                    b_f      <= 1'b1;
                    brk_pend <= 1'b0;
                    brk_read <= 1'b0;
                end
            end
            if (load) begin
                bf   <= 1'b1;
                pe_f <= g_pe;
                fe_f <= g_fe;
                m_f  <= s_word && s_match;
            end
            if (overrun)
                ovr_pend <= 1'b1;
            if (brk_new) begin
                if (bf)
                    brk_pend <= 1'b1;
                else begin
                    b_f      <= 1'b1;
                    brk_read <= 1'b0;
                end
                brk_high <= 1'b0;
            end
            if (rd_rsr) begin
                oe <= 1'b0;
                if (b_f)
                    brk_read <= 1'b1;
            end
            if (brk_end)
                b_f <= 1'b0;
            if (s_found)
                fs <= 1'b1;
            else if (s_word && !s_match)
                fs <= 1'b0;
            if (wr_rsr && sync && !din[3]) begin
                fs     <= 1'b0;
                synced <= 1'b0;
            end else if (wr_rsr && sync && din[3])
                fs <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            re <= 1'b0;
            ss <= 1'b0;
        end else begin
            if (wr_rsr) begin
                re <= din[0];
                ss <= din[1];
            end
            if (turnaround)
                re <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (por)
            rbuf <= 8'd0;
        else if (load)
            rbuf <= g_data;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            ucr_q <= 7'd0;
            scr   <= 8'd0;
        end else begin
            if (wr_ucr)
                ucr_q <= din[7:1];
            // "unused bits in the synchronous character register are
            // zeroed out" (6.1.2): the word length, plus the parity bit a
            // short word carries in SCR
            if (wr_scr)
                scr <= din & (8'hFF >> (4'd8 - (nbits + {3'b000, pen && nbits != 4'd8})));
        end
    end
endmodule

`default_nettype wire
