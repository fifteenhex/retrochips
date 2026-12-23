// z85c30_chan.sv - one channel of the Z85C30 SCC: its registers, baud
// rate generator, asynchronous transmitter and receiver, the three-deep
// receive FIFO and the external/status latches.
//
// The bus decode, the register pointer, the two shared registers (WR2,
// WR9) and the interrupt daisy chain are in z85c30.sv; this module is
// told which register is written (`wreg`, 8 = the transmit buffer) and
// when the receive buffer is read (`rd_pop`), and reports its read
// registers and its three interrupt-pending bits.
//
// Clocks. `pclk_en` is one clk per PCLK cycle, `rtxc_ev` one clk per
// RTxC cycle. The baud rate generator counts one of the two (WR14 D1);
// the receiver and transmitter each run on a clock chosen by WR11 (RTxC,
// TRxC or the baud rate generator; the DPLL is not modelled). A "clock
// event" below is one cycle of that clock; the clock mode (WR4 D7..D6)
// makes a bit cell 1, 16, 32 or 64 of them.
//
// Resets. `por` is the power-on reset (every register defined); `hrst`
// is a hardware reset (por, or WR9 = 11xxxxxx) and `crst` a channel
// reset (hrst, or this channel's WR9 reset command). What each one
// leaves alone is the data sheet's Figure 3-8 (doc/z85c30.md).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module z85c30_chan #(
    // RTxC cycles per bit cell of the synchronous transmitter (see
    // "SYNCHRONOUS MODES" below); 1 is RTxC itself
    parameter int SYNC_CELL = 1
) (
    input  var logic       clk,
    input  var logic       por,
    input  var logic       hrst,
    input  var logic       crst,
    input  var logic       pclk_en,
    input  var logic       rtxc_ev,

    // register access, decoded by the top
    input  var logic       wr,        // a write to this channel this clk
    input  var logic [3:0] wreg,      // which register (8 = transmit buffer)
    input  var logic [7:0] din,
    input  var logic       rd_pop,    // RR8 read this clk

    // pins (the n suffix is the active-low pin, as named on the part)
    input  var logic       rxd,
    output var logic       txd,
    output var logic       rts_n,
    input  var logic       cts_n,
    output var logic       dtr_req_n,
    input  var logic       dcd_n,
    input  var logic       trxc_in,
    output var logic       trxc_out,
    output var logic       trxc_oe,
    input  var logic       sync_n_in,
    output var logic       sync_n_out,
    output var logic       sync_n_oe,
    output var logic       wreq_n_out,
    output var logic       wreq_oe,

    // byte-level host side
    output var logic       tx_char_valid,
    output var logic [7:0] tx_char,
    input  var logic       rx_char_valid,
    input  var logic [7:0] rx_char,
    output var logic       rx_char_ready,

    // to the top
    output var logic [7:0] rr0,
    output var logic [7:0] rr1,
    output var logic [7:0] rr10,
    output var logic [7:0] rr12,
    output var logic [7:0] rr13,
    output var logic [7:0] rr15,
    output var logic [7:0] rx_data,
    output var logic       ip_rx,
    output var logic       ip_tx,
    output var logic       ip_ext,
    output var logic       rx_special  // the Rx source is a special condition
);

    // ---- write registers -------------------------------------------------

    logic [7:0] wr1, wr3, wr4, wr5, wr11, wr12, wr13;
    logic [7:1] wr15;   // D0 reads 0 on the Z85C30 (no WR7 prime here)
    logic [4:0] wr14;   // D7..D5 are DPLL commands, not stored

    wire w0  = wr && wreg == 4'd0;
    wire w1  = wr && wreg == 4'd1;
    wire w14 = wr && wreg == 4'd14;
    wire w8  = wr && wreg == 4'd8;

    wire [2:0] cmd     = din[5:3];
    wire       c_rstes = w0 && cmd == 3'd2;   // reset ext/status interrupts
    wire       c_rxnxt = w0 && cmd == 3'd4;   // enable int on next Rx char
    wire       c_rsttx = w0 && cmd == 3'd5;   // reset TxINT pending
    wire       c_errst = w0 && cmd == 3'd6;   // error reset
    wire       c_eomrs = w0 && din[7:6] == 2'b11;  // reset Tx underrun/EOM

    always_ff @(posedge clk) begin
        if (por) begin
            wr1 <= '0; wr3 <= '0; wr4 <= 8'h04; wr5 <= '0;
            wr11 <= 8'h08; wr12 <= '0; wr13 <= '0; wr14 <= '0; wr15 <= 7'h7c;
        end else if (crst) begin
            // Figure 3-8: the bits shown as "." keep their value.
            wr1  <= wr1 & 8'b0010_0100;
            wr3  <= wr3 & 8'b1111_1110;
            wr4  <= wr4 | 8'b0000_0100;
            wr5  <= wr5 & 8'b0110_0001;
            if (hrst) wr11 <= 8'h08;
            wr14 <= hrst ? 5'b00000 : (wr14 & 5'b00011);
            wr15 <= 7'h7c;
        end else if (wr) begin
            unique case (wreg)
                4'd1:  wr1  <= din;
                4'd3:  wr3  <= din;
                4'd4:  wr4  <= din;
                4'd5:  wr5  <= din;
                4'd11: wr11 <= din;
                4'd12: wr12 <= din;
                4'd13: wr13 <= din;
                4'd14: wr14 <= din[4:0];
                4'd15: wr15 <= din[7:1];
                // WR0 commands are decoded below. WR6 and WR7 (sync
                // characters) and WR10 (sync options and the NRZI/FM
                // encodings) have no effect in an NRZ asynchronous
                // channel and are not stored.
                default: ;
            endcase
        end
    end

    wire        async    = wr4[3:2] != 2'b00;
    wire        loopback = wr14[4];
    wire        echo     = wr14[3];
    wire        auto_en  = wr3[5];
    wire [15:0] tc       = {wr13, wr12};

    // clock factor: a bit cell is f clock events; half is f/2
    logic [6:0] f;
    always_comb begin
        unique case (wr4[7:6])
            2'd0: f = 7'd1;
            2'd1: f = 7'd16;
            2'd2: f = 7'd32;
            2'd3: f = 7'd64;
        endcase
    end
    wire [6:0] half = {1'b0, f[6:1]};

    // ---- pins in ---------------------------------------------------------

    logic cts_lvl, dcd_lvl, sync_lvl, rxd_now, trxc_rise;
    rc_sync u_cts  (.clk, .rst(por), .tick(pclk_en), .pin(cts_n),
                    .level(cts_lvl), .now(), .rise(), .fall());
    rc_sync u_dcd  (.clk, .rst(por), .tick(pclk_en), .pin(dcd_n),
                    .level(dcd_lvl), .now(), .rise(), .fall());
    rc_sync u_sync (.clk, .rst(por), .tick(pclk_en), .pin(sync_n_in),
                    .level(sync_lvl), .now(), .rise(), .fall());
    rc_sync u_rxd  (.clk, .rst(por), .tick(pclk_en), .pin(rxd),
                    .level(), .now(rxd_now), .rise(), .fall());
    // TRxC as a clock input: every rising edge, sampled at clk rate
    rc_sync u_trxc (.clk, .rst(por), .tick(1'b1), .pin(trxc_in),
                    .level(), .now(), .rise(trxc_rise), .fall());

    wire cts_act  = !cts_lvl;
    wire dcd_act  = !dcd_lvl;
    // RR0 D4: the /SYNC pin in asynchronous mode (forced 0 with the
    // crystal); in a synchronous mode it is Sync/Hunt, 1 while the
    // receiver hunts. Enter Hunt (WR3 D4) and a disabled receiver set it;
    // only a received flag or sync character would clear it, and nothing
    // is ever received synchronously here, so the line reads idle.
    logic hunt;
    always_ff @(posedge clk) begin
        if (crst) hunt <= 1'b1;
        else if (wr && wreg == 4'd3 && (din[4] || !din[0])) hunt <= 1'b1;
    end
    wire sync_act = async ? !wr11[7] && !sync_lvl : hunt;

    // ---- baud rate generator --------------------------------------------
    //
    // A 16-bit down counter loaded from the time constant. On reaching
    // zero the output toggles and the next count reloads, so each half
    // of the output is TC+2 source clocks and the rate is
    // source / (2 * (TC + 2)). Enabling it loads the counter and sets the
    // output high, and counting starts two source clocks later (the
    // enable is synchronised to the generator clock); disabling is
    // immediate and holds the state.

    logic [15:0] brg_cnt;
    logic        brg_rl, brg_out;
    logic [1:0]  brg_sync;

    wire brg_src  = wr14[1] ? pclk_en : rtxc_ev;
    wire brg_on   = wr14[0];
    wire brg_run  = brg_on && brg_src && brg_sync[1];
    wire brg_zero = brg_cnt == 16'd0 && !brg_rl;
    // one generator clock per output period, at its rising edge
    wire brg_ev   = brg_run && brg_zero && !brg_out;

    always_ff @(posedge clk) begin
        if (hrst) begin
            // the zero count signal is forced active by a hardware reset
            brg_cnt <= '0; brg_rl <= 1'b0; brg_out <= 1'b1; brg_sync <= '0;
        end else if (w14 && din[0] && !brg_on) begin
            brg_cnt <= tc; brg_rl <= 1'b0; brg_out <= 1'b1; brg_sync <= '0;
        end else if (brg_on && brg_src) begin
            if (!brg_sync[1]) begin
                brg_sync <= {brg_sync[0], 1'b1};
            end else if (brg_rl) begin
                brg_cnt <= tc;
                brg_rl  <= 1'b0;
            end else if (brg_cnt == 16'd0) begin
                brg_out <= !brg_out;
                brg_rl  <= 1'b1;
            end else begin
                brg_cnt <= brg_cnt - 16'd1;
            end
        end
    end

    // ---- clock selection (WR11) -----------------------------------------

    wire trxc_is_in = wr11[6:5] == 2'b01 || wr11[4:3] == 2'b01 || !wr11[2];
    wire trxc_ev    = trxc_is_in && trxc_rise;

    // the synchronous bit cell: SYNC_CELL RTxC cycles
    logic [7:0] sy_cnt;
    always_ff @(posedge clk) begin
        if (crst || async) sy_cnt <= 8'd0;
        else if (rtxc_ev)
            sy_cnt <= (sy_cnt == 8'(SYNC_CELL - 1)) ? 8'd0 : sy_cnt + 8'd1;
    end

    logic rx_ev, tx_ev;
    always_comb begin
        unique case (wr11[6:5])
            2'd0: rx_ev = rtxc_ev;
            2'd1: rx_ev = trxc_ev;
            2'd2: rx_ev = brg_ev;
            2'd3: rx_ev = 1'b0;     // DPLL: not modelled
        endcase
        unique case (wr11[4:3])
            2'd0: tx_ev = rtxc_ev;
            2'd1: tx_ev = trxc_ev;
            2'd2: tx_ev = brg_ev;
            2'd3: tx_ev = 1'b0;     // DPLL: not modelled
        endcase
        if (!async) tx_ev = rtxc_ev && sy_cnt == 8'd0;   // synchronous: see tx_en
    end

    assign trxc_oe = !trxc_is_in;
    always_comb begin
        unique case (wr11[1:0])
            2'd1:    trxc_out = (wr11[4:3] == 2'd2) ? brg_out : 1'b1;
            2'd2:    trxc_out = brg_out;
            default: trxc_out = 1'b1;   // crystal and DPLL: not modelled
        endcase
    end

    // ---- transmitter -----------------------------------------------------

    logic [7:0] tx_buf;
    logic       tx_full, tx_busy, tx_stop, tx_line, all_sent, tx_ipf, tx_eom;
    logic [8:0] tx_sh;       // bits still to send after the current one
    logic [3:0] tx_left;     // how many of them
    logic [6:0] tx_cnt;      // clock events left in this cell, less one
    logic [7:0] tx_data;     // the character in the shifter, for the host

    // SYNCHRONOUS MODES (SDLC: LocalTalk) are not modelled on the wire,
    // but enough of the transmitter runs that a driver's frame completes
    // (doc/z85c30.md, "Synchronous modes, the minimum"): with Tx enabled
    // each character is shifted out -- in the asynchronous framing, which
    // nothing on this board listens to -- clocked by RTxC whatever WR11
    // selects, so the DPLL and an unconnected TRxC cannot stall it. A bit
    // cell is SYNC_CELL RTxC cycles: 1 shifts at RTxC itself; 16 is the
    // DPLL's cell in FM mode, LocalTalk's 230.4 kbit/s from a 3.6864 MHz
    // RTxC, and a driver that resets Tx Underrun/EOM after writing a
    // frame's last character needs that character still on its way.
    wire tx_en = async ? wr5[3] && (!auto_en || cts_act || loopback || echo)
                       : wr5[3];

    // Data bits for WR5 D6..D5; "five or less" takes the count from the
    // data (Table 7-3: leading ones, then a zero, then the bits).
    logic [3:0] tx_nd;
    always_comb begin
        unique case (wr5[6:5])
            2'd1: tx_nd = 4'd7;
            2'd2: tx_nd = 4'd6;
            2'd3: tx_nd = 4'd8;
            2'd0: tx_nd = !tx_buf[7] ? 4'd5 : !tx_buf[6] ? 4'd4 :
                          !tx_buf[5] ? 4'd3 : !tx_buf[4] ? 4'd2 : 4'd1;
        endcase
    end
    wire [7:0] tx_mask = 8'hff >> (4'd8 - tx_nd);
    wire [7:0] tx_d    = tx_buf & tx_mask;
    // even parity (WR4 D1 = 1) makes the ones count even
    wire       tx_par  = wr4[1] ? ^tx_d : !(^tx_d);
    wire [8:0] tx_frame = {1'b0, tx_d} | ({8'd0, tx_par} << tx_nd);

    // stop length in clock events, less one: 1, 1.5 or 2 cells
    logic [6:0] tx_stopm1;
    always_comb begin
        unique case (wr4[3:2])
            2'd2:    tx_stopm1 = f + half - 7'd1;
            2'd3:    tx_stopm1 = {f[5:0], 1'b0} - 7'd1;
            default: tx_stopm1 = f - 7'd1;
        endcase
    end

    wire tx_done = tx_ev && tx_busy && tx_stop && tx_cnt == 7'd0;
    wire tx_load = tx_ev && tx_full && tx_en && (!tx_busy || tx_done);

    always_ff @(posedge clk) begin
        tx_char_valid <= 1'b0;
        if (crst) begin
            tx_full <= 1'b0; tx_busy <= 1'b0; tx_stop <= 1'b0; tx_line <= 1'b1;
            all_sent <= 1'b0; tx_ipf <= 1'b0; tx_cnt <= '0; tx_left <= '0;
            tx_sh <= '0;
            if (por) begin
                tx_buf <= '0; tx_data <= '0; tx_char <= '0;
            end
        end else begin
            if (tx_load) begin
                // the start bit begins on this clock event
                tx_sh   <= tx_frame;
                tx_left <= tx_nd + {3'd0, wr4[0]};
                tx_data <= tx_d;
                tx_busy <= 1'b1;
                tx_stop <= 1'b0;
                tx_line <= 1'b0;
                tx_cnt  <= f - 7'd1;
                all_sent <= 1'b0;
            end else if (tx_ev && tx_busy) begin
                if (tx_cnt != 7'd0) begin
                    tx_cnt <= tx_cnt - 7'd1;
                end else if (!tx_stop) begin
                    if (tx_left != 4'd0) begin
                        tx_line <= tx_sh[0];
                        tx_sh   <= {1'b0, tx_sh[8:1]};
                        tx_left <= tx_left - 4'd1;
                        tx_cnt  <= f - 7'd1;
                    end else begin
                        tx_line <= 1'b1;
                        tx_stop <= 1'b1;
                        tx_cnt  <= tx_stopm1;
                    end
                end else begin
                    tx_busy  <= 1'b0;
                    all_sent <= !tx_full;
                end
            end
            if (tx_done && !echo && async) begin
                tx_char_valid <= 1'b1;
                tx_char       <= tx_data;
            end

            // transmit buffer: a write refills it whatever the shifter did
            if (tx_load) tx_full <= 1'b0;
            if (w8) begin
                tx_buf   <= din;
                tx_full  <= 1'b1;
                all_sent <= 1'b0;
            end

            // Tx IP: set when the buffer goes from full to empty
            if (w8 || c_rsttx || !wr1[1]) tx_ipf <= 1'b0;
            else if (tx_load) tx_ipf <= 1'b1;
        end
    end

    // Tx underrun/EOM: set by reset and while the transmitter is
    // disabled; only the reset command clears it, and not while disabled.
    // In a synchronous mode it is also set when the transmitter runs dry
    // -- the last character out and none waiting -- which is the end of
    // an SDLC frame and the interrupt a frame's sender waits for.
    always_ff @(posedge clk) begin
        if (crst || !wr5[3]) tx_eom <= 1'b1;
        else if (c_eomrs) tx_eom <= 1'b0;
        else if (!async && tx_done && !tx_full) tx_eom <= 1'b1;
    end

    wire loop_d = wr5[4] ? 1'b0 : tx_line;
    assign txd  = echo ? rxd_now : loop_d;
    assign ip_tx = tx_ipf;

    // /RTS: follows WR5 D1, except that with auto enables a cleared bit
    // holds the pin low until the last character has left.
    logic rts_act;
    always_ff @(posedge clk) begin
        if (crst) rts_act <= 1'b0;
        else if (wr5[1]) rts_act <= 1'b1;
        else if (!(auto_en && async) || all_sent) rts_act <= 1'b0;
    end
    assign rts_n = !rts_act;

    wire tbe = !tx_full;
    assign dtr_req_n = wr14[2] ? !(tbe && wr5[3]) : !wr5[7];

    // ---- receiver --------------------------------------------------------

    typedef enum logic [2:0] {
        R_HUNT, R_START, R_DATA, R_STOP, R_FEW, R_BREAK
    } rx_state_t;
    rx_state_t rx_st;
    logic [6:0] rx_cnt;
    logic [8:0] rx_sh;
    logic [3:0] rx_got;
    logic [9:0] rx_idle;     // clock events spent hunting, saturating
    logic       brk;

    wire rx_in = loopback ? loop_d : rxd_now;
    wire rx_en = async && wr3[0] && (!auto_en || dcd_act || loopback);

    logic [3:0] rx_nd;
    always_comb begin
        unique case (wr3[7:6])
            2'd0: rx_nd = 4'd5;
            2'd1: rx_nd = 4'd7;
            2'd2: rx_nd = 4'd6;
            2'd3: rx_nd = 4'd8;
        endcase
    end
    wire [3:0] rx_nt   = rx_nd + {3'd0, wr4[0]};       // data + parity
    wire [8:0] rx_tmsk = 9'h1ff >> (4'd9 - rx_nt);

    // The assembled bits are right-justified; unused bits read as ones,
    // and the parity bit is part of the data unless there are 8 data
    // bits. Even parity: the ones count over data and parity is even.
    function automatic logic [10:0] rx_word(input logic [8:0] v);
        logic [7:0] d;
        logic       pe;
        d  = (rx_nt >= 4'd8) ? v[7:0] : (v[7:0] | (8'hff << rx_nt));
        pe = wr4[0] && (wr4[1] ? ^(v & rx_tmsk) : !(^(v & rx_tmsk)));
        rx_word = {1'b0, 1'b0, pe, d};   // {ovr, fe, pe, data}
    endfunction

    wire [8:0] rx_val  = rx_sh >> (4'd9 - rx_nt);
    wire       rx_zero = (rx_val & rx_tmsk) == 9'd0;

    // a whole character from the host, with the parity it would carry
    wire [7:0] h_mask = 8'hff >> (4'd8 - rx_nd);
    wire [7:0] h_d    = rx_char & h_mask;
    wire       h_par  = wr4[1] ? ^h_d : !(^h_d);
    wire [8:0] h_val  = {1'b0, h_d} | ({8'd0, h_par & wr4[0]} << rx_nd);

    // f is a power of two: shift rather than multiply
    wire [2:0] f_log2 = (wr4[7:6] == 2'd0) ? 3'd0 : {1'b0, wr4[7:6]} + 3'd3;
    wire [9:0] rx_chartime = {6'd0, rx_nt + 4'd2} << f_log2;
    assign rx_char_ready = rx_en && rx_st == R_HUNT && rx_in && !brk &&
                           rx_idle >= rx_chartime;
    wire h_take = rx_char_valid && rx_char_ready;

    // what the receiver hands the FIFO this clk
    logic        push;
    logic [10:0] push_w;
    always_comb begin
        push   = 1'b0;
        push_w = rx_word(rx_val);
        if (h_take) begin
            push   = 1'b1;
            push_w = rx_word(h_val);
        end else if (rx_ev && rx_en && rx_st == R_STOP && rx_cnt == 7'd0) begin
            push = 1'b1;
            // a break (all zeros and no stop bit) leaves a null character
            // without the framing error
            push_w[9] = !rx_in && !rx_zero;
        end
    end

    always_ff @(posedge clk) begin
        if (crst || !rx_en) begin
            rx_st <= R_HUNT; rx_cnt <= '0; rx_got <= '0; brk <= 1'b0;
            if (crst) rx_sh <= '0;
            rx_idle <= '0;
        end else begin
            if (h_take) rx_idle <= '0;
            if (rx_ev) begin
                unique case (rx_st)
                    R_HUNT: begin
                        if (!rx_in) begin
                            rx_st   <= (f == 7'd1) ? R_DATA : R_START;
                            rx_cnt  <= (f == 7'd1) ? 7'd0 : half - 7'd1;
                            rx_got  <= '0;
                            rx_idle <= '0;
                        end else if (rx_idle != 10'h3ff && !h_take) begin
                            rx_idle <= rx_idle + 10'd1;
                        end
                    end
                    R_START: begin
                        if (rx_cnt != 7'd0) rx_cnt <= rx_cnt - 7'd1;
                        else if (rx_in) rx_st <= R_HUNT;   // a glitch
                        else begin
                            rx_st  <= R_DATA;
                            rx_cnt <= f - 7'd1;
                        end
                    end
                    R_DATA: begin
                        if (rx_cnt != 7'd0) rx_cnt <= rx_cnt - 7'd1;
                        else begin
                            rx_sh  <= {rx_in, rx_sh[8:1]};
                            rx_got <= rx_got + 4'd1;
                            rx_cnt <= f - 7'd1;
                            if (rx_got + 4'd1 >= rx_nt) rx_st <= R_STOP;
                        end
                    end
                    R_STOP: begin
                        if (rx_cnt != 7'd0) rx_cnt <= rx_cnt - 7'd1;
                        else if (rx_in) rx_st <= R_HUNT;
                        else if (rx_zero) begin
                            rx_st <= R_BREAK;
                            brk   <= 1'b1;
                        end else if (f == 7'd1) begin
                            rx_st <= R_HUNT;
                        end else begin
                            // a framing error adds half a bit, so the
                            // missing stop bit is not taken as a start bit
                            rx_st  <= R_FEW;
                            rx_cnt <= half - 7'd1;
                        end
                    end
                    R_FEW: begin
                        if (rx_cnt != 7'd0) rx_cnt <= rx_cnt - 7'd1;
                        else rx_st <= R_HUNT;
                    end
                    R_BREAK: begin
                        if (rx_in) begin
                            rx_st <= R_HUNT;
                            brk   <= 1'b0;
                        end
                    end
                    default: rx_st <= R_HUNT;
                endcase
            end
        end
    end

    // ---- receive FIFO: three characters, each with its error bits -------

    logic [10:0] fifo [3];   // {ovr, fe, pe, data}; [0] is the top
    logic [1:0]  fcnt;
    logic        lat_ovr, lat_pe, locked, rx_armed;

    wire [10:0] top      = fifo[0];
    wire        rx_avail = fcnt != 2'd0;
    wire        lockmode = wr1[3];                // modes 01 and 11
    wire        top_spec = rx_avail &&
                           (top[10] || top[9] || (wr1[2] && top[8]));
    wire        do_lock  = rd_pop && lockmode && top_spec && !locked;
    wire        do_pop   = (rd_pop && rx_avail && !locked && !do_lock) ||
                           (c_errst && lockmode && top_spec);

    logic [10:0] n0, n1, n2;
    logic [1:0]  nc;
    always_comb begin
        n0 = fifo[0]; n1 = fifo[1]; n2 = fifo[2]; nc = fcnt;
        if (do_pop) begin
            n0 = n1; n1 = n2; nc = nc - 2'd1;
        end
        if (push) begin
            unique case (nc)
                2'd0: begin n0 = push_w; nc = 2'd1; end
                2'd1: begin n1 = push_w; nc = 2'd2; end
                2'd2: begin n2 = push_w; nc = 2'd3; end
                // full: the newest character overwrites the last one
                // and only that one is flagged
                2'd3: n2 = {1'b1, push_w[9:0]};
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (crst) begin
            fcnt <= '0; lat_ovr <= 1'b0; lat_pe <= 1'b0; locked <= 1'b0;
            rx_armed <= 1'b1;
            if (por) begin
                fifo[0] <= '0; fifo[1] <= '0; fifo[2] <= '0;
            end
        end else begin
            fifo[0] <= n0; fifo[1] <= n1; fifo[2] <= n2; fcnt <= nc;

            if (c_errst) begin
                lat_ovr <= 1'b0;
                lat_pe  <= 1'b0;
                locked  <= 1'b0;
            end else begin
                if (do_pop && rd_pop) begin
                    lat_ovr <= lat_ovr | top[10];
                    lat_pe  <= lat_pe  | top[8];
                end
                if (do_lock) locked <= 1'b1;
            end

            // interrupt on first character: re-armed by command, or by
            // selecting the mode; the first character read disarms it
            if (c_rxnxt || (w1 && din[4:3] == 2'b01 && wr1[4:3] != 2'b01))
                rx_armed <= 1'b1;
            else if (rd_pop && rx_avail && wr1[4:3] == 2'b01)
                rx_armed <= 1'b0;
        end
    end

    assign rx_data = top[7:0];

    // Rx IP by WR1 D4..D3
    always_comb begin
        unique case (wr1[4:3])
            2'd0: ip_rx = 1'b0;
            2'd1: ip_rx = (rx_avail && rx_armed) || top_spec || locked;
            2'd2: ip_rx = rx_avail;
            2'd3: ip_rx = top_spec || locked;
        endcase
    end
    assign rx_special = top_spec || locked ||
                        (wr1[4:3] == 2'd2 && rx_avail &&
                         (lat_ovr || (wr1[2] && lat_pe)));

    // ---- external/status latches -----------------------------------------
    //
    // es_lat follows the sources while the latches are open. A change of
    // an enabled source closes them all at once (and sets the IP when
    // WR1 D0 allows); RR0 then shows the latched values of the enabled
    // sources. Reset Ext/Status reopens them, unless an enabled input has
    // changed an odd number of times since, or the break bit changed at
    // all, or the zero count is still present: then they close again on
    // the current values.

    logic       es_closed, brk_seen, zc_prev;
    logic [4:0] es_lat;      // {brk, eom, cts, sync, dcd}
    wire  [4:0] es_cur = {brk, tx_eom, cts_act, sync_act, dcd_act};
    wire        zc_rise = wr15[1] && brg_zero && !zc_prev;

    wire [4:0] es_diff = (es_cur ^ es_lat) & {wr15[7], 1'b0, wr15[5:3]};
    wire       es_chg  = |es_diff || (wr15[6] && tx_eom && !es_lat[3]) ||
                         zc_rise;
    wire       es_again = brk_seen || |es_diff[2:0] || (wr15[1] && brg_zero);

    always_ff @(posedge clk) begin
        zc_prev <= brg_zero;
        if (crst) begin
            es_closed <= 1'b0; brk_seen <= 1'b0; es_lat <= es_cur;
        end else if (!es_closed) begin
            es_lat <= es_cur;
            if (es_chg) es_closed <= 1'b1;
        end else if (c_rstes) begin
            es_lat    <= es_cur;
            es_closed <= es_again;
            brk_seen  <= 1'b0;
        end else if (wr15[7] && brk != es_lat[4]) begin
            brk_seen <= 1'b1;
        end
    end

    wire [4:0] es_show = (es_closed ? es_lat : es_cur) &  {wr15[7:3]} |
                         es_cur & ~{wr15[7:3]};
    assign ip_ext = es_closed && wr1[0];

    // ---- read registers ----------------------------------------------------

    assign rr0  = {es_show[4], es_show[3], es_show[2], es_show[1], es_show[0],
                   tbe, wr15[1] && brg_zero, rx_avail};
    assign rr1  = {1'b0, rx_avail && top[9], (rx_avail && top[10]) || lat_ovr,
                   (rx_avail && top[8]) || lat_pe, 3'b011,
                   async ? all_sent : 1'b1};
    assign rr10 = 8'h00;        // loop and DPLL status: SDLC and DPLL only
    assign rr12 = wr12;
    assign rr13 = wr13;
    assign rr15 = {wr15, 1'b0};

    // /SYNC is an input in asynchronous mode; /W//REQ: the request
    // function only (WR1 D6 = 1); the wait function is not modelled.
    assign sync_n_out = 1'b1;
    assign sync_n_oe  = 1'b0;
    assign wreq_oe    = wr1[6];
    assign wreq_n_out = !(wr1[7] && (wr1[5] ? rx_avail : (tbe && wr5[3])));

endmodule

`default_nettype wire
