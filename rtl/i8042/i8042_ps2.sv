// i8042_ps2.sv - one PS/2 serial link of the 8042 keyboard controller:
// the keyboard's or the auxiliary device's clock and data lines.
//
// The lines are open collector, pulled up on the board, and the DEVICE
// supplies the clock in both directions (IBM PS/2 Hardware Interface
// Technical Reference, Keyboard/Auxiliary Device Controller, pp. 15-18;
// PC AT Technical Reference, System Board, pp. 1-43 and 1-48). A frame is
// eleven bits: a 0 start bit, eight data bits least significant first,
// an odd parity bit and a 1 stop bit (PS/2 p. 15, figure 7).
//
// Receiving: the device puts each bit on 'data' before it pulls 'clock'
// low (W83C42 data sheet p. 5, T15 "data valid before clock falling"),
// so a bit is taken on each falling edge of the clock. The eleventh edge
// ends the frame. A frame that does not end RX_TIMEOUT ticks after its
// start bit is abandoned (AT p. 1-43: 2 ms).
//
// Sending (PS/2 p. 16): the controller pulls 'clock' low (request to
// send), puts the start bit on 'data' and releases 'clock'; then each
// time the device pulls 'clock' low the controller places the next bit:
// data bits 0..7, parity, and on the tenth edge it lets 'data' go
// (the stop bit). On the eleventh the device holds 'data' low (the
// line-control bit, its acknowledge). The device must start clocking
// within TX_START_TIMEOUT ticks and finish within TX_DONE_TIMEOUT
// (AT p. 1-48: 15 ms and 2 ms).
//
// Inhibit: while `en` is low and no frame is in progress the clock line
// is held low, which stops the device from starting one (PS/2 p. 15, step
// 5). A frame already past its start bit is received to the end: the
// controller can abort only during the first ten clocks, and this model
// never does (UNVERIFIED which the IBM firmware does).
//
// Times are in ticks (`tick` is the controller's instruction cycle,
// 15 crystal periods; see i8042.sv). Lines are read through rc_sync at
// that rate, so an edge is seen one tick after the line moves.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8042_ps2 #(
    parameter int RX_TIMEOUT       = 1600,
    parameter int TX_START_TIMEOUT = 12000,
    parameter int TX_DONE_TIMEOUT  = 1600,
    parameter int RTS_TICKS        = 80
) (
    input  var logic       clk,
    input  var logic       rst,
    input  var logic       tick,

    input  var logic       clk_in,     // the clock line's level
    input  var logic       dat_in,     // the data line's level
    output var logic       clk_pull,   // 1 = pulling the clock line low
    output var logic       dat_pull,   // 1 = pulling the data line low
    output var logic       clk_lvl,    // the lines, as sampled on ticks
    output var logic       dat_lvl,

    input  var logic       en,         // the device may send
    input  var logic       tx_req,     // send tx_byte (one clock, while idle)
    input  var logic [7:0] tx_byte,

    output var logic       rx_valid,   // one tick: a frame ended
    output var logic [7:0] rx_byte,
    output var logic       rx_perr,    // with rx_valid: parity or stop bit wrong
    output var logic       rx_tmo,     // one tick: a frame was abandoned
    output var logic       tx_ok,      // one tick: sent, and acknowledged
    output var logic       tx_err,     // one tick: not clocked out, or no acknowledge
    output var logic       busy        // a frame is in progress
);
    logic clk_fall;

    rc_sync u_clk (.clk, .rst, .tick, .pin(clk_in), .level(clk_lvl), .now(),
                   .rise(), .fall(clk_fall));
    rc_sync u_dat (.clk, .rst, .tick, .pin(dat_in), .level(dat_lvl), .now(),
                   .rise(), .fall());

    typedef enum logic [2:0] {
        S_IDLE, S_RX, S_RTS, S_TXWAIT, S_TX
    } state_t;
    state_t      st;
    logic [3:0]  nbit;     // falling edges seen in this frame
    logic [8:0]  sh;       // receive: bits in, newest at the top
    logic [8:0]  txd;      // send: data and parity still to go
    logic [14:0] tmr;
    logic        dpull;
    logic [1:0]  own;      // ticks since this end last held the clock

    // A clock edge this end made itself is not the device's: the line
    // reaches the sampler two clocks late, so for the three ticks after
    // the controller lets the clock go a fall is not a start bit.
    always_ff @(posedge clk) begin
        if (rst || clk_pull) own <= 2'd3;
        else if (tick && own != 0) own <= own - 2'd1;
    end

    // sh holds data bits 0..7 and parity once ten bits are in; the
    // eleventh (stop) is the live level on the last edge.
    wire [7:0] rx_d  = sh[7:0];
    wire       rx_p  = sh[8];

    // The one-tick outputs are set on a tick and cleared on the next, so
    // a consumer that acts on ticks sees each exactly once.
    always_ff @(posedge clk) begin
        if (tick || rst) begin
            rx_valid <= 1'b0;
            rx_tmo   <= 1'b0;
            tx_ok    <= 1'b0;
            tx_err   <= 1'b0;
        end
        if (rst) begin
            st    <= S_IDLE;
            nbit  <= '0;
            sh    <= '0;
            txd   <= '0;
            tmr   <= '0;
            dpull <= 1'b0;
            rx_byte <= '0;
            rx_perr <= 1'b0;
        end else if (tx_req && st == S_IDLE) begin
            st    <= S_RTS;
            tmr   <= '0;
            txd   <= {~^tx_byte, tx_byte};
            dpull <= 1'b0;
        end else if (tick) begin
            unique case (st)
                S_IDLE: begin
                    dpull <= 1'b0;
                    // A start bit: the clock falls while the data line
                    // is low, with this end not holding the clock.
                    if (en && own == 0 && clk_fall && !dat_lvl) begin
                        st   <= S_RX;
                        nbit <= 4'd1;
                        tmr  <= '0;
                    end
                end
                S_RX: begin
                    tmr <= tmr + 15'd1;
                    if (clk_fall) begin
                        nbit <= nbit + 4'd1;
                        if (nbit == 4'd10) begin
                            // eleventh edge: the stop bit
                            st       <= S_IDLE;
                            rx_valid <= 1'b1;
                            rx_byte  <= rx_d;
                            rx_perr  <= !(^{rx_d, rx_p}) || !dat_lvl;
                        end else begin
                            sh <= {dat_lvl, sh[8:1]};
                        end
                    end else if (tmr >= 15'(RX_TIMEOUT)) begin
                        st     <= S_IDLE;
                        rx_tmo <= 1'b1;
                    end
                end
                S_RTS: begin
                    // clock held low; the start bit goes on the data line
                    // for the last tick of it
                    tmr <= tmr + 15'd1;
                    if (tmr >= 15'(RTS_TICKS - 1)) dpull <= 1'b1;
                    if (tmr >= 15'(RTS_TICKS)) begin
                        st   <= S_TXWAIT;
                        tmr  <= '0;
                        nbit <= '0;
                    end
                end
                S_TXWAIT: begin
                    tmr <= tmr + 15'd1;
                    if (clk_fall) begin
                        st    <= S_TX;
                        tmr   <= '0;
                        nbit  <= 4'd1;
                        dpull <= !txd[0];
                        txd   <= {1'b1, txd[8:1]};
                    end else if (tmr >= 15'(TX_START_TIMEOUT)) begin
                        st     <= S_IDLE;
                        dpull  <= 1'b0;
                        tx_err <= 1'b1;
                    end
                end
                S_TX: begin
                    tmr <= tmr + 15'd1;
                    if (clk_fall) begin
                        nbit <= nbit + 4'd1;
                        if (nbit == 4'd10) begin
                            // eleventh edge: the device's line-control bit
                            st    <= S_IDLE;
                            dpull <= 1'b0;
                            if (!dat_lvl) tx_ok  <= 1'b1;
                            else          tx_err <= 1'b1;
                        end else begin
                            // edges 2..9 place data 1..7 and parity; the
                            // tenth releases the line (txd shifts in ones)
                            dpull <= !txd[0];
                            txd   <= {1'b1, txd[8:1]};
                        end
                    end else if (tmr >= 15'(TX_DONE_TIMEOUT)) begin
                        st     <= S_IDLE;
                        dpull  <= 1'b0;
                        tx_err <= 1'b1;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    assign busy     = st != S_IDLE;
    assign clk_pull = (st == S_RTS) || (st == S_IDLE && !en);
    assign dat_pull = dpull;
endmodule

`default_nettype wire
