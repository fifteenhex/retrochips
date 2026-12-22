// ns16550.sv - NS16550A / PC16550D UART with 16-byte FIFOs, functional core.
//
// Source: TI (ex-National) PC16550D data sheet SNLS378C; doc/ns16550.md
// has every fact with its page and the list of what no document settles.
//
// ONE CLOCK, THREE ENABLES. Nothing here is clocked by the part's own
// clocks; they arrive as one-`clk` enables, so the core runs at any FPGA
// clock faster than XIN and RCLK:
//
//   xin_en    one per XIN cycle. Drives the baud generator, whose output
//             (`baud_en`, one per 16x period, and the /BAUDOUT pin) clocks
//             the transmitter.
//   rclk_en   one per RCLK cycle: the receiver's 16x clock, an INPUT of the
//             part. Boards wire /BAUDOUT to RCLK; `rclk_baud` = 1 says the
//             board did, and the receiver then takes `baud_en` directly (a
//             host that loops the pin back itself would see it a clock late).
//
// The bus is the part's register interface with the strobes already
// decoded: `cs` with `rd` or `wr` for one clock is one access. `dout` is
// combinational from the current state, so a host reads it on the clock
// of the access and the access's side effects (popping the receive FIFO,
// clearing the line or modem status, acknowledging THRE) land on that
// clock's edge. The real strobes, /ADS and DDIS are ns16550_bus.sv.
//
// MR (`rst`) is synchronous and active high. It clears every register
// but the divisor latches, RBR and THR (PC16550D p.5 MR, Table 3); it
// does not stop the baud counter.
//
// Register addresses (A2..A0), DLAB = LCR bit 7 (Table 2, p.18):
//   0  RBR (read) / THR (write); DLL when DLAB = 1
//   1  IER;                      DLM when DLAB = 1
//   2  IIR (read) / FCR (write)
//   3  LCR    4 MCR    5 LSR    6 MSR    7 SCR
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module ns16550 (
    input  var logic       clk,
    input  var logic       rst,        // MR, synchronous, active high
    input  var logic       xin_en,     // one clk per XIN cycle
    input  var logic       rclk_en,    // one clk per RCLK cycle
    input  var logic       rclk_baud,  // 1 = RCLK is wired to /BAUDOUT

    // processor bus, strobes decoded
    input  var logic       cs,         // CS0 & CS1 & !CS2, latched by ADS
    input  var logic       rd,         // one clock: a read access
    input  var logic       wr,         // one clock: a write access
    input  var logic [2:0] addr,       // A2..A0
    input  var logic [7:0] din,
    output var logic [7:0] dout,
    output var logic       dout_oe,    // this chip is driving D7..D0

    // serial
    input  var logic       sin,
    output var logic       sout,

    // modem control, pin levels (active low as on the package)
    input  var logic       cts_n,
    input  var logic       dsr_n,
    input  var logic       dcd_n,
    input  var logic       ri_n,
    output var logic       dtr_n,
    output var logic       rts_n,
    output var logic       out1_n,
    output var logic       out2_n,

    output var logic       intr,       // active high, push-pull
    output var logic       txrdy_n,
    output var logic       rxrdy_n,
    output var logic       baudout_n,  // the /BAUDOUT pin
    output var logic       baud_en     // the 16x clock as an enable (= RCLK when wired)
);

    // ---- registers -----------------------------------------------------

    logic [3:0] ier;
    logic [7:0] lcr, scr, dll, dlm;
    logic [4:0] mcr;
    logic       fifo_en, dma_sel;      // FCR0, FCR3
    logic [1:0] trig;                  // FCR7..6

    wire dlab  = lcr[7];
    wire loop_ = mcr[4];

    // ---- access decode -----------------------------------------------

    wire rd_rbr = cs && rd && addr == 3'd0 && !dlab;
    wire wr_thr = cs && wr && addr == 3'd0 && !dlab;
    wire wr_dll = cs && wr && addr == 3'd0 &&  dlab;
    wire wr_dlm = cs && wr && addr == 3'd1 &&  dlab;
    wire wr_ier = cs && wr && addr == 3'd1 && !dlab;
    wire rd_iir = cs && rd && addr == 3'd2;
    wire wr_fcr = cs && wr && addr == 3'd2;
    wire wr_lcr = cs && wr && addr == 3'd3;
    wire wr_mcr = cs && wr && addr == 3'd4;
    wire rd_lsr = cs && rd && addr == 3'd5;
    wire rd_msr = cs && rd && addr == 3'd6;
    wire wr_scr = cs && wr && addr == 3'd7;

    // ---- character format (LCR, p.20) ----------------------------------
    //
    // Bit times are counted in 16x clocks. 1.5 stop bits only with a
    // five-bit character, two otherwise; the receiver checks the first.

    wire [3:0] nbits      = {2'b00, lcr[1:0]} + 4'd5;
    wire       pen        = lcr[3];
    wire       eps        = lcr[4];
    wire       stick      = lcr[5];
    wire [5:0] stop_ticks = !lcr[2] ? 6'd16 : (lcr[1:0] == 2'd0 ? 6'd24 : 6'd32);
    // start + data + parity + stop(s): one character time
    wire [7:0] char_ticks = {nbits + {3'b000, pen} + 4'd1, 4'b0000} + {2'b00, stop_ticks};

    // ---- baud generator (p.17 8.5.1) -----------------------------------
    //
    // A 16-bit down counter, loaded from the divisor latches the moment
    // either is written. One 16x clock per N XIN cycles; /BAUDOUT is low
    // for the last two XIN cycles of each period (one when N = 2), and
    // rises as the counter reloads (Figure 3). A divisor of zero is a
    // period of 65536, which is what a down counter does with it.

    logic [15:0] bcnt;
    wire  [15:0] divisor = {dlm, dll};

    always_ff @(posedge clk) begin
        if (wr_dll)
            bcnt <= {dlm, din};
        else if (wr_dlm)
            bcnt <= {din, dll};
        else if (xin_en)
            bcnt <= (bcnt == 16'd1) ? divisor : bcnt - 16'd1;
    end

    assign baud_en   = xin_en && bcnt == 16'd1;
    assign baudout_n = !(bcnt == 16'd1 || (bcnt == 16'd2 && divisor != 16'd2));

    wire rx_en = rclk_baud ? baud_en : rclk_en;

    // ---- modem status (p.24 8.6.8) -------------------------------------

    logic cts_s, dsr_s, dcd_s, ri_s;
    rc_sync u_cts (.clk, .rst, .tick(1'b1), .pin(cts_n),
                   .level(), .now(cts_s), .rise(), .fall());
    rc_sync u_dsr (.clk, .rst, .tick(1'b1), .pin(dsr_n),
                   .level(), .now(dsr_s), .rise(), .fall());
    rc_sync u_dcd (.clk, .rst, .tick(1'b1), .pin(dcd_n),
                   .level(), .now(dcd_s), .rise(), .fall());
    rc_sync u_ri  (.clk, .rst, .tick(1'b1), .pin(ri_n),
                   .level(), .now(ri_s), .rise(), .fall());

    // MSR7..4 = DCD, RI, DSR, CTS: the complement of the pins, or in
    // loopback OUT2, OUT1, DTR, RTS of the MCR.
    wire [3:0] msr_now = loop_ ? {mcr[3], mcr[2], mcr[0], mcr[1]}
                               : {!dcd_s, !ri_s, !dsr_s, !cts_s};
    logic [3:0] msr_prev, msr_delta;
    // DCTS, DDSR, TERI, DDCD. TERI is the RI PIN going low to high,
    // which is MSR6 going 1 to 0.
    wire  [3:0] msr_chg = {msr_now[3] ^ msr_prev[3],
                           msr_prev[2] && !msr_now[2],
                           msr_now[1] ^ msr_prev[1],
                           msr_now[0] ^ msr_prev[0]};

    always_ff @(posedge clk) begin
        msr_prev <= msr_now;
        if (rst)
            msr_delta <= 4'd0;
        else
            // a change on the clock of the read is kept, not lost
            msr_delta <= (rd_msr ? 4'd0 : msr_delta) | msr_chg;
    end

    wire [7:0] msr = {msr_now, msr_delta};

    // ---- transmitter (p.22, p.10 timing) -------------------------------
    //
    // THR is the transmit FIFO with room for one character in 16450 mode.
    // The idle transmitter keeps a free-running bit period of sixteen 16x
    // clocks; it looks for a character half way through one and starts
    // at the next boundary, so a start bit begins 8 to 24 clocks after
    // the write (tIRS). The character leaves THR/the FIFO for the shift
    // register half way through its start bit, which is when THRE rises
    // (tSTI: 8 clocks after the start). A character waiting when the
    // stop bit(s) end starts at once. TEMT follows the stop bits by two
    // 16x clocks (AN-493 3.1).

    typedef enum logic [2:0] {T_IDLE, T_START, T_DATA, T_PAR, T_STOP} tstate_t;
    tstate_t    tst;
    logic [7:0] txm [16];
    logic [3:0] tx_rd;
    logic [4:0] tx_n;
    logic [3:0] tx_tick;
    logic [5:0] tx_stop;
    logic [2:0] tx_bit;
    logic [7:0] tx_sr;
    logic       tx_line, tx_armed, tsr_empty;
    logic [1:0] temt_dly;
    logic       thre_hold;
    logic [7:0] hold_cnt;
    logic       tx_two;            // the FIFO has held two at once since THRE
    logic       thre_q, thre_ip;

    wire [4:0] cap = fifo_en ? 5'd16 : 5'd1;

    // THRE (LSR5): THR/FIFO empty, unless the delay is holding it back.
    wire thre = tx_n == 5'd0 && !thre_hold;
    wire temt = tx_n == 5'd0 && tsr_empty;

    // FCR writes that clear a FIFO (p.22 8.6.4): a change of FCR0 clears
    // both; FCR1/FCR2 clear one, and only while FCR0 is being written 1.
    wire fcr_chg   = wr_fcr && din[0] != fifo_en;
    wire rx_clear  = fcr_chg || (wr_fcr && din[0] && din[1]);
    wire tx_clear  = fcr_chg || (wr_fcr && din[0] && din[2]);

    wire tx_pop    = baud_en && tst == T_START && tx_tick == 4'd7 && tx_n != 5'd0 && !tx_clear;
    wire [4:0] tx_after_pop = tx_n - {4'd0, tx_pop};
    wire tx_push   = wr_thr && !tx_clear && tx_after_pop < cap;
    // 16450 mode: a second write overwrites THR. FIFO mode: a write to a
    // full FIFO is refused (AN-491 p.2).
    wire tx_over   = wr_thr && !tx_clear && !fifo_en && tx_after_pop == cap;
    wire [4:0] tx_n_next = tx_clear ? 5'd0 : tx_after_pop + {4'd0, tx_push};

    // parity over the bits of the character only (p.20 bits 3-5)
    logic [7:0] tx_sr_masked;
    always_comb begin
        tx_sr_masked = tx_sr;
        case (lcr[1:0])
            2'd0: tx_sr_masked[7:5] = 3'd0;
            2'd1: tx_sr_masked[7:6] = 2'd0;
            2'd2: tx_sr_masked[7]   = 1'b0;
            default: ;
        endcase
    end
    wire par_bit_tx = stick ? !eps : (eps ? ^tx_sr_masked : ~^tx_sr_masked);

    // the character time less its last stop bit: the delay of an empty
    // indication when the FIFO never held two at once (p.16 item 2)
    wire [7:0] hold_ticks = char_ticks - 8'd16;

    always_ff @(posedge clk) begin
        if (tx_push)
            txm[tx_rd + tx_after_pop[3:0]] <= din;
        else if (tx_over)
            txm[tx_rd] <= din;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            tst       <= T_IDLE;
            tx_rd     <= 4'd0;
            tx_n      <= 5'd0;
            tx_tick   <= 4'd0;
            tx_stop   <= 6'd0;
            tx_bit    <= 3'd0;
            tx_line   <= 1'b1;
            tx_armed  <= 1'b0;
            tsr_empty <= 1'b1;
            temt_dly  <= 2'd0;
            thre_hold <= 1'b0;
            hold_cnt  <= 8'd0;
            tx_two    <= 1'b0;
        end else begin
            tx_n <= tx_n_next;
            if (tx_clear)
                tx_rd <= 4'd0;
            else if (tx_pop)
                tx_rd <= tx_rd + 4'd1;

            // "since the last THRE = 1": history restarts while THRE is set
            tx_two <= (tx_two && !thre) || tx_n_next >= 5'd2;

            // the empty-indication delay
            if (tx_clear || fcr_chg || tx_n_next != 5'd0 || !fifo_en) begin
                thre_hold <= 1'b0;
            end else if (tx_pop && tx_after_pop == 5'd0 && !tx_two) begin
                thre_hold <= 1'b1;
                hold_cnt  <= hold_ticks;
            end else if (thre_hold && baud_en) begin
                if (hold_cnt <= 8'd1)
                    thre_hold <= 1'b0;
                hold_cnt <= hold_cnt - 8'd1;
            end

            if (baud_en) begin
                tx_tick <= tx_tick + 4'd1;
                case (tst)
                    T_IDLE: begin
                        tx_line <= 1'b1;
                        if (temt_dly != 2'd0) begin
                            temt_dly <= temt_dly - 2'd1;
                            if (temt_dly == 2'd1)
                                tsr_empty <= 1'b1;
                        end
                        if (tx_tick == 4'd7)
                            tx_armed <= tx_n != 5'd0;
                        if (tx_tick == 4'd15 && tx_armed && tx_n != 5'd0) begin
                            tst       <= T_START;
                            tx_line   <= 1'b0;
                            tx_armed  <= 1'b0;
                            tsr_empty <= 1'b0;
                            temt_dly  <= 2'd0;
                        end else if (tx_tick == 4'd15) begin
                            tx_armed <= 1'b0;
                        end
                    end
                    T_START: begin
                        if (tx_tick == 4'd7) begin
                            if (tx_pop) begin
                                tx_sr <= txm[tx_rd];
                            end else begin
                                // the FIFO was cleared under it
                                tst      <= T_IDLE;
                                tx_line  <= 1'b1;
                                tx_tick  <= 4'd0;
                                temt_dly <= 2'd2;
                            end
                        end
                        if (tx_tick == 4'd15) begin
                            tst     <= T_DATA;
                            tx_bit  <= 3'd0;
                            tx_line <= tx_sr[0];
                        end
                    end
                    T_DATA: begin
                        if (tx_tick == 4'd15) begin
                            if ({1'b0, tx_bit} == nbits - 4'd1) begin
                                if (pen) begin
                                    tst     <= T_PAR;
                                    tx_line <= par_bit_tx;
                                end else begin
                                    tst     <= T_STOP;
                                    tx_line <= 1'b1;
                                    tx_stop <= 6'd0;
                                end
                            end else begin
                                tx_bit  <= tx_bit + 3'd1;
                                tx_line <= tx_sr[tx_bit + 3'd1];
                            end
                        end
                    end
                    T_PAR: begin
                        if (tx_tick == 4'd15) begin
                            tst     <= T_STOP;
                            tx_line <= 1'b1;
                            tx_stop <= 6'd0;
                        end
                    end
                    T_STOP: begin
                        tx_stop <= tx_stop + 6'd1;
                        if (tx_stop == stop_ticks - 6'd1) begin
                            tx_tick <= 4'd0;
                            if (tx_n != 5'd0) begin
                                tst     <= T_START;
                                tx_line <= 1'b0;
                            end else begin
                                tst      <= T_IDLE;
                                temt_dly <= 2'd2;
                            end
                        end
                    end
                    default: tst <= T_IDLE;
                endcase
            end
        end
    end


    // ---- receiver (p.20-21, Figure 6) ------------------------------------
    //
    // SIN is sampled on the receiver's 16x clock. A low sample starts a
    // character; eight clocks later (mid-bit) it must still be low or it
    // was a false start. Then one sample every sixteen clocks, LSB first,
    // parity, and the first stop bit. After a framing error the spacing
    // stop bit is taken as the next start bit, sampled a second time and
    // followed by data (p.21 FE). After a break the receiver waits for the
    // line to go high (p.21 BI).

    logic sin_s;
    rc_sync u_sin (.clk, .rst, .tick(rx_en), .pin(sin),
                   .level(), .now(sin_s), .rise(), .fall());

    wire rx_line = loop_ ? (tx_line && !lcr[6]) : sin_s;

    typedef enum logic [2:0] {R_IDLE, R_START, R_DATA, R_PAR, R_STOP} rstate_t;
    rstate_t    rst_q;
    logic [3:0] rx_cnt;
    logic [2:0] rx_bit;
    logic [7:0] rx_sr;
    logic       rx_par, rx_brk_wait;
    // the character between the stop sample and the FIFO (tSINT)
    logic       pend_v;
    logic [1:0] pend_dly;
    logic [7:0] pend_d;
    logic [2:0] pend_e;           // BI, FE, PE

    wire       par_exp = stick ? !eps : (eps ? ^rx_sr : ~^rx_sr);
    wire       rx_samp = rx_en && rx_cnt == 4'd0;

    always_ff @(posedge clk) begin
        if (rst) begin
            rst_q       <= R_IDLE;
            rx_cnt      <= 4'd0;
            rx_bit      <= 3'd0;
            rx_sr       <= 8'd0;
            rx_par      <= 1'b0;
            rx_brk_wait <= 1'b0;
            pend_v      <= 1'b0;
            pend_dly    <= 2'd0;
        end else if (rx_en) begin
            rx_cnt <= rx_cnt + 4'd1;
            if (pend_v) begin
                pend_dly <= pend_dly - 2'd1;
                if (pend_dly == 2'd1)
                    pend_v <= 1'b0;
            end
            case (rst_q)
                R_IDLE: begin
                    if (rx_brk_wait) begin
                        if (rx_line)
                            rx_brk_wait <= 1'b0;
                    end else if (!rx_line) begin
                        rst_q  <= R_START;
                        rx_cnt <= 4'd9;     // mid-bit is 8 clocks on: 9..15, 0
                    end
                end
                R_START: if (rx_samp) begin
                    if (rx_line) begin
                        rst_q <= R_IDLE;    // false start
                    end else begin
                        rst_q  <= R_DATA;
                        rx_bit <= 3'd0;
                        rx_sr  <= 8'd0;
                    end
                end
                R_DATA: if (rx_samp) begin
                    rx_sr[rx_bit] <= rx_line;
                    rx_bit        <= rx_bit + 3'd1;
                    if ({1'b0, rx_bit} == nbits - 4'd1)
                        rst_q <= pen ? R_PAR : R_STOP;
                end
                R_PAR: if (rx_samp) begin
                    rx_par <= rx_line;
                    rst_q  <= R_STOP;
                end
                R_STOP: if (rx_samp) begin
                    // a spacing stop bit that is not a break is taken as
                    // the next start bit: sampled again on the next clock,
                    // then data every sixteen from there
                    if (!rx_line && !(rx_sr == 8'd0 && !(pen && rx_par))) begin
                        rst_q  <= R_START;
                        rx_cnt <= 4'd0;
                    end else begin
                        rst_q <= R_IDLE;
                    end
                    pend_v   <= 1'b1;
                    pend_dly <= fifo_en ? 2'd3 : 2'd1;
                    pend_d   <= rx_sr;
                    pend_e   <= {rx_sr == 8'd0 && !(pen && rx_par) && !rx_line,
                                 !rx_line,
                                 pen && rx_par != par_exp};
                    if (rx_sr == 8'd0 && !(pen && rx_par) && !rx_line)
                        rx_brk_wait <= 1'b1;
                end
                default: rst_q <= R_IDLE;
            endcase
        end
    end

    // ---- receive FIFO ----------------------------------------------------
    //
    // 16 entries of data plus three error bits (BI, FE, PE), one entry in
    // 16450 mode. A character reaches it 1 RCLK after its stop sample in
    // 16450 mode and 3 in FIFO mode (p.9 note 3). OE: 16450 mode
    // overwrites RBR; FIFO mode keeps the FIFO and drops the character
    // (p.21 bit 1).

    logic [10:0] rxm [16];
    logic [3:0]  rx_rd;
    logic [4:0]  rx_n;

    wire       rx_push_req = pend_v && rx_en && pend_dly == 2'd1 && !rx_clear;
    wire       rx_pop      = rd_rbr && rx_n != 5'd0 && !rx_clear;
    wire [4:0] rx_after_pop = rx_n - {4'd0, rx_pop};
    wire       rx_push     = rx_push_req && rx_after_pop < cap;
    wire       rx_over_wr  = rx_push_req && !rx_push && !fifo_en;  // 16450 overwrite
    wire       oe_event    = rx_push_req && !rx_push;

    always_ff @(posedge clk) begin
        if (rx_push)
            rxm[rx_rd + rx_after_pop[3:0]] <= {pend_e, pend_d};
        else if (rx_over_wr)
            rxm[rx_rd] <= {pend_e, pend_d};
    end

    // The error bits of the character now at the top of the FIFO reach
    // LSR when it gets there (p.21 PE, FE, BI).
    logic       top_new;
    logic [2:0] top_err;
    always_comb begin
        top_new = 1'b0;
        top_err = 3'd0;
        if ((rx_push && rx_after_pop == 5'd0) || rx_over_wr) begin
            top_new = 1'b1;
            top_err = pend_e;
        end else if (rx_pop && rx_after_pop != 5'd0) begin
            top_new = 1'b1;
            top_err = rxm[rx_rd + 4'd1][10:8];
        end
    end

    // Errors in characters below the top: what keeps LSR7 set through
    // a read of LSR (p.22 bit 7).
    logic err_below;
    always_comb begin
        err_below = 1'b0;
        for (int i = 1; i < 16; i++)
            if (5'(i) < rx_n && rxm[rx_rd + 4'(i)][10:8] != 3'd0)
                err_below = 1'b1;
    end

    logic       lsr_oe, lsr7;
    logic [2:0] lsr_err;          // BI, FE, PE as LSR4..2
    logic [9:0] to_cnt;           // receive timeout, RCLKs

    wire [9:0] to_limit = {char_ticks, 2'b00};
    wire       timeout  = fifo_en && rx_n != 5'd0 && to_cnt >= to_limit;

    always_ff @(posedge clk) begin
        if (rst) begin
            rx_rd   <= 4'd0;
            rx_n    <= 5'd0;
            lsr_oe  <= 1'b0;
            lsr_err <= 3'd0;
            lsr7    <= 1'b0;
            to_cnt  <= 10'd0;
        end else begin
            if (rx_clear) begin
                rx_rd <= 4'd0;
                rx_n  <= 5'd0;
            end else begin
                rx_n <= rx_after_pop + {4'd0, rx_push};
                if (rx_pop)
                    rx_rd <= rx_rd + 4'd1;
            end
            lsr_oe  <= (rd_lsr ? 1'b0 : lsr_oe) | oe_event;
            lsr_err <= (rd_lsr ? 3'd0 : lsr_err) | (top_new ? top_err : 3'd0);
            if (rx_clear || !fifo_en)
                lsr7 <= 1'b0;
            else
                lsr7 <= (rd_lsr ? err_below : lsr7) || (rx_push && pend_e != 3'd0);
            // the timer restarts when a character enters or the CPU reads one
            if (rx_push || rx_pop || rx_clear)
                to_cnt <= 10'd0;
            else if (rx_en && to_cnt != 10'h3ff)
                to_cnt <= to_cnt + 10'd1;
        end
    end

    wire dr = rx_n != 5'd0;
    wire [7:0] lsr = {fifo_en && lsr7, temt, thre, lsr_err, lsr_oe, dr};

    // ---- interrupts (Table 5, p.21) ------------------------------------

    wire [4:0] trig_n = (trig == 2'd0) ? 5'd1 : (trig == 2'd1) ? 5'd4 :
                        (trig == 2'd2) ? 5'd8 : 5'd14;

    wire i_rls = ier[2] && (lsr_oe || lsr_err != 3'd0);
    wire i_rda = ier[0] && (fifo_en ? rx_n >= trig_n : dr);
    wire i_cti = ier[0] && timeout;
    wire i_thr = ier[1] && thre_ip;
    wire i_ms  = ier[3] && msr_delta != 4'd0;

    logic [2:0] iid;   // IIR3..1
    always_comb begin
        if (i_rls)      iid = 3'b011;
        else if (i_rda) iid = 3'b010;
        else if (i_cti) iid = 3'b110;
        else if (i_thr) iid = 3'b001;
        else            iid = 3'b000;
    end
    wire ipend = i_rls | i_rda | i_cti | i_thr | i_ms;
    wire [7:0] iir = {fifo_en, fifo_en, 2'b00, iid, !ipend};

    assign intr = ipend;

    // The THRE interrupt is a latch: it sets as THRE rises, when ETBEI is
    // turned on with THRE already set, and after FCR0 changes (p.16); it
    // clears on a THR write or on a read of IIR that reports it.
    always_ff @(posedge clk) begin
        thre_q <= rst || thre;
        if (rst)
            thre_ip <= 1'b0;
        else if ((thre && !thre_q) || fcr_chg ||
                 (wr_ier && din[1] && !ier[1] && thre))
            thre_ip <= 1'b1;
        else if (wr_thr || (rd_iir && iid == 3'b001 && ipend))
            thre_ip <= 1'b0;
    end

    // ---- DMA request pins (p.6 RXRDY, TXRDY) ---------------------------

    wire dma1 = fifo_en && dma_sel;
    logic rx_dma_q, tx_dma_q;
    // mode 1: RXRDY active at the trigger level or a timeout, until empty;
    // TXRDY active when empty, until full
    wire rx_dma1 = dr && (rx_n >= trig_n || timeout || rx_dma_q);
    wire tx_dma1 = tx_n == 5'd0 || (tx_dma_q && tx_n != 5'd16);
    always_ff @(posedge clk) begin
        rx_dma_q <= !rst && rx_dma1;
        tx_dma_q <= rst || tx_dma1;
    end
    assign rxrdy_n = dma1 ? !rx_dma1 : !dr;
    assign txrdy_n = dma1 ? !tx_dma1 : tx_n != 5'd0;

    // ---- register file -------------------------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            ier     <= 4'd0;
            lcr     <= 8'd0;
            mcr     <= 5'd0;
            scr     <= 8'd0;
            fifo_en <= 1'b0;
            dma_sel <= 1'b0;
            trig    <= 2'd0;
        end else begin
            if (wr_ier) ier <= din[3:0];
            if (wr_lcr) lcr <= din;
            if (wr_mcr) mcr <= din[4:0];
            if (wr_scr) scr <= din;
            if (wr_fcr) begin
                fifo_en <= din[0];
                // the other bits are programmed only with FCR0 = 1
                if (din[0]) begin
                    dma_sel <= din[3];
                    trig    <= din[7:6];
                end
            end
        end
        // the divisor latches are not touched by MR
        if (wr_dll) dll <= din;
        if (wr_dlm) dlm <= din;
    end

    always_comb begin
        case (addr)
            3'd0:    dout = dlab ? dll : rxm[rx_rd][7:0];
            3'd1:    dout = dlab ? dlm : {4'd0, ier};
            3'd2:    dout = iir;
            3'd3:    dout = lcr;
            3'd4:    dout = {3'd0, mcr};
            3'd5:    dout = lsr;
            3'd6:    dout = msr;
            default: dout = scr;
        endcase
    end
    assign dout_oe = cs && rd;

    // ---- pins ------------------------------------------------------------

    // Break forces SOUT low; loopback holds it marking and the modem
    // outputs inactive (p.20 bit 6, p.23 bit 4).
    assign sout   = loop_ ? 1'b1 : (tx_line && !lcr[6]);
    assign dtr_n  = loop_ || !mcr[0];
    assign rts_n  = loop_ || !mcr[1];
    assign out1_n = loop_ || !mcr[2];
    assign out2_n = loop_ || !mcr[3];
endmodule

`default_nettype wire
