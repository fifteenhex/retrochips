// am7990_tx.sv - the Am7990 LANCE's serial transmitter: preamble, data,
// FCS, collision jam, truncated binary exponential backoff, deferral and
// the interpacket gap, time domain reflectometry, loss of carrier,
// babble and the heartbeat (SQE) test.
//
// Source: Am7990 LANCE Technical Manual (AMD 1986), sections 1.8.2
// (collisions, backoff, TDR, heartbeat), 1.8.3 (CRC), 1.8.8 (serial
// transmission, interpacket gap), 1.9.2 (CSR0 BABL/CERR), 1.9.4 (TMD1
// and TMD3); Am79C90 data sheet appendix B for what the Am7990 does
// differently from the C-LANCE. doc/am7990.md has the page numbers.
//
// ONE TICK IS ONE TCLK PERIOD, one bit time (100 ns). Every bit leaves
// on a tick and every timer here counts ticks. The NRZ stream goes to
// the Am7992 SIA, which does the Manchester coding; TX and TENA are
// registered and change on a tick.
//
// The transmitter takes bytes from the controller's FIFO (am7990.sv).
// `go` says a frame may start (bytes in the FIFO, or in loopback the
// whole frame); after that the FIFO must keep up or the frame ends with
// an underflow. A collision that is to be retried raises `retry` once;
// the controller then refills the FIFO from the start of the frame.
// `done` ends every frame with its status.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module am7990_tx (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        tick,
    input  var logic        en,         // TXON

    input  var logic        intl,       // internal loopback (MODE LOOP and INTL)
    input  var logic        dtcr,       // MODE DTCR: no FCS
    input  var logic        drty,       // MODE DRTY: one attempt only
    input  var logic        coll,       // MODE COLL: force a collision (internal loopback)
    input  var logic [15:0] seed,       // backoff LFSR value taken at reset

    input  var logic        go,
    input  var logic        fifo_empty,
    input  var logic [7:0]  fifo_byte,
    input  var logic        fifo_last,  // the head byte is the frame's last
    output var logic        fifo_pop,

    input  var logic        rena,       // carrier, synchronous level
    input  var logic        clsn,       // collision, synchronous level

    output var logic        tx,         // TX pin (external modes)
    output var logic        tena,       // TENA pin (external modes)
    output var logic        lb_bit,     // internal loopback stream
    output var logic        lb_on,      // internal loopback carrier

    output var logic        retry,      // one clock: collision, will retry
    output var logic        done,       // one clock: frame finished
    output var logic        st_rtry,
    output var logic        st_lcol,
    output var logic        st_lcar,
    output var logic        st_uflo,
    output var logic        st_def,
    output var logic [3:0]  st_retries, // collisions before the final attempt
    output var logic [9:0]  st_tdr,
    output var logic        babl,       // one clock: 1519th byte sent
    output var logic        cerr        // one clock: no heartbeat
);
    // Serial phases of one attempt.
    typedef enum logic [2:0] {
        T_IDLE, T_PRE, T_DATA, T_FCS, T_JAM, T_WAIT
    } tst_t;
    tst_t st;

    // Deferral: the interpacket gap after our own transmission is one
    // part (RENA ignored); after a receive it is two (part 1, 4.1 us,
    // restarts on carrier; part 2 does not). Manual 1.8.8 and Am79C90
    // appendix B item 7.
    typedef enum logic [2:0] {
        D_DONE, D_BUSY, D_TX, D_RX1, D_RX2
    } dst_t;
    dst_t       dst;
    logic [6:0] ifs_cnt;
    logic       ifs_edge;          // the tick on which the gap ended

    logic       ext;               // the line is real (not internal loopback)
    logic       carrier;
    logic       sending;           // TENA, internal or external
    logic       bit_q;
    logic [6:0] pcnt;              // preamble bit being sent
    logic [2:0] bcnt;              // bit within the byte
    logic [7:0] sh;
    logic [31:0] crc;
    logic [4:0] jcnt;              // jam bits
    logic       last_byte;         // sh holds the frame's last byte
    logic       coll_seen;
    logic       late;
    logic [9:0] dbits;             // data bits sent, saturating at 512+
    logic [10:0] nbytes;           // bytes after the SFD, saturating
    logic       babl_done;
    logic [4:0] att;               // collisions so far in this frame
    logic [19:0] bo;               // backoff ticks left
    logic [15:0] lfsr;
    logic       def_seen;
    logic       car_seen, car_lost;
    logic       tdr_stop;
    logic [9:0] tdr;
    // heartbeat window
    logic       hb_on, hb_ok;
    logic [4:0] hb_cnt;

    assign ext     = !intl;
    assign carrier = ext && (rena || clsn);

    // The reflected IEEE 802.3 CRC register, one bit at a time.
    function automatic logic [31:0] crc_bit(input logic [31:0] c, input logic b);
        crc_bit = (c[0] ^ b) ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1);
    endfunction

    logic start_ok, collide;
    assign start_ok = en && go && (bo == 20'd0) && (st == T_IDLE || st == T_WAIT) &&
                      (dst == D_DONE) && (!carrier || ifs_edge);
    // A collision is CLSN while we send; COLL forces one in internal
    // loopback from the first bit of each attempt.
    assign collide  = sending && (ext ? clsn : (coll && intl));

    logic next_bit;          // bit to put out on this tick

    always_ff @(posedge clk) begin
        fifo_pop <= 1'b0;
        retry    <= 1'b0;
        done     <= 1'b0;
        babl     <= 1'b0;
        cerr     <= 1'b0;
        if (rst || !en) begin
            st <= T_IDLE; sending <= 1'b0; bit_q <= 1'b0; ifs_edge <= 1'b0;
            dst <= D_DONE; ifs_cnt <= 7'd0; att <= 5'd0; bo <= 20'd0;
            def_seen <= 1'b0; hb_on <= 1'b0; hb_ok <= 1'b0; hb_cnt <= 5'd0;
            coll_seen <= 1'b0; late <= 1'b0; tdr <= 10'd0; tdr_stop <= 1'b0;
            car_seen <= 1'b0; car_lost <= 1'b0; babl_done <= 1'b0;
            pcnt <= 7'd0; bcnt <= 3'd0; sh <= 8'd0; crc <= 32'hFFFFFFFF;
            jcnt <= 5'd0; last_byte <= 1'b0; dbits <= 10'd0; nbytes <= 11'd0;
            st_rtry <= 1'b0; st_lcol <= 1'b0; st_lcar <= 1'b0; st_uflo <= 1'b0;
            st_def <= 1'b0; st_retries <= 4'd0; st_tdr <= 10'd0;
            if (rst) lfsr <= (seed == 16'd0) ? 16'h0001 : seed;
        end else if (tick) begin
            // the LFSR runs every bit time, so a draw depends on when it is made
            lfsr <= {1'b0, lfsr[15:1]} ^ (lfsr[0] ? 16'hB400 : 16'h0000);
            if (bo != 20'd0) bo <= bo - 20'd1;
            ifs_edge <= 1'b0;            // true for the one tick after the gap ends

            // ---- deferral ----
            case (dst)
            D_DONE: if (carrier && !start_ok) dst <= D_BUSY;
            D_BUSY: if (!carrier) begin dst <= D_RX1; ifs_cnt <= 7'd1; end
            D_RX1:  if (carrier) dst <= D_BUSY;
                    else begin
                        ifs_cnt <= ifs_cnt + 7'd1;
                        if (ifs_cnt == 7'd40) dst <= D_RX2;
                    end
            D_RX2, D_TX: begin
                ifs_cnt <= ifs_cnt + 7'd1;
                if (ifs_cnt == 7'd95) begin dst <= D_DONE; ifs_edge <= 1'b1; end
            end
            default: dst <= D_DONE;
            endcase
            // DEF: the first attempt waited for somebody else's carrier
            if (go && att == 5'd0 && (st == T_IDLE) &&
                (dst == D_BUSY || dst == D_RX1 || dst == D_RX2 || (dst == D_DONE && carrier && !ifs_edge)))
                def_seen <= 1'b1;

            // ---- heartbeat: CLSN expected after TENA falls, until RENA
            // has been low for 2.0 us (manual 1.8.2; Am79C90 B item 8) ----
            if (hb_on && !sending) begin
                if (clsn) hb_ok <= 1'b1;
                if (rena) hb_cnt <= 5'd0;
                else if (hb_cnt == 5'd19) begin
                    hb_on <= 1'b0;
                    if (!hb_ok && !clsn) cerr <= 1'b1;
                end else hb_cnt <= hb_cnt + 5'd1;
            end

            // ---- TDR and carrier, while we send (external line) ----
            if (sending && ext) begin
                if (rena) car_seen <= 1'b1;
                else if (car_seen) car_lost <= 1'b1;
                if (clsn || (car_seen && !rena)) tdr_stop <= 1'b1;
                else if (rena && !tdr_stop && tdr != 10'h3FF) tdr <= tdr + 10'd1;
            end else if (sending && !tdr_stop) begin
                if (collide) tdr_stop <= 1'b1;
                else if (tdr != 10'h3FF) tdr <= tdr + 10'd1;
            end

            if (collide && !coll_seen) begin
                coll_seen <= 1'b1;
                late      <= (dbits == 10'd512);
            end

            // ---- the serial engine ----
            case (st)
            T_IDLE, T_WAIT: begin
                if (start_ok) begin
                    st <= T_PRE; sending <= 1'b1; bit_q <= 1'b1; pcnt <= 7'd1;
                    if (hb_on) begin
                        hb_on <= 1'b0;
                        if (!hb_ok) cerr <= 1'b1;
                    end
                    coll_seen <= 1'b0; late <= 1'b0; dbits <= 10'd0; nbytes <= 11'd0;
                    tdr <= 10'd0; tdr_stop <= 1'b0; car_seen <= 1'b0; car_lost <= 1'b0;
                    crc <= 32'hFFFFFFFF; babl_done <= 1'b0;
                    if (att == 5'd0) st_def <= def_seen;
                end
            end
            T_PRE: begin
                // 62 bits of 1010..., then the two sync ones (manual 1.8.8)
                if (pcnt == 7'd64) begin
                    if (coll_seen || collide) begin
                        st <= T_JAM; jcnt <= 5'd0; bit_q <= 1'b1;
                    end else if (fifo_empty) begin
                        end_attempt(1'b0, 1'b0, 1'b1);
                    end else begin
                        st <= T_DATA; fifo_pop <= 1'b1;
                        sh <= {1'b0, fifo_byte[7:1]}; last_byte <= fifo_last;
                        bit_q <= fifo_byte[0]; bcnt <= 3'd1;
                        crc <= crc_bit(crc, fifo_byte[0]);
                        dbits <= 10'd1;
                    end
                end else begin
                    pcnt  <= pcnt + 7'd1;
                    bit_q <= (pcnt >= 7'd62) ? 1'b1 : !pcnt[0];
                end
            end
            T_DATA, T_FCS: begin
                if (dbits != 10'd512) dbits <= dbits + 10'd1;
                if (bcnt == 3'd0) begin
                    // byte boundary: one byte has gone out
                    if (nbytes != 11'h7FF) nbytes <= nbytes + 11'd1;
                    if (nbytes == 11'd1518 && !babl_done) begin
                        babl <= 1'b1; babl_done <= 1'b1;
                    end
                    if (coll_seen || collide) begin
                        st <= T_JAM; jcnt <= 5'd0; bit_q <= 1'b1;
                    end else if (st == T_DATA && last_byte) begin
                        if (dtcr) end_attempt(1'b0, 1'b0, 1'b0);
                        else begin
                            // FCS: the CRC inverted, sent from bit 0 (manual 1.8.3)
                            st <= T_FCS; jcnt <= 5'd1;
                            bit_q <= !crc[0]; sh <= 8'd0;
                            crc <= {1'b0, crc[31:1]};
                            bcnt <= 3'd1;
                        end
                    end else if (st == T_FCS) begin
                        if (jcnt == 5'd0) end_attempt(1'b0, 1'b0, 1'b0);
                        else begin
                            bit_q <= !crc[0]; crc <= {1'b0, crc[31:1]};
                            jcnt <= jcnt + 5'd1; bcnt <= 3'd1;
                        end
                    end else if (fifo_empty) begin
                        // data late from memory: the frame is truncated, no FCS
                        end_attempt(1'b0, 1'b0, 1'b1);
                    end else begin
                        fifo_pop <= 1'b1;
                        sh <= {1'b0, fifo_byte[7:1]}; last_byte <= fifo_last;
                        bit_q <= fifo_byte[0]; bcnt <= 3'd1;
                        crc <= crc_bit(crc, fifo_byte[0]);
                    end
                end else begin
                    bcnt <= bcnt + 3'd1;
                    if (st == T_DATA) begin
                        bit_q <= sh[0]; sh <= {1'b0, sh[7:1]};
                        crc <= crc_bit(crc, sh[0]);
                    end else begin
                        bit_q <= !crc[0]; crc <= {1'b0, crc[31:1]};
                        jcnt <= jcnt + 5'd1;
                    end
                end
            end
            T_JAM: begin
                // 32 bits of jam, any pattern but the CRC (manual 1.8.2)
                if (jcnt == 5'd31) begin
                    if (late) end_attempt(1'b0, 1'b1, 1'b0);
                    else if (drty || att == 5'd15) end_attempt(1'b1, 1'b0, 1'b0);
                    else begin
                        st <= T_WAIT; sending <= 1'b0; bit_q <= 1'b0;
                        att <= att + 5'd1;
                        retry <= 1'b1;
                        dst <= D_TX; ifs_cnt <= 7'd1;
                        hb_on <= ext; hb_ok <= 1'b0; hb_cnt <= 5'd0;
                    end
                end else jcnt <= jcnt + 5'd1;
            end
            default: st <= T_IDLE;
            endcase

            // the backoff is drawn when the jam ends, for the next attempt
            if (st == T_JAM && jcnt == 5'd31 && !late && !(drty || att == 5'd15)) begin
                // n = att + 1 is this collision's number
                bo <= {1'b0, r_next, 9'd0};
            end
        end
    end

    // Backoff before the nth retransmission: r slot times, r uniform in
    // [0, 2^k), k = min(n, 10) (manual 1.8.2). n = att + 1 is the
    // collision being counted when the jam ends.
    logic [3:0]  k_next;
    logic [9:0]  r_next;
    assign k_next = (att >= 5'd10) ? 4'd10 : 4'(att[3:0] + 4'd1);
    assign r_next = lfsr[9:0] & 10'((11'd1 << k_next) - 11'd1);

    task automatic end_attempt(input logic rtry_e, input logic lcol_e, input logic uflo_e);
        st <= T_IDLE; sending <= 1'b0; bit_q <= 1'b0;
        done <= 1'b1;
        st_rtry <= rtry_e; st_lcol <= lcol_e; st_uflo <= uflo_e;
        st_lcar <= ext && !rtry_e && !lcol_e && (!car_seen || car_lost);
        st_retries <= rtry_e ? 4'd15 : att[3:0];
        st_tdr <= tdr;
        att <= 5'd0; def_seen <= 1'b0;
        dst <= D_TX; ifs_cnt <= 7'd1;
        hb_on <= ext; hb_ok <= 1'b0; hb_cnt <= 5'd0;
    endtask

    assign next_bit = bit_q;
    assign tx     = ext && sending && next_bit;
    assign tena   = ext && sending;
    assign lb_bit = intl && sending && next_bit;
    assign lb_on  = intl && sending;
endmodule

`default_nettype wire
