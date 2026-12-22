// i82596_tx.sv - the 82596's serial transmitter: deferral, preamble,
// data, frame check sequence, collisions, jam and backoff.
//
// Bits move on `txc_fall`, the falling edge of TxC ("For NRZ encoding,
// data is transferred to the TxD pin on the high to low clock
// transition", 290219-006 p. 12). Every time below is in TxC periods,
// as the Configure command's parameters are (82586 reference manual,
// 210891-002, section 3.2: interframe spacing and slot time "in TxC
// units").
//
// Frame bytes come from the transmit FIFO, which the command unit fills
// from memory; `go` says a frame is in it (or is going in). A collision
// throws the attempt away: `restart` asks the command unit to fill the
// FIFO again from the start of the frame, and the FIFO is flushed.
//
// Pins are levels: `txd` is the TxD pin, `rts_n` the RTS pin (low =
// "the 82596 has data to transmit", p. 13). `crs`, `cdt`, `cts` are the
// active-low pins already inverted and synchronised: 1 = asserted.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_tx
#(
    parameter logic [15:0] SEED = 16'hACE1    // backoff generator after reset
) (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        txc_fall,

    input  var logic        crs,
    input  var logic        cdt,
    input  var logic        cts,

    // configuration (Configure bytes, p. 39-41)
    input  var logic [1:0]  pre_len,     // byte 3 bits 5:4
    input  var logic [7:0]  ifs,         // byte 5
    input  var logic [10:0] slot,        // bytes 6, 7
    input  var logic [3:0]  retry,       // byte 7 bits 7:4
    input  var logic [2:0]  exp_prio,    // byte 4 bits 6:4
    input  var logic        tonocrs,     // byte 8 bit 3
    input  var logic        disbof,      // byte 13 bit 7

    // the frame
    input  var logic        go,          // one clock: a frame is (being) queued
    input  var logic        ready,       // enough of it is in the FIFO to start
    input  var logic        nocrc,       // do not append the FCS
    input  var logic        abort,       // CU Abort: stop now
    input  var logic        tdr,         // this frame is a TDR command's
    output var logic [15:0] tdr_res,     //   ... its result word (p. 48)
    input  var logic        f_empty,
    input  var logic [8:0]  f_data,      // {last, byte}
    output var logic        f_pop,
    output var logic        f_flush,
    output var logic        restart,     // one clock: fill the FIFO again
    output var logic        done,        // one clock: the attempt is over
    output var logic        ok,          //   ... and the frame went
    output var logic [11:0] st,          //   ... transmit status bits 11:0 (p. 45)

    output var logic        txd,
    output var logic        rts_n,
    output var logic        busy,        // between RTS and the end of the frame
    output var logic        bit_en,      // one clock: txd is a new bit
    output var logic        sending,     // the bit on txd is part of a frame
    output var logic [31:0] crc_out      // the FCS register (Dump)
);
    typedef enum logic [3:0] {
        T_IDLE, T_WAIT, T_RTS, T_PRE, T_DATA, T_CRC, T_JAM, T_BOFF, T_END
    } st_t;

    st_t         s;
    logic [7:0]  quiet;          // TxC periods since carrier went away
    logic [7:0]  hbw;            // heartbeat window after a frame
    logic        hb_seen, hb_now;
    logic [4:0]  ncoll;          // collisions of this frame, 0..16
    logic        defer, coll, late, lost_crs, lost_cts, under, aborting;
    logic [7:0]  sh;             // byte being sent
    logic [2:0]  bitn;
    logic [4:0]  pbits;          // preamble bit within a byte
    logic [3:0]  pbyte;          // preamble bytes left after this one
    logic [5:0]  cbits;
    logic [31:0] crc;
    logic [11:0] since;          // TxC periods since the preamble began
    logic [21:0] bcnt;           // backoff TxC periods left
    logic [15:0] lfsr;
    logic        last_byte;
    logic        crs_seen, t_ev;          // TDR: carrier echoed, an echo timed
    logic [1:0]  t_kind;                 // 1 open (CDT), 2 short (CRS dropped)
    logic [10:0] t_time;

    wire [7:0]  ifs_t  = ifs;
    // slot time number 0 is 2048 (210891 section 4.3, byte 8 note 2)
    wire [11:0] slot_t = (slot == 11'd0) ? 12'd2048 : {1'b0, slot};

    // ---- carrier, quiet time, heartbeat -------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            quiet <= 8'd0;
        end else if (txc_fall) begin
            if (crs)
                quiet <= 8'd0;
            else if (quiet != 8'hff)
                quiet <= quiet + 8'd1;
        end
    end
    wire quiet_ok = !crs && (quiet >= ifs_t);

    // backoff random numbers: a free-running LFSR, so the delay depends on
    // when the collision happens (any r in range is legal, 802.3 4.2.3.2.5)
    always_ff @(posedge clk) begin
        if (rst)
            lfsr <= SEED;
        else
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
    end

    // the backoff exponent: min(collisions + exponential priority, 10)
    // (210891 3.2, "Exponential Priority"), counting the collision that
    // has just happened (ncoll is still the count before it)
    wire [5:0] kexp = {1'b0, ncoll} + 6'd1 + {3'b0, exp_prio};
    wire [3:0] kk   = (kexp > 6'd10) ? 4'd10 : kexp[3:0];
    wire [9:0] rmask = 10'((11'd1 << kk) - 11'd1);
    wire [9:0] r     = lfsr[9:0] & rmask;

    wire pre_last = (pbyte == 4'd0) && (pbits == 5'd7);
    wire [3:0] pre_bytes = (pre_len == 2'd0) ? 4'd1 : (pre_len == 2'd1) ? 4'd3 :
                           (pre_len == 2'd2) ? 4'd7 : 4'd15;    // after this one

    always_ff @(posedge clk) begin
        f_pop   <= 1'b0;
        f_flush <= 1'b0;
        restart <= 1'b0;
        done    <= 1'b0;
        bit_en  <= 1'b0;
        if (rst) begin
            s        <= T_IDLE;
            txd      <= 1'b1;
            rts_n    <= 1'b1;
            sending  <= 1'b0;
            ncoll    <= 5'd0;
            hb_seen  <= 1'b0;
            hb_now   <= 1'b0;
            hbw      <= 8'd0;
            ok       <= 1'b0;
            st       <= 12'd0;
            defer    <= 1'b0;
            aborting <= 1'b0;
            crc      <= 32'hffffffff;
        end else begin
            if (abort && s != T_IDLE && s != T_END)
                aborting <= 1'b1;
            if (txc_fall) begin
                // heartbeat: CDT during the interframe spacing after a frame
                if (hbw != 8'd0) begin
                    hbw <= hbw - 8'd1;
                    if (cdt) hb_seen <= 1'b1;
                end
                since <= since + 12'd1;
            end
            case (s)
            T_IDLE: begin
                txd <= 1'b1; rts_n <= 1'b1; sending <= 1'b0;
                if (go) begin
                    s <= T_WAIT;
                    ncoll <= 5'd0;
                    defer <= crs;
                    late <= 1'b0; lost_crs <= 1'b0; lost_cts <= 1'b0;
                    under <= 1'b0; aborting <= 1'b0;
                    hb_now <= hb_seen;
                    hb_seen <= 1'b0;
                end
            end
            T_WAIT: begin
                if (aborting) begin
                    s <= T_END;
                end else if (txc_fall) begin
                    if (crs) defer <= 1'b1;
                    if (quiet_ok && ready) begin
                        rts_n <= 1'b0;
                        s <= T_RTS;
                    end
                end
            end
            T_RTS: if (txc_fall) begin
                if (aborting) begin
                    s <= T_END;
                end else if (cts) begin
                    s <= T_PRE;
                    txd <= 1'b1;            // the preamble's first bit
                    bit_en <= 1'b1; sending <= 1'b1;
                    pbits <= 5'd0; pbyte <= pre_bytes;
                    since <= 12'd0;
                    coll <= 1'b0;
                    crc <= 32'hffffffff;
                    crs_seen <= 1'b0; t_ev <= 1'b0; t_kind <= 2'd0;
                end
            end
            T_PRE: if (txc_fall) begin
                if (cdt) coll <= 1'b1;
                if (!cts) begin
                    lost_cts <= 1'b1;
                    s <= T_END;
                end else if (pre_last) begin
                    // last preamble bit sent (it was the SFD's closing 1)
                    if (coll || cdt || aborting) begin
                        s <= T_JAM; cbits <= 6'd0; txd <= 1'b1; bit_en <= 1'b1;
                        coll <= coll || cdt;
                    end else if (f_empty) begin
                        under <= 1'b1;
                        s <= T_JAM; cbits <= 6'd0; txd <= 1'b1; bit_en <= 1'b1;
                    end else begin
                        sh <= f_data[7:0]; last_byte <= f_data[8];
                        f_pop <= 1'b1;
                        txd <= f_data[0]; bit_en <= 1'b1;
                        crc <= i82596_pkg::crc_bit(crc, f_data[0]);
                        bitn <= 3'd1;
                        s <= T_DATA;
                    end
                end else begin
                    if (pbits == 5'd7) begin
                        pbits <= 5'd0; pbyte <= pbyte - 4'd1;
                        txd <= 1'b1;
                    end else begin
                        pbits <= pbits + 5'd1;
                        // 1010...: bit i is 1 when i is even; the SFD ends 11
                        txd <= (pbyte == 4'd0 && pbits == 5'd6) ? 1'b1 : pbits[0];
                    end
                    bit_en <= 1'b1;
                end
            end
            T_DATA, T_CRC: if (txc_fall) begin
                // TDR (pp. 47-48): the time from the start of transmission
                // to an echo -- CDT going active, or carrier sense dropping
                if (crs) crs_seen <= 1'b1;
                if (tdr && !t_ev && (cdt || (crs_seen && !crs))) begin
                    t_ev <= 1'b1;
                    t_kind <= cdt ? 2'd1 : 2'd2;
                    t_time <= (since > 12'd2047) ? 11'h7ff : since[10:0];
                end
                if (!cts) begin
                    lost_cts <= 1'b1;
                    txd <= 1'b1;
                    s <= T_END;
                end else if (cdt || aborting || (!crs && !tonocrs && !tdr)) begin
                    if (cdt) begin
                        coll <= 1'b1;
                        if (since > slot_t) late <= 1'b1;
                    end
                    if (!crs && !tonocrs && !cdt) lost_crs <= 1'b1;
                    s <= T_JAM; cbits <= 6'd0; txd <= 1'b1; bit_en <= 1'b1;
                end else begin
                    if (!crs && !tdr) lost_crs <= 1'b1;     // TONOCRS = 1: noted, not fatal
                    bit_en <= 1'b1;
                    if (s == T_DATA) begin
                        if (bitn == 3'd0) begin
                            if (last_byte) begin
                                if (nocrc) begin
                                    txd <= 1'b1; s <= T_END;
                                    bit_en <= 1'b0;
                                end else begin
                                    s <= T_CRC;
                                    txd <= ~crc[0];
                                    cbits <= 6'd1;
                                end
                            end else if (f_empty) begin
                                under <= 1'b1;
                                s <= T_JAM; cbits <= 6'd0; txd <= 1'b1;
                            end else begin
                                sh <= f_data[7:0]; last_byte <= f_data[8];
                                f_pop <= 1'b1;
                                txd <= f_data[0];
                                crc <= i82596_pkg::crc_bit(crc, f_data[0]);
                                bitn <= 3'd1;
                            end
                        end else begin
                            txd <= sh[bitn];
                            crc <= i82596_pkg::crc_bit(crc, sh[bitn]);
                            bitn <= bitn + 3'd1;
                        end
                    end else begin
                        if (cbits == 6'd32) begin
                            txd <= 1'b1; s <= T_END; bit_en <= 1'b0;
                        end else begin
                            txd <= ~crc[cbits[4:0]];
                            cbits <= cbits + 6'd1;
                        end
                    end
                end
            end
            T_JAM: if (txc_fall) begin
                // 32 bits of ones (210891 7.2.1: "four bytes of all ones")
                if (cbits == 6'd31) begin
                    txd <= 1'b1; rts_n <= 1'b1; sending <= 1'b0;
                    f_flush <= 1'b1;
                    if (coll && !aborting && !under && !lost_crs && !tdr) begin
                        if (ncoll + 5'd1 > {1'b0, retry}) begin
                            ncoll <= ncoll + 5'd1;
                            s <= T_END;
                        end else begin
                            ncoll <= ncoll + 5'd1;
                            bcnt <= disbof ? 22'd0 : 22'(r) * 22'(slot_t);
                            restart <= 1'b1;    // refill from the frame start
                            s <= T_BOFF;
                        end
                    end else begin
                        s <= T_END;
                    end
                end else begin
                    cbits <= cbits + 6'd1;
                    txd <= 1'b1; bit_en <= 1'b1;
                end
            end
            T_BOFF: begin
                if (aborting) begin
                    s <= T_END;
                end else if (txc_fall) begin
                    if (bcnt == 22'd0) begin
                        s <= T_WAIT;
                    end else begin
                        bcnt <= bcnt - 22'd1;
                    end
                end
            end
            T_END: begin
                txd <= 1'b1; rts_n <= 1'b1; sending <= 1'b0;
                done <= 1'b1;
                ok   <= !aborting && !under && !lost_cts && !(lost_crs && !tonocrs)
                        && !(ncoll > {1'b0, retry});
                // TDR result: LNK OK, XCVR PRB (no carrier for the whole
                // frame), ET OPN (CDT), ET SRT (carrier dropped); TIME
                tdr_res <= t_ev ? {1'b0, 1'b0, t_kind == 2'd1, t_kind == 2'd2, 1'b0, t_time}
                         : crs_seen ? 16'h87ff : 16'h47ff;
                st   <= {late, lost_crs, lost_cts, under, defer, hb_now,
                         ncoll > {1'b0, retry}, 1'b0, ncoll[3:0]};
                f_flush <= 1'b1;
                hbw <= ifs_t;
                s <= T_IDLE;
            end
            default: s <= T_IDLE;
            endcase
        end
    end

    assign busy = !rts_n;
    assign crc_out = crc;

endmodule

`default_nettype wire
