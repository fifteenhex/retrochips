// am7990_rx.sv - the Am7990 LANCE's serial receiver: start of frame,
// bytes into the FIFO, FCS check, framing, address recognition
// (physical, logical hash, broadcast, promiscuous) and the runt filter.
//
// Source: Am7990 LANCE Technical Manual (AMD 1986), sections 1.8.1
// (addressing), 1.8.2 (collision during reception), 1.8.3 (CRC),
// 1.8.8 (serial reception, framing error), 1.9.3 (LADRF), appendix B
// (the hash); Am79C90 data sheet appendix B for the Am7990's blind
// times. doc/am7990.md has the page numbers.
//
// Bits arrive on `bit_en` (a rising RCLK, or the transmitter's tick in
// internal loopback). Carrier, collision and the blinding windows are
// looked at on `tick` (TCLK), the chip's own clock.
//
// The FIFO is empty when a frame starts: a frame's status (`eof`) is
// held until the controller has emptied the FIFO and answers `eof_ack`,
// and a new frame is not started before that. So rejecting a frame is
// simply flushing the FIFO (`flush`).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module am7990_rx (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        tick,
    input  var logic        en,         // RXON

    input  var logic        bit_en,
    input  var logic        bit_in,
    input  var logic        carrier,    // RENA, or the internal loopback carrier
    input  var logic        clsn,       // collision (external line only)
    input  var logic        tena,       // our own transmission (external)

    input  var logic        loop,       // MODE LOOP
    input  var logic        intl,       // MODE LOOP and INTL
    input  var logic        dtcr,       // MODE DTCR
    input  var logic        prom,       // MODE PROM
    input  var logic [47:0] padr,
    input  var logic [63:0] ladrf,

    output var logic        push,
    output var logic [7:0]  push_byte,
    input  var logic        full,
    output var logic        flush,      // one clock: drop the FIFO's contents

    output var logic        acc,        // one clock: the address was accepted
    output var logic        rej,        // one clock: the address was rejected
    input  var logic        drop,       // controller: discard the rest, no status
    output var logic        eof,        // status valid, held until eof_ack
    output var logic [11:0] st_bytes,   // MCNT
    output var logic        st_crc,
    output var logic        st_fram,
    output var logic        st_oflo,
    output var logic        st_runt,
    input  var logic        eof_ack
);
    typedef enum logic [2:0] {
        R_IDLE, R_SKIP, R_HUNT, R_DATA, R_IGNORE
    } rst_t;
    rst_t st;

    logic [5:0]  blind;             // ticks of blindness left
    logic        blind_rx;          // the window follows a reception
    logic        tena_q;
    logic [3:0]  skip;
    logic [1:0]  hist;              // last two bits, newest in bit 0
    logic [2:0]  bcnt;
    logic [7:1]  sh;
    logic [31:0] crc, crc_byte;
    logic [11:0] nbytes;
    logic [47:8] dest;               // the destination so far
    logic        decided, oflo;

    // The reflected IEEE 802.3 CRC register, one bit at a time. After
    // the FCS the register holds this residue (Ethernet spec. App. C).
    function automatic logic [31:0] crc_bit(input logic [31:0] c, input logic b);
        crc_bit = (c[0] ^ b) ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1);
    endfunction
    localparam logic [31:0] RESIDUE = 32'hDEBB20E3;

    // Address recognition after the sixth byte (manual 1.8.1, 1.9.3).
    // The hash is the top six bits of the CRC register after the 48
    // destination bits; appendix B's table is the check of the bit order.
    // The CRC logic is the transmitter's while it generates an FCS in
    // loopback, so the hash filter is unusable then (manual 1.9.3 DTCR).
    logic [7:0]  b_new;
    logic [31:0] c_new;
    logic [47:0] d_new;
    logic        phys_ok, bcast, logical, hash_ok, accept;
    logic [5:0]  hash;
    assign b_new   = {bit_in, sh[7:1]};
    assign c_new   = crc_bit(crc, bit_in);
    assign d_new   = {b_new, dest[47:8]};
    assign phys_ok = (d_new == padr);
    assign bcast   = (d_new == 48'hFFFF_FFFF_FFFF);
    assign logical = d_new[0];
    assign hash    = c_new[31:26];
    assign hash_ok = ladrf[hash] && !(loop && !dtcr);
    assign accept  = prom || phys_ok || (logical && (bcast || hash_ok));

    logic tx_end;        // the tick on which our TENA falls opens a window
    assign tx_end = tena_q && !tena;

    logic crc_err;
    assign crc_err = !(loop && !dtcr) && (crc_byte != RESIDUE);

    always_ff @(posedge clk) begin
        push  <= 1'b0;
        flush <= 1'b0;
        acc   <= 1'b0;
        rej   <= 1'b0;
        if (rst || !en) begin
            st <= R_IDLE; blind <= 6'd0; blind_rx <= 1'b0;
            tena_q <= 1'b0; eof <= 1'b0;
            skip <= 4'd0; hist <= 2'b11; bcnt <= 3'd0; sh <= 7'd0;
            crc <= 32'hFFFFFFFF; crc_byte <= 32'hFFFFFFFF; nbytes <= 12'd0;
            dest <= 40'd0; decided <= 1'b0; oflo <= 1'b0;
            st_bytes <= 12'd0; st_crc <= 1'b0; st_fram <= 1'b0;
            st_oflo <= 1'b0; st_runt <= 1'b0; push_byte <= 8'd0;
            flush <= !rst;
        end else begin
            if (eof_ack) eof <= 1'b0;

            if (tick) begin
                tena_q    <= tena;
                if (blind != 6'd0) blind <= blind - 6'd1;
                // 4.1 us blind after our own transmission and after a
                // reception (Am79C90 appendix B item 7d: the Am7990's)
                if (tx_end) begin blind <= 6'd41; blind_rx <= 1'b0; end
            end

            case (st)
            R_IDLE: if (tick && carrier && !eof && (loop || !tena)) begin
                if (blind == 6'd0 && !tx_end) begin
                    st <= R_SKIP; skip <= 4'd0;
                end else if (blind_rx && !tx_end) st <= R_IGNORE;
            end
            R_SKIP, R_HUNT, R_DATA: begin
                if (tick && (!carrier || (!intl && clsn && !tena))) begin
                    // end of the frame: carrier gone, or a collision ends it
                    finish();
                end else if (drop && st == R_DATA) begin
                    st <= R_IGNORE; flush <= 1'b1;
                end else if (bit_en) begin
                    if (st == R_SKIP) begin
                        // the first 8 bits after RENA are not looked at
                        skip <= skip + 4'd1;
                        if (skip == 4'd7) begin st <= R_HUNT; hist <= 2'b11; end
                    end else if (st == R_HUNT) begin
                        // the sync is "11" following a zero (manual 1.8.8)
                        hist <= {hist[0], bit_in};
                        if (hist[1:0] == 2'b01 && bit_in) begin
                            st <= R_DATA; bcnt <= 3'd0; nbytes <= 12'd0;
                            crc <= 32'hFFFFFFFF; crc_byte <= 32'hFFFFFFFF;
                            decided <= 1'b0; oflo <= 1'b0;
                        end
                    end else begin
                        sh  <= b_new[7:1];
                        crc <= c_new;
                        bcnt <= bcnt + 3'd1;
                        if (bcnt == 3'd7) begin
                            crc_byte <= c_new;
                            if (nbytes != 12'hFFF) nbytes <= nbytes + 12'd1;
                            if (!oflo) begin
                                if (full) oflo <= 1'b1;
                                else begin push <= 1'b1; push_byte <= b_new; end
                            end
                            if (!decided) begin
                                dest <= d_new[47:8];
                                if (nbytes == 12'd5) begin
                                    decided <= 1'b1;
                                    if (accept) acc <= 1'b1;
                                    else begin
                                        rej <= 1'b1; flush <= 1'b1;
                                        st <= R_IGNORE;
                                    end
                                end
                            end
                        end
                    end
                end
            end
            R_IGNORE: if (tick && !carrier) begin
                st <= R_IDLE; blind <= 6'd41; blind_rx <= 1'b1;
            end
            default: st <= R_IDLE;
            endcase
        end
    end

    // The frame has ended (manual 1.8.8): less than six bytes is no
    // frame; otherwise the status, with the CRC as last sampled on a byte
    // boundary, FRAM only with a CRC error and dribbling bits, and a runt
    // (under 64 bytes) outside loopback.
    task automatic finish();
        st <= R_IDLE;
        if (st == R_DATA) begin blind <= 6'd41; blind_rx <= 1'b1; end
        if (st == R_DATA && decided) begin
            eof      <= 1'b1;
            st_bytes <= nbytes;
            st_crc   <= crc_err;
            st_fram  <= crc_err && (bcnt != 3'd0);
            st_oflo  <= oflo;
            st_runt  <= !loop && (nbytes < 12'd64);
        end else if (st == R_DATA) begin
            flush <= 1'b1;
        end
    endtask
endmodule

`default_nettype wire
