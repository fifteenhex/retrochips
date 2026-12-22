// i82596_rx.sv - the 82596's serial receiver: start of frame, bytes,
// frame check, address filtering, and the receive FIFO's input side.
//
// RxD is sampled on `rxc_fall` ("For NRZ data the state of the RxD pin
// is sampled on the high to low transition of the clock", 290219-006
// p. 13), while carrier sense is up. A frame is everything after the
// start frame delimiter (preamble 1010..., SFD ending 11, p. 20) until
// carrier goes away ("For the End Of Carrier framing technique, the loss
// of Carrier Sense indicates the end of the frame", 210891 section
// 7.2.2); bits after the last whole byte are dropped and the frame check
// is made on the whole bytes, so such a frame with a bad check is an
// ALIGNMENT error and with a good one is good (290219-006 p. 34,
// ALNERRS; 210891 7.2.2).
//
// Address filter (p. 21 and 23, Configure byte 8 and 11, 13): the
// first ADDR LEN bytes are the destination. Promiscuous takes every
// frame; all ones is broadcast, taken unless broadcast is disabled; a
// set least significant bit of the first byte is multicast, taken when
// "MC ALL" is on or the hash table hits; anything else must equal the
// individual address, or with Multi-IA hit the same hash table.
//
// The FIFO gets nothing until the frame has passed the filter, and the
// four bytes of the frame check sequence go in only when the
// configuration keeps the CRC in memory; to know which bytes those are
// before carrier drops, the last six bytes are held back. A frame that
// passed ends with an end mark carrying its status:
//
//   bit 0  a collision during reception, after the destination
//   bit 1  the destination is not the individual address
//   bit 2  CRC error, aligned frame
//   bit 3  alignment error (CRC error, not a whole number of bytes)
//   bit 4  shorter than the minimum frame length
//   bit 5  overrun: a byte found the FIFO full and was lost
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_rx
(
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        rxc_fall,
    input  var logic        rxd,
    input  var logic        crs,          // asserted = 1
    input  var logic        cdt,          // asserted = 1
    input  var logic        enable,       // not blocked by our own transmission

    input  var logic [2:0]  addr_len,     // byte 3 bits 2:0
    input  var logic [47:0] ia,           // IA byte 0 in bits 7:0
    input  var logic [63:0] hash,
    input  var logic        prm,          // byte 8 bit 0
    input  var logic        bc_dis,       // byte 8 bit 1
    input  var logic        mc_all,       // receive every multicast frame
    input  var logic        multi_ia,     // byte 13 bit 6
    input  var logic [7:0]  min_len,      // byte 10
    input  var logic        crc_mem,      // keep the CRC in memory

    output var logic        f_push,
    output var logic [8:0]  f_data,       // {end, byte or status}
    input  var logic        f_room,       // two or more entries free
    output var logic        active,       // between SFD and the end of a frame
    output var logic [31:0] crc_out       // receive CRC register (Dump)
);
    typedef enum logic [1:0] { R_IDLE, R_PRE, R_DATA, R_SKIP } st_t;

    st_t         s;
    logic        prev;
    logic [7:1]  sh;
    logic [2:0]  bitn;
    logic [10:0] nbytes;         // bytes after the SFD, saturating
    logic [31:0] crc, crc_b;     // running, and at the last byte boundary
    logic [47:0] hold;           // the last six bytes, newest in 7:0
    logic [2:0]  nheld;
    logic [47:0] da;
    logic        decided, take, coll, ovr, not_ia;
    logic        hash_hit;

    // the bits of a frame
    wire [7:0] nb = {rxd, sh[7:1]};      // the byte completing on this bit

    // ---- filter, decided when ADDR LEN bytes have arrived ----------------
    // da holds the destination with its first byte in bits 7:0
    logic [47:0] da_n;
    always_comb begin
        da_n = da;
        if (nbytes < 11'd6)
            da_n[8*nbytes[2:0] +: 8] = nb;
    end
    logic [47:0] amask;
    always_comb begin
        amask = 48'd0;
        for (int i = 0; i < 6; i++)
            if (i < int'(addr_len)) amask[8*i +: 8] = 8'hff;
    end
    wire is_bc = ((da_n & amask) == amask);
    wire is_mc = da_n[0];
    wire is_ia = ((da_n & amask) == (ia & amask));
    wire accept = prm || (is_bc ? !bc_dis :
                          is_mc ? (mc_all || hash_hit) :
                                  (is_ia || (multi_ia && hash_hit)));

    // ---- the receiver --------------------------------------------------
    logic [31:0] crc_nb;           // crc after the completing byte
    assign crc_nb = i82596_pkg::crc_bit(crc, rxd);
    wire  [5:0]  hidx = i82596_pkg::hash_index(crc_nb[29:24]);
    // the hash table is indexed by the CRC register as it stands after
    // the last destination byte (i82596_pkg::hash_index)
    assign hash_hit = hash[hidx];

    always_ff @(posedge clk) begin
        f_push <= 1'b0;
        if (rst) begin
            s <= R_IDLE;
            active <= 1'b0;
        end else if (rxc_fall) begin
            case (s)
            R_IDLE: begin
                prev <= 1'b0;
                if (crs && enable)
                    s <= R_PRE;
            end
            R_PRE: begin
                if (!crs) begin
                    s <= R_IDLE;
                end else begin
                    prev <= rxd;
                    if (prev && rxd) begin           // the SFD's closing 11
                        s <= R_DATA;
                        active <= 1'b1;
                        bitn <= 3'd0; nbytes <= 11'd0;
                        crc <= 32'hffffffff; crc_b <= 32'hffffffff;
                        nheld <= 3'd0;
                        decided <= (addr_len == 3'd0);
                        take <= (addr_len == 3'd0);
                        not_ia <= 1'b0;
                        coll <= 1'b0; ovr <= 1'b0;
                        da <= 48'd0;
                    end
                end
            end
            R_DATA: begin
                if (!crs) begin
                    // end of frame: flush what is held, then the end mark
                    s <= R_SKIP;
                end else begin
                    if (cdt && decided) coll <= 1'b1;
                    sh <= nb[7:1];
                    crc <= crc_nb;
                    bitn <= bitn + 3'd1;
                    if (bitn == 3'd7) begin
                        crc_b <= crc_nb;
                        if (nbytes != 11'h7ff) nbytes <= nbytes + 11'd1;
                        da <= da_n;
                        hold <= {hold[39:0], nb};
                        if (nheld == 3'd6) begin
                            // the oldest held byte is frame data: it goes
                            if (take) begin
                                if (f_room) begin
                                    f_push <= 1'b1;
                                    f_data <= {1'b0, hold[47:40]};
                                end else begin
                                    ovr <= 1'b1;
                                end
                            end
                        end else begin
                            nheld <= nheld + 3'd1;
                        end
                        if (!decided && nbytes + 11'd1 == {8'd0, addr_len}) begin
                            decided <= 1'b1;
                            take <= accept;
                            not_ia <= !is_ia;
                        end
                    end
                end
            end
            R_SKIP: ;
            default: s <= R_IDLE;
            endcase
        end else if (s == R_SKIP) begin
            // drain the held bytes at the core clock, one per clock
            active <= 1'b0;
            if (!take) begin
                s <= R_IDLE;
            end else if (nheld > 3'd4 || (crc_mem && nheld != 3'd0)) begin
                nheld <= nheld - 3'd1;
                if (f_room) begin
                    f_push <= 1'b1;
                    f_data <= {1'b0, hold[8*(nheld - 3'd1) +: 8]};
                end else begin
                    ovr <= 1'b1;
                end
            end else begin
                f_push <= 1'b1;
                f_data <= {1'b1, 2'b00, ovr,
                           (nbytes < {3'd0, min_len}),
                           (bitn != 3'd0) && (crc_b != i82596_pkg::CRC_GOOD),
                           (bitn == 3'd0) && (crc_b != i82596_pkg::CRC_GOOD),
                           not_ia, coll};
                s <= R_IDLE;
            end
        end
    end

    assign crc_out = crc;

endmodule

`default_nettype wire
