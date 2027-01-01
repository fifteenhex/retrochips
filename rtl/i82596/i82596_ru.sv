// i82596_ru.sv - the 82596's Receive Unit: the receive frame area (RFDs,
// and RBDs in the flexible structure) and the receive DMA out of the
// receive FIFO, in linear, 32-bit segmented and 82586 modes.
//
// Source: 82596DX/SX data sheet 290219-006, "Receive Unit" (p. 30),
// "Receive Frame Descriptor" and "Receive Buffer Descriptor"
// (pp. 52-59), "SCB Statistical Counters" (p. 34).
//
// An RFD (figure 42): +0 status (even word) and command (odd word: EL,
// S, SF in bit 3); +4 link; +8 the RBD address; +12 the actual count
// (even word: EOF, F, count) and SIZE (odd word); +16 the frame from its
// destination address on. The first SIZE bytes of a frame go into the
// RFD from +16 -- in the simplified structure that is all of it (a
// longer frame is truncated), in the flexible structure the rest goes
// into the buffers of the RBD list.
//
// An RBD (figure 43): +0 actual count (EOF, F, count); +4 next RBD;
// +8 buffer address; +12 EL, P and SIZE.
//
// SEGMENTED AND 82586 MODES (`seg`, with `m86`; figures 40, 41, 43). The
// link and the RBD pointer are the two 16-bit offsets of the dword at +4
// (from the SCB's base, `base`), an RBD pointer of FFFFh means none. The
// segmented RFD has its ACTUAL COUNT and SIZE at +8 and the frame from
// +12; the RBD is the count (even) and the next RBD offset (odd) at +0,
// the buffer address at +4 and EL, P and SIZE at +8. The 82586 mode's RFD
// has no count or size: the frame's destination address, source address
// and length field (2 * ADDR LEN + 2 bytes, unless the address/length
// location bit puts the whole frame in the buffers, p. 58) are at +8, all
// the rest is in the RBDs, the buffer address is 24 bits and there is no
// prefetch mark.
//
// A frame with an error is "reclaimed" -- the same RFD and RBDs take the
// next frame -- unless Save Bad Frames is configured (Configure byte 2
// bit 7, p. 38). Errors update the statistical counters whatever the RU
// is doing (p. 34); a good frame that finds the RU without resources
// counts as a resource error.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_ru
(
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,
    input  var logic        le,
    input  var logic        be32,
    input  var logic        seg,           // 32-bit segmented or 82586 mode
    input  var logic        m86,           // 82586 mode
    input  var logic [31:0] base,          // the SCB's base address
    input  var logic [2:0]  addr_len,
    input  var logic        no_src_ins,    // Configure byte 3 bit 3

    input  var logic        c_start,
    input  var logic [31:0] c_addr,
    input  var logic        c_resume,
    input  var logic        c_suspend,
    input  var logic        c_abort,
    output var logic [3:0]  rus,
    output var logic        ev_fr,
    output var logic        ev_rnr,

    input  var logic        save_bf,       // Configure byte 2 bit 7
    input  var logic        pmark,         // Configure byte 0 bit 7: mark prefetched RBDs

    // counter increments, one clk_en pulse each: CRC, alignment,
    // resource, overrun, receive collision, short frame (SCB +12..+32)
    output var logic [5:0]  cnt_inc,
    output var logic [15:0] last_rx_status,

    output var logic        m_req,
    output var logic        m_we,
    output var logic [31:0] m_addr,
    output var logic [3:0]  m_be,
    output var logic [31:0] m_wd,
    input  var logic        m_done,
    input  var logic [31:0] m_rd,

    input  var logic        rf_empty,
    input  var logic [8:0]  rf_head,
    output var logic        rf_pop
);
    typedef enum logic [4:0] {
        S_WAIT, S_R0, S_R1, S_R2, S_R3, S_DATA, S_WB, S_B0, S_B1, S_B2, S_BP,
        S_BFULL, S_END, S_EBD, S_ECNT, S_EST, S_ENEXT, S_DROP
    } st_t;

    st_t         s;
    logic [31:0] rfd, link, rbd, rbd_next, rbuf;
    logic        el, sp, sf;
    logic [13:0] size, k, bsize, bk;
    logic        rbd_v, rbd_el, nores, trunc;
    logic        p_susp, p_abort, p_start;
    logic [31:0] p_addr;
    logic [7:0   ] b;
    // A structure at an odd word (a 16-bit aligned RFD or RBD, whose 32-bit
    // fields straddle two dwords) is read and written a word at a time:
    // hw is which word of a pointer is next, hw0 the first one read.
    logic        hw;
    logic [15:0] hw0;
    logic [5:0]  fs;          // the end mark's status
    logic        busy;        // a frame is being stored

    wire  head_end = rf_head[8];
    // where the RFD's frame data starts, and the 82586 mode's size of it
    wire [31:0] d_ofs = m86 ? 32'd8 : seg ? 32'd12 : 32'd16;
    wire [2:0]  alen  = (addr_len > 3'd6) ? 3'd6 : addr_len;
    wire [13:0] h86   = no_src_ins ? 14'd0 : {10'd0, alen, 1'b0} + 14'd2;
    // a pop takes effect at the end of the clock after it is asked for, so
    // the FIFO is not looked at again until it has
    wire  rf_none  = rf_empty || rf_pop;

    // the read data's views (yosys cannot select bits of a function call)
    // the word just read: at the even address in m_addr
    wire [15:0] rd_wa = i82596_pkg::get_word(le, m_rd, m_addr[1]);
    // segmented modes: a dword at an aligned address, its words and pointer
    wire [15:0] rd_sw0 = i82596_pkg::get_word(le, m_rd, 1'b0);
    wire [15:0] rd_sw1 = i82596_pkg::get_word(le, m_rd, 1'b1);
    wire [31:0] rd_p0  = i82596_pkg::get_ptr(le, 1'b0, m_rd);    // two words, low first
    // a pointer from its two words, the first one at the lower address
    function automatic logic [31:0] pcomb(input logic [15:0] w0, input logic [15:0] w1);
        pcomb = (!le && be32) ? {w0, w1} : {w1, w0};
    endfunction
    // the word of a pointer that goes at the lower address, and the other
    function automatic logic [15:0] pword(input logic [31:0] v, input logic second);
        pword = ((!le && be32) ^ second) ? v[31:16] : v[15:0];
    endfunction

    // status bits of the RFD (p. 57)
    wire  bad = fs[2] || fs[3] || fs[4] || fs[5] || nores || trunc;
    wire [15:0] rstat = {1'b1,            // 15 C
                         1'b0,            // 14 B
                         !bad,            // 13 OK
                         1'b0,            // 12 length error (not checked)
                         fs[2],           // 11 CRC error
                         fs[3],           // 10 alignment error
                         nores,           //  9 out of buffer space
                         fs[5],           //  8 DMA overrun
                         fs[4],           //  7 too short
                         1'b0,            //  6 no EOP (bit stuffing only)
                         trunc && !sf,    //  5 truncated (simplified)
                         3'b000,
                         fs[1],           //  1 not the individual address
                         fs[0]};          //  0 receive collision

    always_ff @(posedge clk) begin
        ev_fr <= 1'b0; ev_rnr <= 1'b0; rf_pop <= 1'b0;
        cnt_inc <= 6'd0;
        if (rst) begin
            s <= S_WAIT; rus <= i82596_pkg::RUS_IDLE;
            m_req <= 1'b0; m_we <= 1'b0;
            p_susp <= 1'b0; p_abort <= 1'b0; p_start <= 1'b0;
            busy <= 1'b0; hw <= 1'b0;
            last_rx_status <= 16'h0000;
        end else if (clk_en) begin
            // control commands
            if (c_start) begin
                if (busy) begin
                    p_start <= 1'b1; p_addr <= c_addr;
                end else begin
                    rfd <= c_addr; rus <= i82596_pkg::RUS_READY;
                end
            end
            if (c_resume && rus == i82596_pkg::RUS_SUSP)
                rus <= i82596_pkg::RUS_READY;
            if (c_suspend) begin
                if (busy) p_susp <= 1'b1;
                else if (rus == i82596_pkg::RUS_READY) begin rus <= i82596_pkg::RUS_SUSP; ev_rnr <= 1'b1; end
            end
            if (c_abort) begin
                if (busy) p_abort <= 1'b1;
                if (rus == i82596_pkg::RUS_READY || busy) ev_rnr <= 1'b1;
                rus <= i82596_pkg::RUS_IDLE;
            end

            case (s)
            S_WAIT: begin
                if (!rf_none) begin
                    if (rus == i82596_pkg::RUS_READY && !c_abort && !c_suspend) begin
                        busy <= 1'b1;
                        k <= 14'd0; nores <= 1'b0; trunc <= 1'b0;
                        rbd_v <= 1'b0;
                        s <= S_R0;
                    end else begin
                        s <= S_DROP;
                    end
                end
            end

            // ---- the RFD --------------------------------------------------
            S_R0: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b0; m_addr <= rfd + 32'd2; m_be <= 4'hf; hw <= 1'b0;
                end else if (m_done) begin
                    m_req <= 1'b0;
                    el <= rd_wa[15];
                    sp <= rd_wa[14];
                    sf <= m86 || rd_wa[3];
                    s <= S_R1;
                end
            end
            S_R1: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_addr <= rfd + 32'd4 + (hw ? 32'd2 : 32'd0);
                end else if (m_done) begin
                    m_req <= 1'b0;
                    if (seg) begin
                        // both offsets are in this dword; the 82586 mode has
                        // no count and size to read
                        link <= i82596_pkg::seg_addr(m86, base, rd_sw0);
                        rbd  <= i82596_pkg::seg_ptr(m86, base, rd_sw1);
                        if (m86) size <= h86;
                        s <= m86 ? S_DATA : S_R3;
                    end else if (!rfd[1]) begin
                        link <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_R2;
                    end else if (!hw) begin
                        hw0 <= rd_wa; hw <= 1'b1;
                    end else begin
                        link <= pcomb(hw0, rd_wa); hw <= 1'b0;
                        s <= S_R2;
                    end
                end
            end
            S_R2: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_addr <= rfd + 32'd8 + (hw ? 32'd2 : 32'd0);
                end else if (m_done) begin
                    m_req <= 1'b0;
                    if (!rfd[1]) begin
                        rbd <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_R3;
                    end else if (!hw) begin
                        hw0 <= rd_wa; hw <= 1'b1;
                    end else begin
                        rbd <= pcomb(hw0, rd_wa); hw <= 1'b0;
                        s <= S_R3;
                    end
                end
            end
            S_R3: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_addr <= rfd + (seg ? 32'd10 : 32'd14);
                end else if (m_done) begin
                    m_req <= 1'b0;
                    size <= rd_wa[13:0];
                    s <= S_DATA;
                end
            end

            // ---- frame bytes --------------------------------------------
            S_DATA: begin
                if (p_abort) begin
                    p_abort <= 1'b0; busy <= 1'b0;
                    s <= head_end || rf_none ? S_WAIT : S_DROP;
                    if (!rf_none && head_end) rf_pop <= 1'b1;
                end else if (!rf_none) begin
                    if (head_end) begin
                        fs <= rf_head[5:0];
                        rf_pop <= 1'b1;
                        s <= S_END;
                    end else if (k < size) begin
                        b <= rf_head[7:0]; rf_pop <= 1'b1;
                        m_addr <= rfd + d_ofs + {18'd0, k};
                        k <= k + 14'd1;
                        s <= S_WB;
                    end else if (!sf || nores) begin
                        // no room: the rest is lost
                        trunc <= 1'b1;
                        if (sf) nores <= 1'b1;
                        rf_pop <= 1'b1;
                    end else if (rbd_v && bk < bsize) begin
                        b <= rf_head[7:0]; rf_pop <= 1'b1;
                        m_addr <= rbuf + {18'd0, bk};
                        bk <= bk + 14'd1;
                        s <= S_WB;
                    end else if (rbd_v) begin
                        s <= S_BFULL;            // this buffer is full
                    end else if (rbd == 32'hffffffff) begin
                        nores <= 1'b1;
                    end else begin
                        s <= S_B0;
                    end
                end
            end
            S_WB: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_be <= i82596_pkg::be_byte(le, m_addr[1:0]);
                    m_wd <= {4{b}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    s <= S_DATA;
                end
            end
            // fetch an RBD: size and EL, buffer, next
            S_B0: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b0; m_addr <= rbd + (seg ? 32'd8 : 32'd12); m_be <= 4'hf;
                end else if (m_done) begin
                    m_req <= 1'b0;
                    bsize <= rd_wa[13:0];
                    rbd_el <= rd_wa[15];
                    s <= S_B1;
                end
            end
            S_B1: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_addr <= (seg ? rbd + 32'd4 : rbd + 32'd8) + (hw ? 32'd2 : 32'd0);
                end else if (m_done) begin
                    m_req <= 1'b0;
                    if (seg) begin
                        rbuf <= m86 ? {8'h00, rd_p0[23:0]} : rd_p0;
                        s <= S_B2;
                    end else if (!rbd[1]) begin
                        rbuf <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_B2;
                    end else if (!hw) begin
                        hw0 <= rd_wa; hw <= 1'b1;
                    end else begin
                        rbuf <= pcomb(hw0, rd_wa); hw <= 1'b0;
                        s <= S_B2;
                    end
                end
            end
            S_B2: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_addr <= (seg ? rbd : rbd + 32'd4) + (hw ? 32'd2 : 32'd0);
                end else if (m_done) begin
                    m_req <= 1'b0;
                    if (seg) begin
                        rbd_next <= i82596_pkg::seg_addr(m86, base, rd_sw1);
                        rbd_v <= 1'b1; bk <= 14'd0;
                        s <= (pmark && !m86) ? S_BP : S_DATA;
                    end else if (!rbd[1]) begin
                        rbd_next <= i82596_pkg::get_ptr(le, be32, m_rd);
                        rbd_v <= 1'b1; bk <= 14'd0;
                        s <= (pmark && !m86) ? S_BP : S_DATA;
                    end else if (!hw) begin
                        hw0 <= rd_wa; hw <= 1'b1;
                    end else begin
                        rbd_next <= pcomb(hw0, rd_wa); hw <= 1'b0;
                        rbd_v <= 1'b1; bk <= 14'd0;
                        s <= (pmark && !m86) ? S_BP : S_DATA;
                    end
                end
            end
            S_BP: begin
                // the prefetched mark: P set, the rest unchanged (p. 59)
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_addr <= rbd + (seg ? 32'd8 : 32'd12);
                    m_be <= i82596_pkg::be_word(le, rbd[1]);
                    m_wd <= {2{rbd_el, 1'b1, bsize}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    s <= S_DATA;
                end
            end
            S_BFULL: begin
                // close a full buffer (F, count) and move to the next RBD
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_addr <= rbd;
                    m_be <= i82596_pkg::be_word(le, rbd[1]);
                    m_wd <= {2{1'b0, 1'b1, bk}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    rbd_v <= 1'b0;
                    if (rbd_el) begin
                        rbd <= 32'hffffffff;     // the list is used up
                        nores <= 1'b1;
                    end else begin
                        rbd <= rbd_next;
                    end
                    s <= S_DATA;
                end
            end

            // ---- end of the frame ----------------------------------------
            S_END: begin
                // the counters, whatever happens to the frame (p. 34)
                cnt_inc <= {fs[4], fs[0] && !fs[4], fs[5], nores || trunc, fs[3], fs[2]};
                last_rx_status <= rstat;
                if (bad && !save_bf) begin
                    // reclaimed: nothing is written, the RFD takes the next frame
                    busy <= 1'b0;
                    s <= S_WAIT;
                    if (sf && rbd == 32'hffffffff) begin
                        // but the buffers are gone (p. 55: "If there are no
                        // more buffers, the 82596 Receive Unit will enter
                        // the No Resources state")
                        rus <= i82596_pkg::RUS_NORBD; ev_rnr <= 1'b1;
                    end
                end else begin
                    s <= rbd_v ? S_EBD : m86 ? S_EST : S_ECNT;
                end
            end
            S_EBD: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_addr <= rbd;
                    m_be <= i82596_pkg::be_word(le, rbd[1]);
                    m_wd <= {2{1'b1, 1'b1, bk}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    rbd_v <= 1'b0;
                    rbd <= rbd_el ? 32'hffffffff : rbd_next;
                    if (rbd_el) nores <= 1'b1;
                    s <= m86 ? S_EST : S_ECNT;
                end
            end
            S_ECNT: begin
                // the RFD's actual count: EOF, F, bytes in the RFD
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_addr <= rfd + (seg ? 32'd8 : 32'd12);
                    m_be <= i82596_pkg::be_word(le, rfd[1]);
                    m_wd <= {2{1'b1, 1'b1, k}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    s <= S_EST;
                end
            end
            S_EST: begin
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1; m_addr <= rfd;
                    m_be <= i82596_pkg::be_word(le, rfd[1]);
                    m_wd <= {2{rstat}};
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    ev_fr <= 1'b1;
                    busy <= 1'b0;
                    s <= S_WAIT;
                    if (p_start) begin
                        // a Start that came during the frame (p. 33)
                        p_start <= 1'b0; p_susp <= 1'b0;
                        rfd <= p_addr;
                    end else if (el) begin
                        rus <= i82596_pkg::RUS_NORES; ev_rnr <= 1'b1;
                    end else begin
                        rfd <= link;
                        if (sf && rbd != 32'hffffffff) s <= S_ENEXT;
                        if (sp || p_susp) begin
                            p_susp <= 1'b0;
                            rus <= i82596_pkg::RUS_SUSP; ev_rnr <= 1'b1;
                        end else if (sf && rbd == 32'hffffffff) begin
                            // the free buffer list is used up
                            rus <= i82596_pkg::RUS_NORBD; ev_rnr <= 1'b1;
                        end
                    end
                end
            end
            S_ENEXT: begin
                // hand the next free RBD to the next RFD (p. 55)
                if (!m_req) begin
                    m_req <= 1'b1; m_we <= 1'b1;
                    if (seg) begin
                        // the word at +6: an offset from the base
                        m_addr <= rfd + 32'd4; m_be <= i82596_pkg::be_word(le, 1'b1);
                        m_wd <= {2{rbd[15:0] - base[15:0]}};
                    end else if (!rfd[1]) begin
                        m_addr <= rfd + 32'd8; m_be <= 4'hf;
                        m_wd <= i82596_pkg::put_ptr(le, be32, rbd);
                    end else begin
                        m_addr <= rfd + 32'd8 + (hw ? 32'd2 : 32'd0);
                        m_be <= i82596_pkg::be_word(le, 1'b1 ^ hw);
                        m_wd <= {2{pword(rbd, hw)}};
                    end
                end else if (m_done) begin
                    m_req <= 1'b0; m_we <= 1'b0;
                    if (!seg && rfd[1] && !hw) hw <= 1'b1;
                    else begin hw <= 1'b0; s <= S_WAIT; end
                end
            end

            // ---- a frame the RU does not take -------------------------------
            S_DROP: begin
                if (!rf_none) begin
                    rf_pop <= 1'b1;
                    if (head_end) begin
                        fs <= rf_head[5:0];
                        // a good frame lost for want of resources
                        cnt_inc <= {rf_head[4], rf_head[0] && !rf_head[4], rf_head[5],
                                    (rus == i82596_pkg::RUS_NORES || rus == i82596_pkg::RUS_NORBD || rus == i82596_pkg::RUS_NOMORE)
                                    && !(rf_head[2] || rf_head[3] || rf_head[4] || rf_head[5]),
                                    rf_head[3], rf_head[2]};
                        s <= S_WAIT;
                    end
                end
            end
            default: s <= S_WAIT;
            endcase
            // a pending abort with no frame in progress
            if (p_abort && !busy) p_abort <= 1'b0;
        end
    end


endmodule

`default_nettype wire
