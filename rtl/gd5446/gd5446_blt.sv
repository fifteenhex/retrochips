// gd5446_blt.sv - the CL-GD5446 BitBLT engine.
//
// Source: CL-GD5446 TRM chapter 5 (the registers) and section 9.4 (the
// behaviour); doc/gd5446.md "BitBLT" lists the facts and what is not
// settled.
//
// WHAT IT DOES. Screen-to-screen copies in either direction (GR30[0]),
// colour expansion from display memory or from the system bus
// (GR30[7], GR30[2]), 8 x 8 pattern copies with or without expansion
// (GR30[6]), solid fills (GR33[2]), the sixteen two-operand ROPs (GR32,
// Table 9-11), transparency for expanded (GR30[3]) and for 8/16-bit
// source pixels (GR34-GR35), left-side clipping (GR2F), the source
// granularity and sense bits of GR33, and the byte write protect SR2
// gives the data path when GRB[2] is set (9.4.11.3).
//
// HOW. Byte-serial: the destination is walked one byte at a time and
// gathered into qword writes, with one cached source qword (two for a
// 16-bit transparent pixel that straddles). A qword of destination costs
// one read, one write and eight lane clocks, plus a source read when the
// cache misses -- about fourteen clocks for eight bytes. The engine is
// not fast and is not meant to be: it is the behaviour, small enough for
// a mutation suite to say what it gets right.
//
// The parameter inputs are sampled the clock after `start` (the top
// latches its working copy on `start`, so they are stable from then on).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module gd5446_blt (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        start,
    input  var logic        kill_blt,          // GR31[2]
    output var logic        busy,
    output var logic        done,
    input  var logic        pause,          // GR31[5]

    input  var logic [31:0] fg,             // GR15:GR13:GR11:GR1
    input  var logic [31:0] bg,             // GR14:GR12:GR10:GR0
    input  var logic [12:0] width,          // bytes - 1
    input  var logic [10:0] height,         // lines - 1
    input  var logic [12:0] dpitch,
    input  var logic [12:0] spitch,
    input  var logic [21:0] dst,
    input  var logic [21:0] src,
    input  var logic [7:0]  clip,           // GR2F
    input  var logic [7:0]  mode,           // GR30
    input  var logic [7:0]  rop,            // GR32
    input  var logic [7:0]  modeext,        // GR33
    input  var logic [15:0] transp,         // GR35:GR34
    input  var logic [7:0]  lane_mask,      // SR2 when GRB[2], else all ones
    input  var logic [21:0] vram_mask,

    // system-to-screen data, a dword at a time
    input  var logic        sys_wr,
    input  var logic [31:0] sys_data,
    output var logic        sys_rdy,        // room for a dword
    output var logic        sys_want,       // a system-source BitBLT is running

    // display memory
    output var logic        m_req,
    output var logic        m_we,
    output var logic [18:0] m_addr,
    output var logic [7:0]  m_be,
    output var logic [63:0] m_wdata,
    input  var logic        m_ack,
    input  var logic [63:0] m_rdata
);

    typedef enum logic [3:0] {
        S_IDLE, S_SETUP, S_LINE, S_CHUNK, S_DST_RD, S_LANE, S_SRC_RD, S_SRC_RD2,
        S_SYS_WAIT, S_CHUNK_WR, S_LINE_END
    } state_t;
    state_t st;

    // latched parameters
    logic        p_expand, p_pattern, p_transp, p_sys, p_rev, p_solid, p_inv, p_dword;
    logic        p_bgclip;
    logic [1:0]  p_bpp_sel;
    logic [2:0]  p_bpp;                 // bytes per pixel, 1..4
    logic [4:0]  p_clip;                // pixels (or bytes in packed-24)
    logic [1:0]  p_skipb;               // GR2F[6:5]
    logic [3:0]  p_f;                   // the ROP as f(S,D) bits {11,10,01,00}

    // position
    logic [10:0] y;
    logic [12:0] x;                     // bytes done in the line
    logic [21:0] dst_line, src_line;
    logic [21:0] daddr, saddr;          // the current byte
    logic [2:0]  bip;                   // byte in pixel
    logic [12:0] pix;                   // pixel in line
    logic [24:0] ebit;                  // expand-from-screen bit pointer
    logic [5:0]  sysbits;               // bits of sysd consumed, 0..32
    logic        skip_pix;              // 16-bit transparent pixel in progress

    // the chunk
    logic [63:0] dbuf, wbuf;
    logic [7:0]  wmask;
    logic [2:0]  lane;

    // source cache
    logic        sc_valid, sc2_valid;
    logic [18:0] sc_addr, sc2_addr;
    logic [63:0] sc, sc2;

    // system data
    logic [31:0] sysd;
    logic        sysd_valid;
    logic [31:0] sysq;
    logic        sysq_valid;
    logic        skip_pending;          // GR2F[6:5] applies to the next dword

    assign sys_rdy  = !sysq_valid;
    assign sys_want = busy && p_sys;

    // ---- the ROP table (Table 9-11), f = {f(1,1), f(1,0), f(0,1), f(0,0)} --
    function automatic logic [3:0] rop_f(input logic [7:0] r);
        case (r)
            8'h00: rop_f = 4'b0000; 8'h90: rop_f = 4'b0001; 8'h50: rop_f = 4'b0010;
            8'hD0: rop_f = 4'b0011; 8'h09: rop_f = 4'b0100; 8'h0B: rop_f = 4'b0101;
            8'h59: rop_f = 4'b0110; 8'hDA: rop_f = 4'b0111; 8'h05: rop_f = 4'b1000;
            8'h95: rop_f = 4'b1001; 8'h06: rop_f = 4'b1010; 8'hD6: rop_f = 4'b1011;
            8'h0D: rop_f = 4'b1100; 8'hAD: rop_f = 4'b1101; 8'h6D: rop_f = 4'b1110;
            8'h0E: rop_f = 4'b1111;
            default: rop_f = 4'b1100;       // undefined codes: unverified, source copy
        endcase
    endfunction

    function automatic logic [7:0] apply_rop(input logic [7:0] s, input logic [7:0] d, input logic [3:0] f);
        apply_rop = (s & d & {8{f[3]}}) | (s & ~d & {8{f[2]}}) | (~s & d & {8{f[1]}}) | (~s & ~d & {8{f[0]}});
    endfunction

    // ---- where the source byte for this lane lives --------------------------

    // pattern geometry (Table 9-14)
    logic [21:0] pat_base;
    logic [2:0]  pat_row;
    logic [5:0]  pat_stride;            // bytes per pattern row (colour)
    always_comb begin
        pat_row = src[2:0] + y[2:0];
        case (p_bpp)
            3'd1:    begin pat_stride = 6'd8;  pat_base = {src[21:6], 6'd0}; end
            3'd2:    begin pat_stride = 6'd16; pat_base = {src[21:7], 7'd0}; end
            default: begin pat_stride = 6'd32; pat_base = {src[21:8], 8'd0}; end
        endcase
    end

    // the pattern pixel's byte offset in its row: (pix & 7) * bpp
    logic [4:0]  pat_pix;
    always_comb begin
        case (p_bpp_sel)
            2'd0:    pat_pix = {2'd0, pix[2:0]};
            2'd1:    pat_pix = {1'b0, pix[2:0], 1'b0};
            default: pat_pix = {pix[2:0], 2'd0};
        endcase
    end

    // the display-memory byte this lane needs (if any), and its qword
    logic        need_mem, need_mem2;
    logic [21:0] need_addr, need_addr2;
    always_comb begin
        need_mem   = 1'b0;
        need_mem2  = 1'b0;
        need_addr  = saddr;
        need_addr2 = saddr + 22'd1;
        if (p_solid) begin
            need_mem = 1'b0;
        end else if (p_pattern) begin
            need_mem = 1'b1;
            if (p_expand) need_addr = {src[21:3], pat_row};
            else need_addr = pat_base + 22'({3'd0, pat_row} * pat_stride) + 22'(pat_pix) + 22'(bip);
        end else if (p_expand) begin
            need_mem  = !p_sys;
            need_addr = ebit[24:3];
        end else begin
            need_mem  = !p_sys;
            need_addr = saddr;
            // a 16-bit transparent pixel is judged whole at its first byte
            need_mem2 = !p_sys && p_transp && p_bpp == 3'd2 && bip == 3'd0;
        end
    end

    // pattern pixel offset: pixel (pix & 7) * bpp; for 24-bit the row has
    // 8 pixels of 3 bytes and 8 bytes of filler, the formula above uses the
    // shift for 1/2/4 and 24 bpp is handled here instead
    logic [21:0] need_addr_fixed;
    always_comb begin
        need_addr_fixed = need_addr;
        if (p_pattern && !p_expand && p_bpp == 3'd3)
            need_addr_fixed = pat_base + 22'({3'd0, pat_row} * 6'd32) + 22'({pix[2:0], 1'b0} + {1'b0, pix[2:0]}) + 22'(bip);
    end

    logic sc_hit, sc2_hit;
    assign sc_hit  = sc_valid  && sc_addr  == need_addr_fixed[21:3];
    assign sc2_hit = sc2_valid && sc2_addr == need_addr2[21:3];

    // the source byte and the expand bit for this lane
    logic [7:0]  sbyte;
    logic        ebit_v;
    logic [7:0]  sbyte2;
    always_comb begin
        sbyte  = sc[8 * need_addr_fixed[2:0] +: 8];
        sbyte2 = sc2_hit ? sc2[8 * need_addr2[2:0] +: 8] : sc[8 * need_addr2[2:0] +: 8];
        if (p_sys) begin
            if (p_expand)
                ebit_v = sysd[{sysbits[4:3], ~sysbits[2:0]}];
            else
                ebit_v = 1'b0;
            if (!p_expand) sbyte = sysd[8 * sysbits[4:3] +: 8];
        end else if (p_pattern && p_expand) begin
            ebit_v = sbyte[~pix[2:0]];
        end else if (p_expand) begin
            ebit_v = sbyte[~ebit[2:0]];
        end else begin
            ebit_v = 1'b0;
        end
        if (p_solid) ebit_v = 1'b1;
    end

    // the pixel-level decisions for this lane
    logic        bit_eff;               // the expand bit after GR33[1]
    logic        is_bg;
    logic [7:0]  exp_byte;
    logic        clipped, skip_now, write_lane;
    logic [7:0]  src_byte, result;
    always_comb begin
        bit_eff  = ebit_v ^ (p_inv && p_sys && p_transp);
        is_bg    = !bit_eff;
        case (bip)
            3'd0:    exp_byte = is_bg ? bg[7:0]   : fg[7:0];
            3'd1:    exp_byte = is_bg ? bg[15:8]  : fg[15:8];
            3'd2:    exp_byte = is_bg ? bg[23:16] : fg[23:16];
            default: exp_byte = is_bg ? bg[31:24] : fg[31:24];
        endcase
        src_byte = (p_expand || p_solid) ? exp_byte : sbyte;
        // left-side clip: pixels, or bytes in packed-24 (GR2F)
        if (p_bpp == 3'd3) clipped = (p_expand || p_pattern) && x < 13'(p_clip);
        else               clipped = (p_expand || p_pattern) && pix < 13'(p_clip[2:0]);
        if (p_bgclip) clipped = clipped && is_bg && p_expand;
        // transparency
        skip_now = 1'b0;
        if (p_transp) begin
            if (p_expand || p_solid) skip_now = is_bg;
            else if (p_bpp == 3'd1)  skip_now = (sbyte == transp[7:0]);
            else if (p_bpp == 3'd2)  skip_now = (bip == 3'd0) ? ({sbyte2, sbyte} == transp) : skip_pix;
        end
        // the first GR2F[6:5] bytes of a system-source line are clipped
        write_lane = !clipped && !skip_now && lane_mask[lane];
        if (p_sys && x < 13'(p_skipb)) write_lane = 1'b0;
        result = apply_rop(src_byte, dbuf[8 * lane +: 8], p_f);
    end

    // ---- memory requests ----------------------------------------------------------

    logic [18:0] chunk_q;               // the qword of the chunk in hand

    always_comb begin
        m_req   = 1'b0;
        m_we    = 1'b0;
        m_addr  = chunk_q & vram_mask[21:3];
        m_be    = 8'h00;
        m_wdata = wbuf;
        case (st)
            S_DST_RD:  begin m_req = 1'b1; m_addr = chunk_q & vram_mask[21:3]; end
            S_SRC_RD:  begin m_req = 1'b1; m_addr = need_addr_fixed[21:3] & vram_mask[21:3]; end
            S_SRC_RD2: begin m_req = 1'b1; m_addr = need_addr2[21:3] & vram_mask[21:3]; end
            S_CHUNK_WR: begin m_req = |wmask; m_we = 1'b1; m_be = wmask; end
            default: ;
        endcase
    end

    // ---- the state machine ----------------------------------------------------------

    logic last_lane, line_done_after;
    assign line_done_after = (x == width);
    assign last_lane = p_rev ? (lane == 3'd0) : (lane == 3'd7);

    always_ff @(posedge clk) begin
        done <= 1'b0;

        // the system data queue: one dword in hand, one waiting
        if (sys_wr && !sysq_valid) begin
            sysq       <= sys_data;
            sysq_valid <= 1'b1;
        end

        if (rst || kill_blt) begin
            st <= S_IDLE;
            busy <= 1'b0;
            sc_valid <= 1'b0;
            sc2_valid <= 1'b0;
            sysd_valid <= 1'b0;
            sysq_valid <= 1'b0;
            skip_pending <= 1'b0;
            sysbits <= 6'd0;
            wmask <= 8'h00;
            x <= 13'd0; y <= 11'd0; lane <= 3'd0; bip <= 3'd0; pix <= 13'd0;
            skip_pix <= 1'b0;
        end else begin
            // refill the dword in hand from the queue
            if (!sysd_valid && sysq_valid) begin
                sysd         <= sysq;
                sysd_valid   <= 1'b1;
                sysq_valid   <= 1'b0;
                sysbits      <= skip_pending ? {1'b0, p_skipb, 3'd0} : 6'd0;
                skip_pending <= 1'b0;
            end

            case (st)
            S_IDLE: begin
                if (start) begin
                    busy <= 1'b1;
                    st   <= S_SETUP;
                end
            end

            S_SETUP: begin
                p_expand  <= mode[7];
                p_pattern <= mode[6];
                p_bpp_sel <= mode[5:4];
                p_bpp     <= mode[5:4] == 2'd0 ? 3'd1 : mode[5:4] == 2'd1 ? 3'd2 :
                             mode[5:4] == 2'd2 ? 3'd3 : 3'd4;
                p_transp  <= mode[3];
                p_sys     <= mode[2] && !mode[6];       // no system-source pattern fills
                p_rev     <= mode[0] && !mode[7] && !mode[6] && !mode[3] && !mode[2];
                p_solid   <= modeext[2] && mode[7] && mode[6];
                p_inv     <= modeext[1];
                p_dword   <= modeext[0];
                p_bgclip  <= modeext[3];
                p_clip    <= clip[4:0];
                p_skipb   <= clip[6:5];
                p_f       <= rop_f(rop);
                y         <= 11'd0;
                dst_line  <= dst;
                src_line  <= src;
                ebit      <= {src, 3'd0};
                sc_valid  <= 1'b0;
                sc2_valid <= 1'b0;
                sysd_valid <= 1'b0;
                sysq_valid <= 1'b0;
                sysbits   <= 6'd32;
                st        <= S_LINE;
            end

            S_LINE: begin
                skip_pending <= 1'b1;
                x     <= 13'd0;
                bip   <= 3'd0;
                pix   <= 13'd0;
                daddr <= dst_line;
                saddr <= src_line;
                skip_pix <= 1'b0;
                st    <= S_CHUNK;
            end

            S_CHUNK: begin
                lane    <= daddr[2:0];
                chunk_q <= daddr[21:3];
                wmask <= 8'h00;
                wbuf  <= 64'h0;
                st    <= S_DST_RD;
            end

            S_DST_RD: begin
                if (m_ack) begin
                    dbuf <= m_rdata;
                    st   <= S_LANE;
                end
            end

            S_LANE: begin
                if (p_sys && !sysd_valid) begin
                    st <= S_SYS_WAIT;
                end else if (p_sys && sysbits >= 6'd32) begin
                    sysd_valid <= 1'b0;             // used up: take the next dword
                end else if (need_mem && !sc_hit) begin
                    st <= S_SRC_RD;
                end else if (need_mem2 && !sc2_hit && need_addr2[21:3] != need_addr_fixed[21:3]) begin
                    st <= S_SRC_RD2;
                end else begin
                    // this lane
                    if (write_lane) begin
                        wbuf[8 * lane +: 8] <= result;
                        wmask[lane] <= 1'b1;
                    end
                    if (p_bpp == 3'd2 && bip == 3'd0) skip_pix <= skip_now;
                    // consume source: an expand bit is used up with the
                    // last byte of its pixel
                    if (p_sys) begin
                        if (p_expand) begin
                            if (bip == p_bpp - 3'd1) sysbits <= sysbits + 6'd1;
                        end else begin
                            sysbits <= sysbits + 6'd8;
                        end
                    end else if (p_expand && !p_pattern && !p_solid) begin
                        if (bip == p_bpp - 3'd1) ebit <= ebit + 25'd1;
                    end
                    // advance
                    x <= x + 13'd1;
                    if (bip == p_bpp - 3'd1) begin
                        bip <= 3'd0;
                        pix <= pix + 13'd1;
                    end else begin
                        bip <= bip + 3'd1;
                    end
                    if (p_rev) begin
                        daddr <= daddr - 22'd1;
                        saddr <= saddr - 22'd1;
                        lane  <= lane - 3'd1;
                    end else begin
                        daddr <= daddr + 22'd1;
                        saddr <= saddr + 22'd1;
                        lane  <= lane + 3'd1;
                    end
                    if (last_lane || line_done_after) st <= S_CHUNK_WR;
                end
            end

            S_SRC_RD: begin
                if (m_ack) begin
                    sc       <= m_rdata;
                    sc_addr  <= need_addr_fixed[21:3];
                    sc_valid <= 1'b1;
                    st       <= S_LANE;
                end
            end

            S_SRC_RD2: begin
                if (m_ack) begin
                    sc2       <= m_rdata;
                    sc2_addr  <= need_addr2[21:3];
                    sc2_valid <= 1'b1;
                    st        <= S_LANE;
                end
            end

            S_SYS_WAIT: begin
                if (sysd_valid) st <= S_LANE;
            end

            S_CHUNK_WR: begin
                if (!(|wmask) || m_ack) begin
                    if (x == 13'd0 || x > width) st <= S_LINE_END;   // x == 0: wrapped past 8191
                    else st <= S_CHUNK;
                end
            end

            S_LINE_END: begin
                if (p_rev) begin
                    dst_line <= dst_line - 22'(dpitch);
                    src_line <= src_line - 22'(spitch);
                end else begin
                    dst_line <= dst_line + 22'(dpitch);
                    src_line <= src_line + 22'(spitch);
                end
                // discard the rest of the source byte (or dword) at a line's end
                if (p_sys) begin
                    if (p_expand && !p_dword) sysbits <= {sysbits[5:3] + 3'(|sysbits[2:0]), 3'd0};
                    else sysbits <= 6'd32;
                end else if (p_expand && !p_pattern && !p_solid) begin
                    if (p_dword) ebit <= {ebit[24:5] + 20'(|ebit[4:0]), 5'd0};
                    else ebit <= {ebit[24:3] + 22'(|ebit[2:0]), 3'd0};
                end
                if (y == height) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    st   <= S_IDLE;
                end else begin
                    y  <= y + 11'd1;
                    st <= S_LINE;
                end
            end

            default: st <= S_IDLE;
            endcase
        end
    end

    logic _unused;
    assign _unused = &{1'b0, clip[7], mode[1], modeext[7:4], need_addr, pause, vram_mask[2:0]};

endmodule
