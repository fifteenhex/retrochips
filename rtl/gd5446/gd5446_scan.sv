// gd5446_scan.sv - the CL-GD5446 display pipeline: CRTC timing, display
// FIFO, packed-pixel formatting and the hardware cursor.
//
// Source: CL-GD5446 TRM chapter 4 (CRTC registers, Tables 4-2 and 4-3),
// 8.2 (SR7), 8.7-8.10 (cursor), 8.37 (HDR), 9.3 (pixel formats), 9.8 and
// 9.14.2 (cursor pattern), 9.11 (CRTC programming).
//
// COUNTERS. The horizontal counter counts characters of eight pixels
// (sixteen in clock-doubled 8-bpp, where the 16-bit data path carries two
// pixels a DCLK), zero at the first displayed pixel; the vertical counter
// counts scanlines, zero at the top displayed line (9.11.2). Each event
// compares as Table 4-2 says: blank end and sync end on their low bits
// only, extended when CR1B[5] or CR1B[7] allows CR1A's bits in.
//
// ADDRESSING. Extended modes address the frame buffer in dwords: the
// Screen Start A value (Table 4-3) times four is the first byte, and the
// Offset (CR13 with CR1B[4]) times eight is the pitch. That is how the
// Cirrus BIOS, Linux cirrusfb and Picasso96 program the chip. The VGA
// byte/word/dword rotation (CR17[6], CR14[6]) is for the compatibility
// modes this core does not display, and is recorded as a gap.
//
// THE FIFO. A line is prefetched from the end of the previous line's
// active video; sixteen qwords of FIFO, refilled whenever the memory port
// is free. A pixel that finds the FIFO empty is black and counted in
// `underruns`.
//
// THE CURSOR. 32 x 32 or 64 x 64 (SR12[2]), pattern SR13 at the top 16
// Kbytes of memory, two planes: plane 0 bit and plane 1 bit = 00
// transparent, 10 invert, 01 background (extended LUT entry 0), 11
// foreground (entry Fh) -- the coding of the TRM's HWC_XMPL.CPP. A 32 x
// 32 pattern is 128 bytes of plane 0 then 128 of plane 1; a 64 x 64 row
// is 8 bytes of plane 0 then 8 of plane 1 (9.14.2).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module gd5446_scan #(
    parameter int VRAM_BYTES = 4 * 1024 * 1024
) (
    input  var logic         clk,
    input  var logic         rst,
    input  var logic         pclk_en,

    input  var logic [511:0] cr_flat,
    input  var logic [255:0] sr_flat,
    input  var logic [511:0] ar_flat,
    input  var logic [7:0]   misc,
    input  var logic [7:0]   hdr,
    input  var logic [7:0]   pixmask,
    input  var logic [10:0]  cur_x,
    input  var logic [10:0]  cur_y,

    output var logic         m_req,
    output var logic         m_we,
    output var logic [18:0]  m_addr,
    output var logic [7:0]   m_be,
    output var logic [63:0]  m_wdata,
    input  var logic         m_ack,
    input  var logic [63:0]  m_rdata,

    output var logic         de,
    output var logic         hs,
    output var logic         vs,
    output var logic         blank,
    output var logic         border,
    output var logic         vs_start,
    output var logic [9:0]   line,
    output var logic [7:0]   pix_index,
    output var logic         pix_lookup,
    output var logic [23:0]  pix_direct,
    output var logic [1:0]   cur_sel,
    output var logic [15:0]  underruns
);

    // ---- registers as bytes -------------------------------------------------

    logic [7:0] cr [0:63];
    logic [7:0] sr [0:31];
    logic [7:0] ar [0:31];
    always_comb begin
        for (int i = 0; i < 64; i++) cr[i] = cr_flat[8*i +: 8];
        for (int i = 0; i < 32; i++) sr[i] = sr_flat[8*i +: 8];
        for (int i = 0; i < 32; i++) ar[i] = ar_flat[8*i +: 8];
    end

    // ---- the mode ---------------------------------------------------------------

    logic        ext_mode;          // SR7[0]
    logic [2:0]  path;              // SR7[3:1]
    logic        pal_mode;          // the DAC is in palette mode
    logic        mux8;              // clock-doubled 8 bpp: 16 pixels a character
    logic [2:0]  bpp;               // bytes per pixel in memory
    logic [3:0]  pix_per_char;      // 8 or 16

    always_comb begin
        ext_mode = sr[5'h07][0];
        path     = sr[5'h07][3:1];
        pal_mode = !hdr[7] || (hdr[7:6] == 2'b11 && hdr[3:0] == 4'hA);
        case (path)
            3'b011:  bpp = 3'd2;
            3'b010:  bpp = 3'd3;
            3'b100:  bpp = 3'd4;
            default: bpp = 3'd1;
        endcase
        if (!ext_mode) bpp = 3'd1;
        mux8 = ext_mode && path == 3'b011 && pal_mode;
        pix_per_char = mux8 ? 4'd15 : 4'd7;     // last pixel index in a character
    end

    // ---- timing values (Table 4-2) -------------------------------------------

    logic        ext_blank;         // CR1A's blank end bits in use
    logic [7:0]  h_total, h_disp_end, h_blank_start, h_blank_end, h_sync_start;
    logic [4:0]  h_sync_end;
    logic [9:0]  v_total, v_disp_end, v_blank_start, v_blank_end, v_sync_start, line_cmp;
    logic [3:0]  v_sync_end;
    logic [19:0] start_addr;        // dwords
    logic [8:0]  offset;            // Offset register, in units of 8 bytes
    logic [21:0] pitch_bytes;
    logic [21:0] start_bytes;

    always_comb begin
        ext_blank     = cr[6'h1B][5] || cr[6'h1B][7];
        h_total       = cr[6'h00] + 8'd5;
        h_disp_end    = cr[6'h01];
        h_blank_start = cr[6'h02];
        h_blank_end   = ext_blank ? {cr[6'h1A][5:4], cr[6'h05][7], cr[6'h03][4:0]}
                                  : {2'd0, cr[6'h05][7], cr[6'h03][4:0]};
        h_sync_start  = cr[6'h04];
        h_sync_end    = cr[6'h05][4:0];
        v_total       = {cr[6'h07][5], cr[6'h07][0], cr[6'h06]} + 10'd2;
        v_disp_end    = {cr[6'h07][6], cr[6'h07][1], cr[6'h12]};
        v_blank_start = {cr[6'h09][5], cr[6'h07][3], cr[6'h15]};
        v_blank_end   = ext_blank ? {cr[6'h1A][7:6], cr[6'h16]} : {2'd0, cr[6'h16]};
        v_sync_start  = {cr[6'h07][7], cr[6'h07][2], cr[6'h10]};
        v_sync_end    = cr[6'h11][3:0];
        line_cmp      = {cr[6'h09][6], cr[6'h07][4], cr[6'h18]};
        start_addr    = {cr[6'h1D][7], cr[6'h1B][3:2], cr[6'h1B][0], cr[6'h0C], cr[6'h0D]};
        offset        = {cr[6'h1B][4], cr[6'h13]};
        pitch_bytes   = {10'd0, offset, 3'd0};
        start_bytes   = {start_addr, 2'd0};
    end

    // ---- counters ------------------------------------------------------------------

    logic [3:0]  pc;                // pixel in character
    logic [7:0]  hc;                // character
    logic [9:0]  vc;                // scanline
    logic [4:0]  rs;                // row scan (CR9[4:0] repeats)
    logic        dbl;               // scan-double phase (CR9[7])
    logic        v2;                // CR17[2]: vertical counter at half rate
    logic        hb, hsy, vb, vsy;  // blanking and syncs
    logic        timing_en;

    logic        de_h, de_v;
    logic        char_end;
    assign timing_en = cr[6'h17][7];
    assign de_h      = hc <= h_disp_end;
    assign de_v      = vc <= v_disp_end;
    assign char_end  = (pc == pix_per_char);

    logic rs_last;
    assign rs_last = (rs == cr[6'h09][4:0]) && (!cr[6'h09][7] || dbl);

    // the display line counter (y of the picture) and the memory line
    logic [9:0]  disp_y;
    logic [21:0] line_base;         // the memory line being displayed

    always_ff @(posedge clk) begin
        vs_start <= 1'b0;
        if (rst || !timing_en) begin
            pc <= 4'd0; hc <= 8'd0; vc <= 10'd0; rs <= 5'd0; dbl <= 1'b0; v2 <= 1'b0;
            hb <= 1'b0; hsy <= 1'b0; vb <= 1'b0; vsy <= 1'b0;
            disp_y <= 10'd0;
        end else if (pclk_en) begin
            if (!char_end) begin
                pc <= pc + 4'd1;
            end else begin
                pc <= 4'd0;
                // horizontal events, evaluated at the character boundary
                if (hc + 8'd1 == h_blank_start) hb <= 1'b1;
                else if (ext_blank ? ((hc + 8'd1) == h_blank_end)
                                   : ((hc[5:0] + 6'd1) == h_blank_end[5:0])) hb <= 1'b0;
                if (hc + 8'd1 == h_sync_start) hsy <= 1'b1;
                else if (hc[4:0] + 5'd1 == h_sync_end) hsy <= 1'b0;
                if (hc == h_total - 8'd1) begin
                    hc <= 8'd0;
                    hb <= (h_blank_start == 8'd0);
                    hsy <= (h_sync_start == 8'd0) ? 1'b1 : hsy;
                    // a scanline ends: the vertical counter advances once
                    // the row repeats (CR9) and the half-rate bit (CR17[2])
                    // are done
                    if (cr[6'h17][2] && !v2) begin
                        v2 <= 1'b1;
                    end else begin
                        v2 <= 1'b0;
                        if (cr[6'h09][7] && !dbl) begin
                            dbl <= 1'b1;
                        end else begin
                            dbl <= 1'b0;
                            if (rs == cr[6'h09][4:0]) rs <= 5'd0;
                            else rs <= rs + 5'd1;
                        end
                        // the vertical total ends the frame whatever the
                        // row-scan counter stands at, and clears it
                        if (vc == v_total - 10'd1) begin
                            vc <= 10'd0;
                            rs <= 5'd0;
                            dbl <= 1'b0;
                            disp_y <= 10'd0;
                            vb <= (v_blank_start == 10'd0);
                            vsy <= (v_sync_start == 10'd0);
                            if (v_sync_start == 10'd0) vs_start <= 1'b1;
                        end else begin
                            if (vc + 10'd1 == v_blank_start) vb <= 1'b1;
                            else if (ext_blank ? ((vc + 10'd1) == v_blank_end)
                                               : ((vc[7:0] + 8'd1) == v_blank_end[7:0])) vb <= 1'b0;
                            if (vc + 10'd1 == v_sync_start) begin
                                vsy <= 1'b1;
                                vs_start <= 1'b1;
                            end else if (vc[3:0] + 4'd1 == v_sync_end) vsy <= 1'b0;
                            vc <= vc + 10'd1;
                            if (de_v) disp_y <= disp_y + 10'd1;
                        end
                    end
                end else begin
                    hc <= hc + 8'd1;
                end
            end
        end
    end

    // the next memory line, settled at the display end of each line: the
    // frame's first line is Screen Start A, a line compare match restarts
    // at 0 (Screen B), a repeated row (CR9) stays, otherwise the pitch
    logic [21:0] next_base;
    always_comb begin
        if (vc == v_total - 10'd1) next_base = start_bytes;
        else if (vc == line_cmp && rs_last) next_base = 22'd0;
        else if (rs_last) next_base = line_base + pitch_bytes;
        else next_base = line_base;
    end

    // ---- the display fetch ------------------------------------------------------

    localparam int FIFO_N = 16;
    logic [63:0] fifo [0:FIFO_N-1];
    logic [4:0]  f_wr, f_rd;        // one extra bit for full/empty
    logic        f_empty, f_full;
    assign f_empty = (f_wr == f_rd);
    assign f_full  = (f_wr[3:0] == f_rd[3:0]) && (f_wr[4] != f_rd[4]);

    logic [21:0] fetch_addr;        // next qword to fetch (byte address, qword aligned)
    logic [12:0] fetch_left;        // qwords still to fetch for the line
    logic        fetching;
    logic        screen_off;
    assign screen_off = sr[5'h01][5];

    // bytes the line needs: characters * pixels * bpp, plus the skip
    logic [12:0] line_qwords;
    logic [15:0] line_bytes;
    always_comb begin
        line_bytes  = 16'({h_disp_end, 3'd0} + 16'd8) * 16'(mux8 ? 3'd2 : bpp);
        if (mux8) line_bytes = {4'd0, h_disp_end + 8'd1, 4'd0};
        line_qwords = 13'((line_bytes + 16'(line_base_sel[2:0]) + 16'd7) >> 3);
    end
    logic [21:0] line_base_sel;
    assign line_base_sel = next_base;

    // cursor fetch
    logic        cur_en, cur_big;
    logic [21:0] cur_base;
    logic [10:0] cur_row;           // row of the cursor on the coming line
    logic        cur_on_line;
    logic [63:0] cur_p0, cur_p1;    // the row's plane bits, display order left = bit 63
    logic [1:0]  cur_fetch;         // 0 idle, 1 plane 0 pending, 2 plane 1 pending
    assign cur_en   = sr[5'h12][0];
    assign cur_big  = sr[5'h12][2];
    assign cur_base = 22'(VRAM_BYTES - 16384) +
                      (cur_big ? {8'd0, sr[5'h13][5:2], 10'd0} : {8'd0, sr[5'h13][5:0], 8'd0});

    logic [9:0] next_disp_y;
    assign next_disp_y = (vc == v_total - 10'd1) ? 10'd0 : (de_v ? disp_y + 10'd1 : disp_y);
    logic next_displayed;
    assign next_displayed = (vc == v_total - 10'd1) ? 1'b1 : (vc + 10'd1 <= v_disp_end);

    always_comb begin
        cur_row     = 11'(next_disp_y) - cur_y;
        cur_on_line = cur_en && next_displayed && 11'(next_disp_y) >= cur_y &&
                      cur_row < (cur_big ? 11'd64 : 11'd32);
    end

    logic [21:0] cur_addr0, cur_addr1;
    always_comb begin
        if (cur_big) begin
            cur_addr0 = cur_base + {12'd0, cur_row[5:0], 4'd0};
            cur_addr1 = cur_addr0 + 22'd8;
        end else begin
            cur_addr0 = cur_base + {15'd0, cur_row[4:1], 3'd0};
            cur_addr1 = cur_addr0 + 22'd128;
        end
    end

    // the memory port: cursor rows first, then the line
    always_comb begin
        m_we    = 1'b0;
        m_be    = 8'h00;
        m_wdata = 64'h0;
        m_req   = 1'b0;
        m_addr  = fetch_addr[21:3];
        if (cur_fetch == 2'd1) begin
            m_req  = 1'b1;
            m_addr = cur_addr0[21:3];
        end else if (cur_fetch == 2'd2) begin
            m_req  = 1'b1;
            m_addr = cur_addr1[21:3];
        end else if (fetching && !f_full) begin
            m_req  = 1'b1;
        end
    end

    // byte-reverse a 64-bit pattern word so bit 63 is the leftmost pixel
    function automatic logic [63:0] disp_order(input logic [63:0] q);
        for (int i = 0; i < 8; i++) disp_order[8*(7-i) +: 8] = q[8*i +: 8];
    endfunction

    // a new line's fetch begins at the end of the active video of the
    // line before it (or the end of the frame's last line)
    logic start_fetch;
    assign start_fetch = pclk_en && char_end && (hc == h_disp_end) && next_displayed && !screen_off;

    logic [10:0] cur_row_q;         // the row the fetched pattern belongs to
    logic        cur_row_valid;

    always_ff @(posedge clk) begin
        if (rst || !timing_en) begin
            f_wr <= 5'd0; f_rd <= 5'd0;
            fetching <= 1'b0; fetch_left <= 13'd0; fetch_addr <= 22'd0;
            line_base <= 22'd0;
            cur_fetch <= 2'd0; cur_row_valid <= 1'b0; cur_row_q <= 11'd0;
            cur_p0 <= 64'h0; cur_p1 <= 64'h0;
        end else begin
            if (start_fetch) begin
                // flush and restart for the coming line
                f_wr       <= 5'd0;
                f_rd       <= 5'd0;
                line_base  <= next_base;
                fetch_addr <= {next_base[21:3], 3'd0};
                fetch_left <= line_qwords;
                fetching   <= 1'b1;
                cur_fetch  <= cur_on_line ? 2'd1 : 2'd0;
                cur_row_valid <= cur_on_line;
                cur_row_q  <= cur_row;
            end else if (m_ack) begin
                if (cur_fetch == 2'd1) begin
                    cur_p0 <= cur_big ? disp_order(m_rdata)
                                      : (cur_row_q[0] ? {disp_order(m_rdata)[31:0], 32'h0}
                                                      : {disp_order(m_rdata)[63:32], 32'h0});
                    cur_fetch <= 2'd2;
                end else if (cur_fetch == 2'd2) begin
                    cur_p1 <= cur_big ? disp_order(m_rdata)
                                      : (cur_row_q[0] ? {disp_order(m_rdata)[31:0], 32'h0}
                                                      : {disp_order(m_rdata)[63:32], 32'h0});
                    cur_fetch <= 2'd0;
                end else if (fetching) begin
                    fifo[f_wr[3:0]] <= m_rdata;
                    f_wr       <= f_wr + 5'd1;
                    fetch_addr <= fetch_addr + 22'd8;
                    fetch_left <= fetch_left - 13'd1;
                    if (fetch_left == 13'd1) fetching <= 1'b0;
                end
            end
            // the pixel side pops
            if (pop) f_rd <= f_rd + 5'd1;
        end
    end

    // ---- the pixel side ---------------------------------------------------------
    //
    // A byte shifter fed from the FIFO: `pb` holds `pbn` bytes, pb[7:0] the
    // next one. Each clock consumes 0, 1 (a skipped byte before the line)
    // or `take` bytes, and appends a qword behind what is left whenever
    // eight bytes of room and a FIFO entry exist.

    logic [127:0] pb;
    logic [4:0]   pbn;
    logic         pop;
    logic [2:0]   skip_left;
    logic         de_i;
    logic [2:0]   take;             // bytes a pixel takes
    logic [2:0]   consume;
    logic [4:0]   left;
    logic         underrun;

    assign de_i = de_h && de_v && timing_en && !screen_off;
    assign take = mux8 ? 3'd1 : bpp;

    always_comb begin
        consume  = 3'd0;
        underrun = 1'b0;
        if (skip_left != 3'd0) begin
            if (pbn != 5'd0) consume = 3'd1;
        end else if (pclk_en && de_i) begin
            if (pbn >= {2'd0, take}) consume = take;
            else underrun = 1'b1;
        end
        left = pbn - {2'd0, consume};
        pop  = (left <= 5'd8) && !f_empty && !start_fetch;
    end

    logic [31:0] pix_word;
    assign pix_word = pb[31:0];

    always_ff @(posedge clk) begin
        if (rst || !timing_en) begin
            pb <= 128'h0; pbn <= 5'd0; skip_left <= 3'd0; underruns <= 16'd0;
        end else if (start_fetch) begin
            pb <= 128'h0;
            pbn <= 5'd0;
            skip_left <= next_base[2:0];
        end else begin
            if (consume != 3'd0 && skip_left != 3'd0) skip_left <= skip_left - 3'd1;
            if (underrun) underruns <= underruns + 16'd1;
            pb  <= (pb >> (8 * consume)) | (pop ? (128'(fifo[f_rd[3:0]]) << (8 * left)) : 128'h0);
            pbn <= left + (pop ? 5'd8 : 5'd0);
        end
    end

    logic [11:0] px;                // the pixel's x on the display
    logic [10:0] cx;
    always_comb begin
        px = mux8 ? {hc, 4'd0} + 12'(pc) : {1'b0, hc, 3'd0} + 12'(pc);
        cx = 11'(px) - cur_x;
    end

    always_ff @(posedge clk) begin
        if (rst || !timing_en) begin
            pix_index <= 8'h0; pix_lookup <= 1'b1; pix_direct <= 24'h0; cur_sel <= 2'd0;
            de <= 1'b0; hs <= 1'b0; vs <= 1'b0; blank <= 1'b1; border <= 1'b0;
        end else if (pclk_en) begin
            // the pixel out, one pclk behind the counters
            de     <= de_i;
            hs     <= hsy ^ misc[6];         // MISC[6]: 1 = negative HSYNC
            vs     <= vsy ^ misc[7];
            blank  <= hb || vb || screen_off;
            border <= !(de_h && de_v) && !hb && !vb;
            pix_lookup <= 1'b1;
            pix_index  <= 8'h00;
            pix_direct <= 24'h0;
            if (de_i && consume != 3'd0 && skip_left == 3'd0) begin
                if (!ext_mode || bpp == 3'd1 || mux8) begin
                    pix_index <= pix_word[7:0];
                    if (hdr == 8'hC8) begin
                        pix_lookup <= 1'b0;                 // 8-bpp grayscale
                        pix_direct <= {3{pix_word[7:0]}};
                    end else if (hdr == 8'hC9) begin
                        pix_lookup <= 1'b0;                 // 3:3:2 direct colour
                        pix_direct <= {{2{pix_word[7:5]}}, pix_word[7:6], {2{pix_word[4:2]}}, pix_word[4:3],
                                       {4{pix_word[1:0]}}};
                    end
                end else if (bpp == 3'd2) begin
                    if (hdr[6] && hdr[3:0] == 4'h1) begin
                        pix_lookup <= 1'b0;                 // 5:6:5
                        pix_direct <= {pix_word[15:11], pix_word[15:13],
                                       pix_word[10:5], pix_word[10:9],
                                       pix_word[4:0], pix_word[4:2]};
                    end else if (hdr[4] && pix_word[15]) begin
                        pix_index <= pix_word[7:0];         // 5:5:5 with 256-colour mix
                    end else begin
                        pix_lookup <= 1'b0;                 // 5:5:5
                        pix_direct <= {pix_word[14:10], pix_word[14:12],
                                       pix_word[9:5], pix_word[9:7],
                                       pix_word[4:0], pix_word[4:2]};
                    end
                end else begin
                    pix_lookup <= 1'b0;                     // 8:8:8(:8), bytes B G R (A)
                    pix_direct <= {pix_word[23:16], pix_word[15:8], pix_word[7:0]};
                end
            end
            // the cursor
            cur_sel <= 2'd0;
            if (de_i && cur_row_valid && cur_fetch == 2'd0 &&
                11'(px) >= cur_x && cx < (cur_big ? 11'd64 : 11'd32)) begin
                cur_sel <= {cur_p1[6'd63 - cx[5:0]], cur_p0[6'd63 - cx[5:0]]};
            end
        end
    end

    assign line = vc;

    logic _unused;
    assign _unused = &{1'b0, ar[5'h10], ar[5'h13], pixmask, pb[127:32], cur_addr1[2:0], cur_addr0[2:0],
                       px[11], pix_word[31:24], misc[5:0], line_base_sel[21:3], cur_row_q[10:1]};

endmodule
