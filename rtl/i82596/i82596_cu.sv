// i82596_cu.sv - the 82596's Command Unit, linear mode: the command
// block list, the eight action commands, and the transmit DMA into the
// transmit FIFO.
//
// Source: 82596DX/SX data sheet 290219-006, "Command Unit" (p. 29),
// "Action Commands" (pp. 35-52); page numbers below are that document's.
//
// A command block (figure 21 and after): the dword at +0 holds the
// status word (even word: C B OK A and the command's own bits) and the
// command word (odd word: EL S I, the command in bits 2:0 of the word,
// NC and SF for a transmit); +4 is the link address; the parameters
// follow. The unit reads the command word and the link, writes B
// ("set when execution begins", p. 36), executes, and writes the status
// with C set and B clear "in one operation". Then: I set raises CX; EL
// ends the list (idle); S or a pending Suspend suspends; otherwise the
// next block is the link. Leaving Active raises CNA (p. 33).
//
// Memory requests go out through `m_*` and complete on the `clk_en`
// on which `m_done` is high, with the read data in `m_rd`.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i82596_cu
(
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,
    input  var logic        le,
    input  var logic        be32,

    // SCB control commands (pulses on clk_en) and state
    input  var logic        c_start,
    input  var logic [31:0] c_addr,
    input  var logic        c_resume,
    input  var logic        c_suspend,
    input  var logic        c_abort,
    output var logic [2:0]  cus,
    output var logic        ev_cx,
    output var logic        ev_cna,

    // configuration
    input  var logic [2:0]  addr_len,
    input  var logic        no_src_ins,
    input  var logic        nocrc_ins,
    input  var logic [3:0]  fifo_lim,
    input  var logic [47:0] ia_now,
    output var logic        cfg_we,        // one clk_en: cfg[cfg_idx] <= cfg_val
    output var logic [3:0]  cfg_idx,
    output var logic [7:0]  cfg_val,
    output var logic        ia_we,         // one clk_en: IA byte ia_idx <= cfg_val
    output var logic [2:0]  ia_idx,
    output var logic        hash_clr,      // one clk_en
    output var logic        hash_set,      // one clk_en: set bit hash_bit
    output var logic [5:0]  hash_bit,

    // dump, done by the control unit
    output var logic        dump_req,
    output var logic [31:0] dump_addr,
    input  var logic        dump_done,

    // memory
    output var logic        m_req,
    output var logic        m_we,
    output var logic [31:0] m_addr,
    output var logic [3:0]  m_be,
    output var logic [31:0] m_wd,
    input  var logic        m_done,
    input  var logic [31:0] m_rd,

    // the transmitter
    output var logic        tx_go,         // one clock
    output var logic        tx_nocrc,
    output var logic        tx_abort,      // one clock
    output var logic        tx_tdr,
    input  var logic [15:0] tx_tdr_res,
    output var logic        tx_ready,
    input  var logic        tx_restart,
    input  var logic        tx_done,
    input  var logic        tx_ok,
    input  var logic [11:0] tx_st,
    output var logic        tf_push,
    output var logic        tf_flush,
    output var logic [8:0]  tf_din,
    input  var logic [6:0]  tf_count,
    output var logic [15:0] last_tx_status
);
    typedef enum logic [5:0] {
        S_IDLE, S_SUSP,
        S_F0, S_F1, S_BUSY, S_EXEC,
        S_IA, S_CF0, S_CF, S_MC0, S_MC, S_MCH,
        S_T0, S_T1, S_TS, S_TD0, S_TD1, S_TD2, S_TB, S_TBB, S_TEND, S_TWAIT,
        S_TDR, S_TDR1, S_TDR2, S_DUMP0, S_DUMP1,
        S_RB, S_ST, S_NEXT
    } st_t;

    st_t         s, ret;
    logic [31:0] cb, link, nextcb;
    logic [15:0] cmdw;
    logic        p_start, p_susp, p_abort;
    logic [31:0] p_addr;
    logic [15:0] stw;              // status word to write
    logic [31:0] cache_a;          // dword address of the cached read
    logic [31:0] cache_d;
    logic        cache_v;
    logic [31:0] rb_addr;
    logic [7:0]  rb;
    logic [13:0] cnt, i;
    logic [2:0]  j;
    logic [31:0] crcr;
    // transmit stream
    logic [31:0] tbd, tbuf, tnext;
    logic [13:0] tcnt, tsize;
    logic        teof, tbd_eof, tflex;
    logic [7:0]  held;
    logic        held_v;
    logic [13:0] nout;
    logic        ins_done;
    logic [2:0]  insk;
    logic        tfin, tfin_ok, restart_p;
    logic [11:0] tfin_st;

    wire [2:0]  alen   = (addr_len > 3'd6) ? 3'd6 : addr_len;
    wire [2:0]  cmd    = cmdw[2:0];
    wire        cmd_el = cmdw[15];
    wire        cmd_s  = cmdw[14];
    wire        cmd_i  = cmdw[13];

    // a byte read: cache hit when the dword is the one last read
    wire        rb_hit = cache_v && (cache_a[31:2] == rb_addr[31:2]);

    // the read data's views (yosys cannot select bits of a function call)
    wire [15:0] rd_w0    = i82596_pkg::get_word(le, m_rd, 1'b0);
    wire [31:0] crc_next = i82596_pkg::crc_byte(crcr, rb);

    // ---- the transmit FIFO side: one byte held back so the last can be
    // marked when the stream ends ----------------------------------------
    wire [6:0] tx_thr = {1'b0, fifo_lim, 2'b00};
    wire       tf_room = (tf_count < 7'd63);

    always_ff @(posedge clk) begin
        ev_cx <= 1'b0; ev_cna <= 1'b0;
        tx_go <= 1'b0; tx_abort <= 1'b0;
        cfg_we <= 1'b0; ia_we <= 1'b0; hash_clr <= 1'b0; hash_set <= 1'b0;
        tf_push <= 1'b0; tf_flush <= 1'b0;
        if (rst) begin
            s <= S_IDLE; cus <= i82596_pkg::CUS_IDLE;
            m_req <= 1'b0; m_we <= 1'b0;
            p_start <= 1'b0; p_susp <= 1'b0; p_abort <= 1'b0;
            cache_v <= 1'b0;
            dump_req <= 1'b0;
            tx_ready <= 1'b0;
            tfin <= 1'b0; restart_p <= 1'b0; tx_tdr <= 1'b0;
            last_tx_status <= 16'h0000;
            held_v <= 1'b0;
        end else begin
            if (tx_done) begin
                tfin <= 1'b1; tfin_ok <= tx_ok; tfin_st <= tx_st;
                tx_ready <= 1'b0;
            end
            if (tx_restart) restart_p <= 1'b1;
            if (clk_en) begin
                // control commands, taken whatever the state
                if (c_start) begin
                    if (cus == i82596_pkg::CUS_ACTIVE) begin
                        p_start <= 1'b1; p_addr <= c_addr;
                    end else begin
                        cb <= c_addr; cus <= i82596_pkg::CUS_ACTIVE; s <= S_F0;
                        p_susp <= 1'b0;
                    end
                end
                if (c_resume && cus == i82596_pkg::CUS_SUSP) begin
                    cb <= nextcb; cus <= i82596_pkg::CUS_ACTIVE; s <= S_F0;
                end
                if (c_suspend && cus == i82596_pkg::CUS_ACTIVE)
                    p_susp <= 1'b1;
                if (c_abort) begin
                    if (cus == i82596_pkg::CUS_ACTIVE) begin
                        p_abort <= 1'b1;
                        tx_abort <= 1'b1;
                    end else if (cus == i82596_pkg::CUS_SUSP) begin
                        cus <= i82596_pkg::CUS_IDLE; s <= S_IDLE;
                    end
                end

                case (s)
                S_IDLE, S_SUSP: ;

                // ---- fetch the block --------------------------------
                S_F0: begin
                    if (p_abort) begin
                        // aborted between commands: nothing to mark
                        p_abort <= 1'b0; cus <= i82596_pkg::CUS_IDLE; ev_cna <= 1'b1; s <= S_IDLE;
                    end else if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= {cb[31:2], 2'b00};
                        m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        // the command word is the odd word of the dword at +0
                        cmdw <= i82596_pkg::get_word(le, m_rd, ~cb[1]);
                        s <= S_F1;
                    end
                end
                S_F1: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_addr <= cb + 32'd4;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        link <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_BUSY;
                    end
                end
                S_BUSY: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b1; m_addr <= {cb[31:2], 2'b00};
                        m_be <= i82596_pkg::be_word(le, cb[1]); m_wd <= {16'h4000, 16'h4000};
                    end else if (m_done) begin
                        m_req <= 1'b0; m_we <= 1'b0;
                        cache_v <= 1'b0;
                        s <= S_EXEC;
                    end
                end
                S_EXEC: begin
                    case (cmd)
                    3'd0: begin stw <= 16'h2000; s <= S_ST; end           // NOP: OK
                    3'd1: begin i <= 14'd0; s <= S_IA; end                 // IA setup
                    3'd2: begin                                             // Configure
                        rb_addr <= cb + 32'd8; ret <= S_CF0; s <= S_RB;
                    end
                    3'd3: begin                                             // MC setup
                        s <= S_MC0;
                    end
                    3'd4: begin                                             // Transmit
                        s <= S_T0;
                        tx_go <= 1'b1; tx_tdr <= 1'b0;
                        tx_nocrc <= nocrc_ins || cmdw[4];
                        tflex <= cmdw[3];
                        tfin <= 1'b0; restart_p <= 1'b0;
                        tx_ready <= 1'b0;
                        tf_flush <= 1'b1;
                    end
                    3'd5: begin                                             // TDR
                        s <= S_TDR;
                        tx_go <= 1'b1; tx_tdr <= 1'b1; tx_nocrc <= 1'b0;
                        tfin <= 1'b0; restart_p <= 1'b0;
                        tx_ready <= 1'b0; tf_flush <= 1'b1;
                        i <= 14'd0;
                    end
                    3'd6: s <= S_DUMP0;                                     // Dump
                    default: begin stw <= 16'h2000; s <= S_ST; end         // Diagnose: OK, F clear
                    endcase
                end

                // ---- read one byte at rb_addr, return to `ret` ------------
                S_RB: begin
                    if (rb_hit) begin
                        rb <= i82596_pkg::get_byte(le, cache_d, rb_addr[1:0]);
                        s <= ret;
                    end else if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= {rb_addr[31:2], 2'b00};
                        m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        cache_v <= 1'b1; cache_a <= {rb_addr[31:2], 2'b00}; cache_d <= m_rd;
                        rb <= i82596_pkg::get_byte(le, m_rd, rb_addr[1:0]);
                        s <= ret;
                    end
                end

                // ---- Individual Address Setup (p. 36) -------------------
                S_IA: begin
                    if (i != 14'd0) begin
                        ia_we <= 1'b1; ia_idx <= 3'(i - 14'd1); cfg_val <= rb;
                    end
                    if (i == {11'd0, alen}) begin
                        stw <= 16'h2000; s <= S_ST;
                    end else begin
                        rb_addr <= cb + 32'd8 + {18'd0, i};
                        i <= i + 14'd1;
                        ret <= S_IA; s <= S_RB;
                    end
                end

                // ---- Configure (pp. 37-42) ------------------------------
                S_CF0: begin
                    // byte count, clamped to 4..14 (the 82586's rule, p. 37)
                    cnt <= (rb[3:0] < 4'd4) ? 14'd4 : (rb[3:0] > 4'd14) ? 14'd14 : {10'd0, rb[3:0]};
                    cfg_we <= 1'b1; cfg_idx <= 4'd0; cfg_val <= rb;
                    i <= 14'd1;
                    rb_addr <= cb + 32'd9; ret <= S_CF; s <= S_RB;
                end
                S_CF: begin
                    cfg_we <= 1'b1; cfg_idx <= i[3:0]; cfg_val <= rb;
                    if (i + 14'd1 == cnt) begin
                        stw <= 16'h2000; s <= S_ST;
                    end else begin
                        i <= i + 14'd1;
                        rb_addr <= cb + 32'd9 + {18'd0, i};
                        ret <= S_CF; s <= S_RB;
                    end
                end

                // ---- Multicast Setup (p. 43) ----------------------------
                S_MC0: begin
                    // MC COUNT: bits 13:0 of the even word at +8
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= cb + 32'd8; m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        cnt <= rd_w0[13:0];
                        hash_clr <= 1'b1;
                        i <= 14'd0; j <= 3'd0;
                        crcr <= 32'hffffffff;
                        s <= S_MC;
                    end
                end
                S_MC: begin
                    // the next address only if a whole one is left
                    if (alen == 3'd0 || (j == 3'd0 && i + {11'd0, alen} > cnt)) begin
                        stw <= 16'h2000; s <= S_ST;
                    end else begin
                        rb_addr <= cb + 32'd10 + {18'd0, i};
                        ret <= S_MCH; s <= S_RB;
                    end
                end
                S_MCH: begin
                    crcr <= i82596_pkg::crc_byte(crcr, rb);
                    i <= i + 14'd1;
                    if (j + 3'd1 == alen) begin
                        hash_set <= 1'b1; hash_bit <= i82596_pkg::hash_index(crc_next[29:24]);
                        crcr <= 32'hffffffff;
                        j <= 3'd0;
                    end else begin
                        j <= j + 3'd1;
                    end
                    s <= S_MC;
                end

                // ---- Transmit (pp. 44-47) -------------------------------
                // The frame's bytes are a stream: TCB COUNT bytes from +16,
                // then, in the flexible structure, each TBD's buffer until
                // one has EOF. With source insertion (byte 3 bit 3 clear) the
                // configured address goes in after the first ADDR LEN bytes.
                S_T0: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= cb + 32'd8; m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        tbd <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_T1;
                    end
                end
                S_T1: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_addr <= cb + 32'd12;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        tcnt <= rd_w0[13:0];
                        teof <= rd_w0[15];
                        i <= 14'd0; nout <= 14'd0;
                        ins_done <= no_src_ins; insk <= 3'd0;
                        held_v <= 1'b0;
                        s <= S_TS;
                    end
                end
                S_TS: begin
                    // one stream byte per visit: insertion, TCB, or on to TBDs
                    if (restart_p || tfin) begin
                        s <= S_TEND;
                    end else if (!tf_room) begin
                        ;
                    end else if (!ins_done && nout == {11'd0, alen}) begin
                        if (insk == alen) begin
                            ins_done <= 1'b1;
                        end else begin
                            insk <= insk + 3'd1;
                            if (held_v) begin tf_push <= 1'b1; tf_din <= {1'b0, held}; end
                            held <= ia_now[8*insk +: 8]; held_v <= 1'b1;
                        end
                    end else if (i < tcnt) begin
                        rb_addr <= cb + 32'd16 + {18'd0, i};
                        i <= i + 14'd1;
                        ret <= S_TB; s <= S_RB;
                    end else if (tflex && !teof && tbd != 32'hffffffff) begin
                        s <= S_TD0;
                    end else begin
                        s <= S_TEND;
                    end
                end
                S_TB: begin
                    // a byte from memory joins the stream
                    if (held_v) begin tf_push <= 1'b1; tf_din <= {1'b0, held}; end
                    held <= rb; held_v <= 1'b1;
                    nout <= nout + 14'd1;
                    s <= S_TS;
                end
                S_TD0: begin
                    if (restart_p || tfin) begin
                        s <= S_TEND;
                    end else if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= tbd; m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        tsize <= rd_w0[13:0];
                        tbd_eof <= rd_w0[15];
                        s <= S_TD1;
                    end
                end
                S_TD1: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_addr <= tbd + 32'd4;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        tnext <= i82596_pkg::get_ptr(le, be32, m_rd);
                        s <= S_TD2;
                    end
                end
                S_TD2: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_addr <= tbd + 32'd8;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        tbuf <= i82596_pkg::get_ptr(le, be32, m_rd);
                        i <= 14'd0;
                        s <= S_TWAIT;
                    end
                end
                S_TWAIT: begin
                    // the buffer's bytes, one per visit
                    if (restart_p || tfin) begin
                        s <= S_TEND;
                    end else if (!tf_room) begin
                        ;
                    end else if (!ins_done && nout == {11'd0, alen}) begin
                        if (insk == alen) begin
                            ins_done <= 1'b1;
                        end else begin
                            insk <= insk + 3'd1;
                            if (held_v) begin tf_push <= 1'b1; tf_din <= {1'b0, held}; end
                            held <= ia_now[8*insk +: 8]; held_v <= 1'b1;
                        end
                    end else if (i < tsize) begin
                        rb_addr <= tbuf + {18'd0, i};
                        i <= i + 14'd1;
                        ret <= S_TBB; s <= S_RB;
                    end else if (tbd_eof) begin
                        s <= S_TEND;
                    end else begin
                        tbd <= tnext;
                        s <= S_TD0;
                    end
                end
                S_TBB: begin
                    if (held_v) begin tf_push <= 1'b1; tf_din <= {1'b0, held}; end
                    held <= rb; held_v <= 1'b1;
                    nout <= nout + 14'd1;
                    s <= S_TWAIT;
                end
                S_TEND: begin
                    if (restart_p) begin
                        // a collision: the transmitter flushed the FIFO;
                        // fetch the frame again from its start
                        restart_p <= 1'b0;
                        tx_ready <= 1'b0;
                        cache_v <= 1'b0;
                        tf_flush <= 1'b1;   // bytes pushed after the transmitter's flush
                        s <= S_T0;
                    end else if (tfin) begin
                        tfin <= 1'b0;
                        stw <= {1'b0, 1'b0, tfin_ok, p_abort, tfin_st};
                        last_tx_status <= {1'b1, 1'b0, tfin_ok, p_abort, tfin_st};
                        s <= S_ST;
                    end else if (held_v) begin
                        // the stream has ended: the held byte is the last
                        if (tf_room) begin
                            tf_push <= 1'b1; tf_din <= {1'b1, held};
                            held_v <= 1'b0;
                            tx_ready <= 1'b1;
                        end
                    end else if (nout == 14'd0 && !tx_ready) begin
                        // nothing to send: the transmitter will underrun
                        tx_ready <= 1'b1;
                    end
                end

                // ---- TDR (pp. 47-48) -------------------------------------
                // The frame: preamble, our address twice, 7Eh, the FCS: 2048 bits
                // the "inverse CRC" (the FCS); the transmitter times the echo.
                S_TDR: begin
                    if (tfin) begin
                        s <= S_TDR1;
                    end else if (i < 14'd244 && tf_room) begin
                        tf_push <= 1'b1;
                        tf_din <= {i == 14'd243,
                                   (i < 14'd12) ? ia_now[8*(i % 14'd6) +: 8] : 8'h7e};
                        i <= i + 14'd1;
                        if (i == 14'd243) tx_ready <= 1'b1;
                    end
                end
                S_TDR1: begin
                    tfin <= 1'b0;
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b1; m_addr <= {cb[31:2] + 30'd2, 2'b00};
                        m_be <= i82596_pkg::be_word(le, 1'b0); m_wd <= {2{tx_tdr_res}};
                    end else if (m_done) begin
                        m_req <= 1'b0; m_we <= 1'b0;
                        stw <= 16'h2000; s <= S_ST;
                    end
                end

                // ---- Dump (pp. 49-51) -----------------------------------
                S_DUMP0: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b0; m_addr <= cb + 32'd8; m_be <= 4'hf;
                    end else if (m_done) begin
                        m_req <= 1'b0;
                        dump_addr <= i82596_pkg::get_ptr(le, be32, m_rd);
                        dump_req <= 1'b1;
                        s <= S_DUMP1;
                    end
                end
                S_DUMP1: begin
                    if (dump_done) begin
                        dump_req <= 1'b0;
                        stw <= 16'h2000; s <= S_ST;
                    end
                end

                // ---- status, then the next block ------------------------
                S_ST: begin
                    if (!m_req) begin
                        m_req <= 1'b1; m_we <= 1'b1; m_addr <= {cb[31:2], 2'b00};
                        m_be <= i82596_pkg::be_word(le, cb[1]);
                        // C set, B clear; A if a CU Abort reached this command
                        m_wd <= {2{1'b1, 1'b0, stw[13] & ~p_abort, p_abort, stw[11:0]}};
                    end else if (m_done) begin
                        m_req <= 1'b0; m_we <= 1'b0;
                        if (cmd_i) ev_cx <= 1'b1;
                        s <= S_NEXT;
                    end
                end
                S_NEXT: begin
                    cache_v <= 1'b0;
                    if (p_abort) begin
                        p_abort <= 1'b0; p_start <= 1'b0; p_susp <= 1'b0;
                        cus <= i82596_pkg::CUS_IDLE; ev_cna <= 1'b1; s <= S_IDLE;
                    end else if (p_start) begin
                        p_start <= 1'b0; p_susp <= 1'b0;
                        cb <= p_addr; s <= S_F0;
                    end else if (cmd_el) begin
                        p_susp <= 1'b0;
                        cus <= i82596_pkg::CUS_IDLE; ev_cna <= 1'b1; s <= S_IDLE;
                    end else if (cmd_s || p_susp) begin
                        p_susp <= 1'b0;
                        nextcb <= link;
                        cus <= i82596_pkg::CUS_SUSP; ev_cna <= 1'b1; s <= S_SUSP;
                    end else begin
                        cb <= link; s <= S_F0;
                    end
                end
                default: s <= S_IDLE;
                endcase

                // transmit FIFO threshold (Configure byte 1, p. 38, table 4)
                if ((s == S_TS || s == S_TWAIT || s == S_TDR || s == S_TB || s == S_TBB || s == S_RB ||
                     s == S_TD0 || s == S_TD1 || s == S_TD2) && tf_count >= tx_thr)
                    tx_ready <= 1'b1;
            end
        end
    end

    wire unused = &{1'b0, rd_w0[14], crc_next[31:30], crc_next[23:0], cmdw[12:5], stw[15:14], stw[12], cache_a[1:0]};

endmodule

`default_nettype wire
