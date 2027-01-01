// wd33c93.sv - Western Digital WD33C93A / WD33C93B SCSI Bus Interface
// Controller (SBIC), initiator role.
//
// Sources: the WD33C93A data sheet (Western Digital, 12-12-90 text,
// 1991 print) and the WD33C93B chapter of WD's 1992 data book; the
// application notes of November 1990 (E062-B, E018-A). doc/wd33c93.md
// has every register, command and status code with its page, and the
// lists of gaps and of what is modelled without a document.
//
// One clock. The chip's CLK pin is the clock enable `clk_en`. The chip
// runs on an internal cycle Tcyc = Ticlk * DIVISOR / 2 (p.38), DIVISOR
// being 2, 3 or 4 from the Own ID register's FS bits at the last Reset
// command (2 after MR, p.24); `cyc` is that cycle, made from CLK by a
// phase accumulator, and every SCSI timing the data sheet gives in Tcyc
// or in microseconds counts it. The selection time-out counts CLKs, as
// its formula does (p.13: 80 000 CLKs per unit).
//
// Host port: one register access on a clock with `cs` high (any clock),
// as the bus layer (wd33c93_bus.sv) presents a /CS cycle. `a0` is the A0
// pin: 0 is the Address register (write) or Auxiliary Status (read), 1
// the register the Address register points at (p.10, indirect
// addressing). With MUXBUS = 1 the board uses ALE instead (direct
// addressing): `ale` loads the Address register from `din`, A0 is
// ignored and Auxiliary Status is register 1F (p.8 note 4, p.10).
//
// DMA port: the chip's own DRQ and /DACK (p.5, p.12). `drq` is DRQ
// asserted (the pad drives /DRQ low, open drain); a `dack` clock is one
// /DACK cycle with /RE (dack_rw = 1, out of the chip) or /WE. Single-
// byte DMA mode drops DRQ after every byte until the next CLK; burst
// mode keeps it while there is data or room (p.12). A machine's DMA
// controller is the machine's business, not this file's.
//
// SCSI pins: `*_n` inputs are line levels (0 = asserted); `*_pull`
// outputs are 1 when the chip asserts the line (the pads are open drain,
// p.6). The chip has no RST pin (p.4; the MVME147 manual p.5-9 says the
// board senses and drives RST itself).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module wd33c93 #(
    // 1: a WD33C93B (B chapter p.2): the Queue Tag register at 1A, FFE
    // in Auxiliary Status, the DF bit in Destination ID, and the
    // microcode revision put in CDB1 by a Reset with RAF set.
    parameter bit         WD33C93B  = 1'b0,
    // 1: a multiplexed address/data bus with ALE (direct addressing).
    parameter bit         MUXBUS    = 1'b0,
    // what a WD33C93B's Reset with RAF puts in CDB1 (no document gives
    // the value: doc, unverified facts)
    parameter int unsigned MICROCODE = 0,
    // the service request behind a Select without ATN (MVME147) comes
    // SR_DLY Tcyc after the later of two things: the target's REQ for the
    // command phase, and the host reading the Select's status (the chip
    // does not look at the bus while its interrupt is up). No document
    // and no measurement give the number: doc "Unverified facts". The
    // default is what the old U-Boot SPL hangs on in smol68k's MVME147
    // (about 50 us at Tcyc 100 ns); a board's own speed is not known.
    parameter int unsigned SR_DLY    = 500
) (
    input  var logic       clk,
    input  var logic       rst,
    input  var logic       clk_en,      // CLK
    input  var logic       mr,          // /MR asserted

    // host port
    input  var logic       cs,
    input  var logic       rw,          // 1 = read
    input  var logic       a0,
    input  var logic [7:0] din,
    input  var logic       dp_in,       // DP with din (44-pin package only)
    output var logic [7:0] dout,
    output var logic       dout_oe,
    output var logic       dp_out,      // odd parity of what the chip drives
    input  var logic       ale,         // MUXBUS: load the Address register

    // DMA port
    output var logic       drq,
    input  var logic       dack,
    input  var logic       dack_rw,
    input  var logic [7:0] dack_din,
    output var logic [7:0] dack_dout,

    output var logic       irq,         // INTRQ (active high, p.4)

    // SCSI bus
    input  var logic [7:0] db_n,
    input  var logic       dbp_n,
    input  var logic       bsy_n,
    input  var logic       sel_n,
    input  var logic       atn_n,
    input  var logic       req_n,
    input  var logic       ack_n,
    input  var logic       cd_n,
    input  var logic       io_n,
    input  var logic       msg_n,
    output var logic [7:0] db_pull,
    output var logic       dbp_pull,
    output var logic       bsy_pull,
    output var logic       sel_pull,
    output var logic       atn_pull,
    output var logic       req_pull,    // target role only: never driven
    output var logic       ack_pull,
    output var logic       cd_pull,     // target role only: never driven
    output var logic       io_pull,     // target role only: never driven
    output var logic       msg_pull     // target role only: never driven
);

    // ---- SCSI inputs, asserted = 1 ---------------------------------------

    localparam int NIN = 17;
    wire  [NIN-1:0] pin_raw = ~{dbp_n, db_n, bsy_n, sel_n, atn_n, req_n,
                                ack_n, cd_n, io_n, msg_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(clk_en), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire       s_dbp = pin[16];
    wire [7:0] s_db  = pin[15:8];
    wire       s_bsy = pin[7];
    wire       s_sel = pin[6];
    wire       s_req = pin[4];
    wire       s_io  = pin[1];
    wire [2:0] ph    = {pin[0], pin[2], pin[1]};     // MSG, C/D, I/O
    // ATN and ACK are inputs in the target role only (a gap)
    wire       unused_in = pin[5] ^ pin[3];

    localparam logic [2:0] PH_DOUT = 3'd0, PH_DIN = 3'd1, PH_CMD = 3'd2,
                           PH_STAT = 3'd3, PH_MOUT = 3'd6, PH_MIN = 3'd7;

    // ---- timings in internal cycles (pp.48-61) ----------------------------
    // Tcyc is 100..125 ns for a CLK in the range its divisor is for.
    localparam logic [15:0] T_BF_DET  = 16'd4;    // bus free: BSY, SEL false 400 ns
    localparam logic [15:0] T_ARB_GO  = 16'd8;    // bus free to BSY out: 12..16 Tcyc (with T_BF_DET)
    localparam logic [15:0] T_ARB     = 16'd22;   // BSY out to SEL out: 2.2 us
    localparam logic [15:0] T_SEL_ID  = 16'd12;   // SEL out to IDs out: 1.2 us
    localparam logic [15:0] T_BLANK   = 16'd4;    // BSY out high to BSY in valid: 400 ns
    localparam logic [15:0] T_SEL_AB  = 16'd2000; // data bus cleared to SEL out high: 200 us
    localparam logic [15:0] T_RSL     = 16'd4;    // reselection: SEL, ID, I/O to BSY out (0.4..200 us)
    localparam logic [15:0] T_RESET   = 16'd8;    // Reset command (no document: unverified)
    localparam logic [2:0]  T_CIP     = 3'd4;     // command decode (no document: unverified)
    // a message in pauses with its interrupt held back this long after the
    // byte is in Data, or until the host has read it (no document: unverified;
    // 147-Bug polls DBR and takes INT in the same poll for an error)
    localparam logic [5:0]  T_MI_INT  = 6'd40;

    // ---- state ----------------------------------------------------------

    typedef enum logic [4:0] {
        S_IDLE, S_RST, S_BFREE, S_ARB, S_SELA, S_SELB, S_SELW, S_SELAB,
        S_SELGOT, S_RSL, S_RSLW, S_WREQ, S_TX, S_TXA, S_RXA, S_RXD,
        S_DRAIN, S_WBF, S_WRSL
    } st_t;
    typedef enum logic [2:0] {
        C_NONE, C_SEL, C_SAT, C_TI, C_RSL, C_ABT
    } ctx_t;
    typedef enum logic [2:0] {
        K_DATA, K_STAT, K_MSG, K_CC, K_IDENT, K_RIDENT, K_AIDENT
    } rxk_t;

    // registers the host sees
    logic [7:0]  addr, own_id, ctrl, tmo, tlun, cp, sync_r, dest, status, cmd_r,
                 qtag;
    logic [7:0]  cdb [12];
    logic [23:0] tc;
    logic [3:0]  src;                 // SIV, SI2..SI0
    logic [2:0]  src_hi;              // ER, ES, DSP
    logic        int_r, lci, pe, busy_l2, cip;

    // configuration latched by the Reset command (p.10, p.22)
    logic [2:0]  my_id, div;
    logic        adv, ehp, raf;

    // sequencer
    st_t         st;
    ctx_t        ctx;
    rxk_t        rxk;
    logic        conn;                // connected as an initiator
    logic [2:0]  cip_cnt;
    logic        cmd_go;
    logic [15:0] tmr;
    logic [24:0] tmo_cnt;
    logic [2:0]  acc;
    logic [2:0]  bf_cnt;
    logic        o_bsy, o_sel, o_atn, o_ack, o_den;
    logic [7:0]  o_db;
    logic [7:0]  pend;
    logic        pend_v, mr_done;
    logic [7:0]  fifo [12];
    logic [3:0]  fhead, ftail, fcnt;
    logic [7:0]  dreg;
    logic        xact, xin;           // a transfer through the FIFO, its direction
    logic [2:0]  xph;
    logic        ti_go, xdone, cnt_dis, one_left;
    logic        ab, sel_ab, sel_atn, sat_atn, req_rep, rx_hold, rx_perr, hhp_err;
    logic        drq_gap;
    logic        sr_arm;              // Select without ATN done, its service request not yet raised
    localparam int SRW = 16;          // fixed, so that a checkpoint outlives a change of SR_DLY
    logic [SRW-1:0] sr_tmr;           // Tcyc left to the service request
    logic        rsl_sat;             // the reselection came during a SAT's wait
    logic [7:0]  rx_b, fin_code;
    logic        mi_wait;             // the interrupt of a paused message in is held back
    logic [5:0]  mi_cnt;
    logic        mi_late;             // that interrupt came while a command was being decoded

    // ---- derived --------------------------------------------------------

    wire [2:0] dm       = ctrl[7:5];
    wire       hsp      = ctrl[0];
    wire       idi      = ctrl[2];
    wire       edi      = ctrl[3];
    wire       hhp      = ctrl[4];
    wire       er       = src_hi[2];
    wire       dsp      = src_hi[0];
    wire       df       = WD33C93B && dest[5];
    wire       dpd      = dest[6];
    // single-byte DMA (DM 100) and burst (DM 001); the others are polled
    // I/O, WD bus mode (010) included (a gap)
    wire       dma_mode = (dm == 3'b100) || (dm == 3'b001);
    wire       burst    = (dm == 3'b001);
    wire       data_ph  = (xph == PH_DOUT) || (xph == PH_DIN);
    wire       use_dma  = xact && dma_mode && data_ph;
    wire [23:0] remain  = cnt_dis ? {23'd0, one_left} : tc;
    wire [3:0] room     = 4'd12 - fcnt;
    // out: room for a byte the transfer still needs (a message out is
    // asked for one byte at a time, B chapter p.20). A byte taken from
    // the FIFO for the bus is counted off TC one cycle later, in S_TX;
    // until then it is owed as well, or DRQ asks for one byte too many
    // and the last one is left in the FIFO after the transfer -- where a
    // polled read of the next phase (DBR with the FIFO not empty) took it
    // for the status byte, and the real one waited for ever (found with
    // Kickstart's scsi.device on smol68k's A3000: every write hung).
    wire       owed     = (st == S_TX);
    wire       want_out = xact && !xin && !xdone && room != 4'd0 &&
                          ({20'd0, fcnt} + 24'(owed) < remain) &&
                          !(xph == PH_MOUT && fcnt != 4'd0);
    wire       have_in  = xact && xin && fcnt != 4'd0;
    wire       cyc      = clk_en && ({1'b0, acc} + 4'd2 >= {1'b0, div});
    wire       bus_free = bf_cnt >= 3'(T_BF_DET);
    wire [7:0] own_bit  = 8'd1 << my_id;
    wire       par_ok   = ^{s_db, s_dbp};          // odd parity
    wire [3:0] nbits    = 4'(s_db[0]) + 4'(s_db[1]) + 4'(s_db[2]) + 4'(s_db[3]) +
                          4'(s_db[4]) + 4'(s_db[5]) + 4'(s_db[6]) + 4'(s_db[7]);
    // reselection of this chip (p.54): SEL and I/O true, BSY false, our ID
    // and at most one other on the bus, parity good unless DSP
    wire       resel    = s_sel && !s_bsy && s_io && (s_db & own_bit) != 8'h00 &&
                          nbits <= 4'd2 && (dsp || par_ok);
    wire [7:0] other    = s_db & ~own_bit;
    wire [4:0] cdb_len  = (cdb[0][7:5] == 3'd0) ? 5'd6 :
                          (cdb[0][7:5] == 3'd1) ? 5'd10 :
                          (cdb[0][7:5] == 3'd5) ? 5'd12 :
                          !adv ? 5'd6 :                        // p.24 7.3.2
                          (own_id[3:0] > 4'd12) ? 5'd12 : {1'b0, own_id[3:0]};

    function automatic logic [2:0] low_bit(input logic [7:0] b);
        low_bit = 3'd0;
        for (int i = 7; i >= 0; i--)
            if (b[i]) low_bit = 3'(i);
    endfunction

    // ---- reads ----------------------------------------------------------

    wire       dbr      = use_dma ? 1'b0 :
                          xact ? (xin ? have_in : want_out) : (fcnt != 4'd0);
    wire       ffe      = WD33C93B && xact && (xin ? fcnt == 4'd12 : fcnt == 4'd0);
    wire [7:0] aux      = {int_r, lci, busy_l2, cip || st == S_RST, 1'b0, ffe, pe, dbr};
    wire [7:0] ra       = (MUXBUS || a0) ? addr : 8'h1F;
    wire [7:0] fifo_out = (fcnt != 4'd0) ? fifo[fhead] : dreg;

    always_comb begin
        unique casez (ra)
            8'h00: dout = own_id;
            8'h01: dout = ctrl;
            8'h02: dout = tmo;
            8'h03, 8'h04, 8'h05, 8'h06, 8'h07, 8'h08,
            8'h09, 8'h0A, 8'h0B, 8'h0C, 8'h0D, 8'h0E:
                   dout = cdb[4'(ra - 8'h03)];
            8'h0F: dout = tlun;
            8'h10: dout = cp;
            8'h11: dout = sync_r;
            8'h12: dout = tc[23:16];
            8'h13: dout = tc[15:8];
            8'h14: dout = tc[7:0];
            8'h15: dout = dest;
            8'h16: dout = {src_hi, 1'b0, src};
            8'h17: dout = status;
            8'h18: dout = cmd_r;
            8'h19: dout = fifo_out;
            8'h1A: dout = WD33C93B ? qtag : 8'hFF;
            8'h1F: dout = aux;
            default: dout = 8'hFF;          // p.8 note 2
        endcase
    end
    assign dout_oe   = cs && rw;
    assign dack_dout = fifo_out;
    assign dp_out    = ~^(dout_oe ? dout : dack_dout);

    // ---- pins ---------------------------------------------------------------

    assign db_pull  = o_den ? o_db : 8'h00;
    assign dbp_pull = o_den && ~^o_db;
    assign bsy_pull = o_bsy;
    assign sel_pull = o_sel;
    assign atn_pull = o_atn;
    assign ack_pull = o_ack;
    assign req_pull = 1'b0;
    assign cd_pull  = 1'b0;
    assign io_pull  = 1'b0;
    assign msg_pull = 1'b0;
    assign irq      = int_r;
    assign drq      = use_dma && !drq_gap && (xin ? have_in : want_out);

    // ---- everything else ----------------------------------------------------

    always_ff @(posedge clk) begin
        // this clock's FIFO traffic and interrupt, settled at the end
        logic       h_push, h_pop, s_push, s_pop, flush, post_v;
        logic [7:0] h_b, s_b, post_c;
        logic       acc_write, acc_read, start_l2;
        logic [6:0] c;
        h_push = 1'b0; h_pop = 1'b0; s_push = 1'b0; s_pop = 1'b0; flush = 1'b0;
        post_v = 1'b0; h_b = din; s_b = 8'h00; post_c = 8'h00;
        acc_write = cs && !rw;
        acc_read  = cs && rw;
        start_l2  = 1'b0;
        c         = cmd_r[6:0];

        if (rst || mr) begin
            // MR (p.24 6.3.1): Own ID zero, advanced mode off, ES/ER/DSP
            // zero, status zero, FIFO and sequencer cleared, divide by
            // two; registers 01-15, SI/SIV and Command are kept. INT is
            // set when the reset is over. `rst` is power-on: everything.
            own_id <= 8'h00; adv <= 1'b0; ehp <= 1'b0; raf <= 1'b0;
            my_id <= 3'd0; div <= 3'd2;
            src_hi <= 3'd0; status <= 8'h00;
            int_r <= 1'b0; lci <= 1'b0; pe <= 1'b0; busy_l2 <= 1'b0; cip <= 1'b0;
            pend_v <= 1'b0; pend <= 8'h00; mr_done <= 1'b1;
            st <= S_IDLE; ctx <= C_NONE; rxk <= K_DATA; conn <= 1'b0;
            cip_cnt <= 3'd0; cmd_go <= 1'b0; tmr <= 16'd0; tmo_cnt <= 25'd0;
            acc <= 3'd0; bf_cnt <= 3'd0;
            o_bsy <= 1'b0; o_sel <= 1'b0; o_atn <= 1'b0; o_ack <= 1'b0;
            o_den <= 1'b0; o_db <= 8'h00;
            fhead <= 4'd0; ftail <= 4'd0; fcnt <= 4'd0;
            xact <= 1'b0; xin <= 1'b0; xph <= 3'd0; ti_go <= 1'b0; xdone <= 1'b0;
            cnt_dis <= 1'b0; one_left <= 1'b0;
            ab <= 1'b0; sel_ab <= 1'b0; sel_atn <= 1'b0; sat_atn <= 1'b0;
            req_rep <= 1'b0; rx_hold <= 1'b0; rx_perr <= 1'b0; hhp_err <= 1'b0;
            drq_gap <= 1'b0; rsl_sat <= 1'b0; rx_b <= 8'h00; fin_code <= 8'h00;
            mi_wait <= 1'b0; mi_cnt <= 6'd0; mi_late <= 1'b0;
            sr_arm <= 1'b0;
            sr_tmr <= '0;
            if (rst) begin
                addr <= 8'h00; ctrl <= 8'h00; tmo <= 8'h00; tlun <= 8'h00;
                cp <= 8'h00; sync_r <= 8'h00; dest <= 8'h00; cmd_r <= 8'h00;
                qtag <= 8'h00; tc <= 24'd0; src <= 4'd0; dreg <= 8'h00;
                for (int i = 0; i < 12; i++) cdb[i] <= 8'h00;
                for (int i = 0; i < 12; i++) fifo[i] <= 8'h00;
            end
        end else begin
            if (mr_done) begin
                int_r <= 1'b1;
                mr_done <= 1'b0;
            end

            // ==== the internal cycle ======================================
            if (clk_en)
                acc <= ({1'b0, acc} + 4'd2 >= {1'b0, div}) ? 3'(acc + 3'd2 - div)
                                                           : acc + 3'd2;
            if (clk_en)
                drq_gap <= 1'b0;
            if (cyc)
                bf_cnt <= (s_bsy || s_sel) ? 3'd0 :
                          (bf_cnt == 3'd7) ? bf_cnt : bf_cnt + 3'd1;
            if (!s_req)
                req_rep <= 1'b0;

            // ==== the interrupt of a paused message in ====================
            // (p.28: no further REQ is waited for). Given once the host has
            // taken the byte from Data, or a few microseconds after it
            // arrived, whichever is first: INT and DBR in one poll is what
            // 147-Bug takes for an error, and it never reads the message.
            // It also writes Transfer Info again when the first poll shows
            // neither: the interrupt is due, so that write is dropped and
            // not a second transfer that waits for ever.
            if (mi_wait && !post_v) begin
                if (fcnt == 4'd0 || mi_cnt == 6'd0) begin
                    post_v = 1'b1; post_c = 8'h20;
                    mi_wait <= 1'b0;
                    mi_late <= 1'b1;
                end else if (cyc)
                    mi_cnt <= mi_cnt - 6'd1;
            end

            // ==== command decode =========================================
            if (cyc && cip) begin
                if (cip_cnt != 3'd0)
                    cip_cnt <= cip_cnt - 3'd1;
                else begin
                    cip <= 1'b0;
                    cmd_go <= 1'b1;
                end
            end

            if (cmd_go && (mi_wait || mi_late) && c != 7'h00) begin
                // the interrupt is due, or came while this command was
                // being decoded: the command is dropped. LCI stays clear:
                // the host never saw the interrupt (see above).
                cmd_go <= 1'b0;
                mi_late <= 1'b0;
            end else if (cmd_go) begin
                cmd_go <= 1'b0;
                mi_late <= 1'b0;
                mi_wait <= 1'b0;                // Reset ends the wait
                unique case (c)
                // ---- Level I (p.25, p.27) ----
                7'h00: begin                                    // Reset
                    st <= S_RST;
                    tmr <= T_RESET;
                    busy_l2 <= 1'b0;
                    ctx <= C_NONE;
                    conn <= 1'b0;
                    o_bsy <= 1'b0; o_sel <= 1'b0; o_atn <= 1'b0; o_ack <= 1'b0;
                    o_den <= 1'b0;
                    flush = 1'b1;
                    xact <= 1'b0;
                    pend_v <= 1'b0;
                end
                7'h01: begin                                    // Abort
                    if (busy_l2 && (st == S_BFREE || st == S_ARB)) begin
                        // not yet won arbitration: at once (p.27)
                        o_bsy <= 1'b0; o_den <= 1'b0;
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1; post_c = 8'h22;
                    end else if (busy_l2 && (st == S_SELA || st == S_SELB || st == S_SELW)) begin
                        // won: IDs off the bus, SEL held 200 us for a BSY
                        o_bsy <= 1'b0; o_den <= 1'b0;
                        sel_ab <= 1'b1;
                        tmr <= T_SEL_AB;
                        st <= S_SELAB;
                    end else if (busy_l2 && (st == S_SELAB || st == S_SELGOT)) begin
                        sel_ab <= 1'b1;
                    end else if (busy_l2 && st == S_WRSL) begin
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1; post_c = 8'h22;          // unverified
                    end else if (busy_l2 || conn) begin
                        // a transfer, or connected and idle: stop at the
                        // next REQ, the FIFO emptied first (p.27)
                        ab <= 1'b1;
                        if (!busy_l2) begin
                            ctx <= C_ABT;
                            st <= S_WREQ;
                        end
                    end else begin
                        post_v = 1'b1; post_c = 8'h22;          // unverified
                    end
                end
                7'h02: if (conn) o_atn <= 1'b1;                 // Assert ATN
                7'h03: if (conn) o_ack <= 1'b0;                 // Negate ACK
                7'h04: if (conn) begin                          // Disconnect
                    o_bsy <= 1'b0; o_sel <= 1'b0; o_atn <= 1'b0; o_ack <= 1'b0;
                    o_den <= 1'b0;
                    conn <= 1'b0;
                    busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE; xact <= 1'b0;
                    ab <= 1'b0;
                end
                7'h0F: begin                                    // Set IDI
                    ctrl[2] <= 1'b1;
                    // a SAT already waiting for its target: the disconnect
                    // interrupt IDI asks for (p.26 7.4.6; at once: unverified)
                    if (busy_l2 && st == S_WRSL) begin
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1; post_c = 8'h85;
                    end
                end
                // ---- Level II ----
                default:
                    if (busy_l2) begin
                        // a Level II command is running: this one is
                        // dropped, and LCI stays clear -- it is for a
                        // command with an interrupt pending (p.7). 147-Bug
                        // writes Transfer Info again when its first poll
                        // shows neither DBR nor INT, and takes LCI at the
                        // next interrupt for its own command being ignored.
                    end else if (st != S_IDLE)
                        lci <= 1'b1;            // a command and an event at once
                    else
                        start_l2 = 1'b1;
                endcase
            end

            if (start_l2) begin
                ab <= 1'b0; sel_ab <= 1'b0; xact <= 1'b0; xdone <= 1'b0;
                flush = 1'b1;
                unique case (c)
                7'h06, 7'h07, 7'h08, 7'h09:
                    if (!conn) begin
                        // Select (p.28) and Select-and-Transfer (p.29)
                        busy_l2 <= 1'b1;
                        ctx <= (c[3]) ? C_SAT : C_SEL;
                        sel_atn <= !c[0];
                        sat_atn <= !c[0];
                        if (c[3]) cp <= 8'h00;
                        st <= S_BFREE;
                        tmr <= T_ARB_GO;
                    end else if (c[3]) begin
                        // resume (p.33): where the Command Phase says
                        busy_l2 <= 1'b1;
                        ctx <= C_SAT;
                        sat_atn <= !c[0];
                        st <= S_WREQ;
                        if (cp < 8'h20)
                            cp <= 8'h10;
                        else if (cp < 8'h30)
                            cp <= 8'h20;
                        else if (cp < 8'h41)
                            cp <= 8'h30;
                        if (cp >= 8'h20 && cp < 8'h30) o_ack <= 1'b0;
                        if (cp == 8'h41 || cp == 8'h45 || cp == 8'h50 ||
                            cp >= 8'h60) o_ack <= 1'b0;
                        if (cp == 8'h42) begin
                            o_ack <= 1'b0;
                            st <= S_WBF;
                        end
                        if (cp >= 8'h60) begin
                            cp <= 8'h60;
                            st <= S_WBF;
                        end
                    end else begin
                        post_v = 1'b1; post_c = 8'h40;
                    end
                7'h20:                                          // Transfer Info
                    if (conn) begin
                        busy_l2 <= 1'b1;
                        ctx <= C_TI;
                        ti_go <= 1'b0;
                        cnt_dis <= cmd_r[7] || tc == 24'd0;
                        one_left <= 1'b1;
                        st <= S_WREQ;
                    end else begin
                        post_v = 1'b1; post_c = 8'h40;
                    end
                // target role (05, 0A-0E, 10-17), Translate Address (18),
                // Transfer Pad (21, gone from the A: E062-B item 8) and
                // every unused code: an invalid command interrupt. Every
                // one but 21 and the unused codes is a gap (doc).
                default: begin
                    post_v = 1'b1; post_c = 8'h40;
                end
                endcase
            end

            // the selection time-out counts CLKs; a load in S_SELB below
            // overrides this, so a count left by an answered selection
            // cannot carry into the next one
            if (clk_en && tmo_cnt != 25'd0)
                tmo_cnt <= tmo_cnt - 25'd1;

            // ==== the sequencer: one step per internal cycle =============
            if (cyc && !cmd_go) begin
                unique case (st)
                S_IDLE: begin
                    if (conn) begin
                        if (bus_free) begin
                            // the target let the bus go (p.20 8x: 85)
                            o_atn <= 1'b0; o_ack <= 1'b0; o_den <= 1'b0;
                            conn <= 1'b0;
                            sr_arm <= 1'b0;
                            sr_tmr <= '0;
                            post_v = 1'b1; post_c = 8'h85;
                        end else if (sr_arm) begin
                            // the service request after a Select without
                            // ATN (measured on an MVME147: 88, where the
                            // phase bits would say 8A for COMMAND). It
                            // follows the target's REQ for the command
                            // phase and the host's read of the Select's
                            // status by SR_DLY, so a command written in
                            // between is taken and a command written
                            // after it is ignored (LCI: int_r). A
                            // command taken before it cancels it
                            // (unverified: doc).
                            if (!s_req || int_r || pend_v)
                                sr_tmr <= SRW'(SR_DLY);
                            else if (sr_tmr > SRW'(1))
                                sr_tmr <= sr_tmr - SRW'(1);
                            else begin
                                sr_arm <= 1'b0; sr_tmr <= '0;
                                post_v = 1'b1; post_c = 8'h88;
                                req_rep <= 1'b1;
                            end
                        end else if (s_req && !req_rep && !int_r && !pend_v && !cip) begin
                            post_v = 1'b1; post_c = {5'b10001, ph};
                            req_rep <= 1'b1;
                        end
                    end else if (er && resel && !cip) begin
                        rsl_sat <= 1'b0;
                        tmr <= T_RSL;
                        st <= S_RSL;
                    end
                end

                S_RST:
                    if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        // the Reset command (p.24 6.3.2)
                        div <= (own_id[7:6] == 2'b00) ? 3'd2 :
                               (own_id[7:6] == 2'b01) ? 3'd3 : 3'd4;
                        my_id <= own_id[2:0];
                        adv <= own_id[3];
                        ehp <= own_id[4];
                        raf <= WD33C93B && own_id[5];
                        ctrl <= 8'h00; tmo <= 8'h00; tlun <= 8'h00; cp <= 8'h00;
                        sync_r <= 8'h00; tc <= 24'd0; dest <= 8'h00;
                        src <= 4'd0; src_hi <= 3'd0; cmd_r <= 8'h00;
                        for (int i = 0; i < 12; i++) cdb[i] <= 8'h00;
                        if (WD33C93B && own_id[5])
                            cdb[0] <= 8'(MICROCODE);       // B chapter p.24
                        st <= S_IDLE;
                        int_r <= 1'b1;
                        status <= own_id[3] ? 8'h01 : 8'h00;
                        pend_v <= 1'b0;
                    end

                // ---- arbitration and selection ----
                S_BFREE:
                    if (er && resel) begin
                        // reselected while waiting to arbitrate: the
                        // select is dropped (p.28 7.5.1)
                        busy_l2 <= 1'b0;
                        ctx <= C_NONE;
                        rsl_sat <= 1'b0;
                        tmr <= T_RSL;
                        st <= S_RSL;
                    end else if (!bus_free)
                        tmr <= T_ARB_GO;
                    else if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        o_bsy <= 1'b1;
                        o_db <= own_bit;
                        o_den <= 1'b1;
                        tmr <= T_ARB;
                        st <= S_ARB;
                    end
                S_ARB:
                    if (s_sel || (s_db & ~((own_bit << 1) - 8'd1)) != 8'h00) begin
                        // lost: someone selects, or a higher ID
                        o_bsy <= 1'b0; o_den <= 1'b0;
                        tmr <= T_ARB_GO;
                        st <= S_BFREE;
                    end else if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        o_sel <= 1'b1;
                        tmr <= T_SEL_ID;
                        st <= S_SELA;
                    end
                S_SELA:
                    if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        o_db <= own_bit | (8'd1 << dest[2:0]);
                        o_atn <= sel_atn;
                        st <= S_SELB;
                    end
                S_SELB: begin
                    o_bsy <= 1'b0;
                    tmr <= T_BLANK;
                    tmo_cnt <= 25'(tmo) * 25'd80000;
                    st <= S_SELW;
                end
                S_SELW:
                    if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else if (s_bsy)
                        st <= S_SELGOT;
                    else if (tmo != 8'h00 && tmo_cnt == 25'd0) begin
                        // time-out: data bus cleared, SEL held 200 us (p.60)
                        o_den <= 1'b0;
                        tmr <= T_SEL_AB;
                        st <= S_SELAB;
                    end
                S_SELAB:
                    if (s_bsy && !o_bsy)
                        st <= S_SELGOT;
                    else if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        o_sel <= 1'b0; o_atn <= 1'b0; o_den <= 1'b0; o_bsy <= 1'b0;
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1;
                        post_c = sel_ab ? 8'h22 : 8'h42;
                    end
                S_SELGOT: begin
                    // BSY in to SEL out high: 100 ns (p.49)
                    o_sel <= 1'b0;
                    o_den <= 1'b0;
                    conn <= 1'b1;
                    if (ctx == C_SAT && !sel_ab) begin
                        cp <= 8'h10;
                        st <= S_WREQ;
                    end else begin
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        if (ctx == C_SAT) cp <= 8'h10;
                        else if (!sel_atn) sr_arm <= 1'b1;
                        post_v = 1'b1; post_c = 8'h11;
                    end
                end

                // ---- response to reselection (p.52) ----
                S_RSL:
                    if (!resel)
                        st <= rsl_sat ? S_WRSL : S_IDLE;
                    else if (tmr != 16'd0)
                        tmr <= tmr - 16'd1;
                    else begin
                        o_bsy <= 1'b1;
                        src <= {other != 8'h00, low_bit(other)};
                        st <= S_RSLW;
                    end
                S_RSLW: if (!s_sel) begin
                    o_bsy <= 1'b0;
                    conn <= 1'b1;
                    if (rsl_sat) begin
                        if (src[3] && src[2:0] == dest[2:0]) begin
                            cp <= 8'h44;                // our target (p.29)
                            st <= S_WREQ;
                        end else if (adv) begin
                            ctx <= C_RSL;               // fetch its IDENTIFY
                            st <= S_WREQ;
                        end else begin
                            busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                            post_v = 1'b1; post_c = 8'h46;
                        end
                    end else if (adv) begin
                        ctx <= C_RSL;
                        st <= S_WREQ;
                    end else begin
                        ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1; post_c = 8'h80;
                    end
                end

                // ---- the target is asking ----
                S_WREQ:
                    if (bus_free) begin
                        // unexpected disconnect (p.19 41), or the end of a
                        // transfer the target left with no new phase
                        o_atn <= 1'b0; o_ack <= 1'b0; o_den <= 1'b0;
                        conn <= 1'b0;
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        xact <= 1'b0;
                        if (!xin) flush = 1'b1;
                        post_v = 1'b1;
                        post_c = (ctx == C_TI && xdone) || ctx == C_ABT ? 8'h85 : 8'h41;
                    end else if (s_req && !o_ack) begin
                        if (ab) begin
                            // Abort: the transfer stops (p.27, p.20 2x)
                            if (!xin) flush = 1'b1;
                            fin_code <= {5'b00101, ph};
                            st <= S_DRAIN;
                        end else begin
                            unique case (ctx)
                            C_TI: begin
                                logic [2:0] p;
                                p = ti_go ? xph : ph;
                                if (!ti_go) begin
                                    ti_go <= 1'b1;
                                    xact <= 1'b1;
                                    xin <= ph[0];
                                    xph <= ph;
                                end
                                if (xdone) begin
                                    // done; the next REQ is the interrupt (p.28)
                                    fin_code <= {5'b00011, ph};
                                    st <= S_DRAIN;
                                end else if (ph != p) begin
                                    if (!xin) flush = 1'b1;
                                    fin_code <= {5'b01001, ph};
                                    st <= S_DRAIN;
                                end else if (!ph[0]) begin
                                    if (hhp_err) begin
                                        flush = 1'b1;
                                        fin_code <= o_atn ? 8'h44 : 8'h43;
                                        st <= S_DRAIN;
                                    end else if (fcnt != 4'd0 && ti_go) begin
                                        s_pop = 1'b1;
                                        // ATN goes before the last message byte (p.27)
                                        if (ph == PH_MOUT && remain == 24'd1)
                                            o_atn <= 1'b0;
                                        o_db <= fifo[fhead];
                                        o_den <= 1'b1;
                                        st <= S_TX;
                                    end
                                end else if (ti_go && fcnt != 4'd12) begin
                                    rxk <= K_DATA;
                                    o_ack <= 1'b1;
                                    rx_b <= s_db;
                                    rx_perr <= !par_ok;
                                    st <= S_RXA;
                                end
                            end
                            C_SAT: if (xact && ph != xph) begin
                                // the data phase is over: let the host or
                                // the DMA empty the FIFO, then decide
                                if (!xin)
                                    flush = 1'b1;
                                if (!(xin && fcnt != 4'd0))
                                    xact <= 1'b0;
                            end else begin
                                logic [2:0] want;     // 0 unexpected, 1 identify,
                                // 2 CDB byte, 3 data, 4 status, 5 message,
                                // 6 command complete, 7 reselect identify
                                logic [3:0] n;
                                n = cp[3:0];
                                want = 3'd0;
                                if (cp == 8'h10 && sat_atn)
                                    want = (ph == PH_MOUT) ? 3'd1 : 3'd0;
                                else if (cp == 8'h10 || cp == 8'h20 ||
                                         (cp[7:4] == 4'h3 && {1'b0, n} < cdb_len))
                                    want = (ph == PH_CMD) ? 3'd2 : 3'd0;
                                else if (cp[7:4] == 4'h3 || cp == 8'h41 || cp == 8'h45)
                                    unique case (ph)
                                    PH_DIN, PH_DOUT:
                                        want = (tc == 24'd0 ||
                                                (adv && !df && dpd != ph[0])) ? 3'd0 : 3'd3;
                                    PH_STAT: want = (tc == 24'd0) ? 3'd4 : 3'd0;
                                    PH_MIN:  want = 3'd5;
                                    default: want = 3'd0;
                                    endcase
                                else if (cp == 8'h46 || cp == 8'h47)
                                    want = (ph == PH_STAT) ? 3'd4 :
                                           (ph == PH_MIN) ? 3'd5 : 3'd0;
                                else if (cp == 8'h50)
                                    want = (ph == PH_MIN) ? 3'd6 : 3'd0;
                                else if (cp == 8'h44)
                                    want = (ph == PH_MIN) ? 3'd7 : 3'd0;
                                unique case (want)
                                3'd1: begin
                                    // IDENTIFY: 1 r 0 0 0 LUN, r = ER (p.29)
                                    o_atn <= 1'b0;
                                    o_db <= {1'b1, er, 3'b000, tlun[2:0]};
                                    o_den <= 1'b1;
                                    cp <= 8'h20;
                                    st <= S_TX;
                                end
                                3'd2: begin
                                    logic [3:0] k;
                                    k = (cp[7:4] == 4'h3) ? n : 4'd0;
                                    o_db <= cdb[k];
                                    o_den <= 1'b1;
                                    cp <= {4'h3, k + 4'd1};
                                    st <= S_TX;
                                end
                                3'd3:
                                    if (!xact) begin
                                        xact <= 1'b1;
                                        xin <= ph[0];
                                        xph <= ph;
                                        xdone <= 1'b0;
                                        cnt_dis <= 1'b0;
                                    end else if (!ph[0]) begin
                                        if (hhp_err) begin
                                            flush = 1'b1;
                                            fin_code <= o_atn ? 8'h44 : 8'h43;
                                            st <= S_DRAIN;
                                        end else if (fcnt != 4'd0) begin
                                            s_pop = 1'b1;
                                            o_db <= fifo[fhead];
                                            o_den <= 1'b1;
                                            st <= S_TX;
                                        end
                                    end else if (fcnt != 4'd12) begin
                                        rxk <= K_DATA;
                                        o_ack <= 1'b1;
                                        rx_b <= s_db;
                                        rx_perr <= !par_ok;
                                        st <= S_RXA;
                                    end
                                3'd4: begin
                                    cp <= 8'h47;
                                    rxk <= K_STAT;
                                    o_ack <= 1'b1;
                                    rx_b <= s_db;
                                    rx_perr <= !par_ok;
                                    st <= S_RXA;
                                end
                                3'd5, 3'd6, 3'd7: begin
                                    rxk <= (want == 3'd5) ? K_MSG :
                                           (want == 3'd6) ? K_CC : K_IDENT;
                                    o_ack <= 1'b1;
                                    rx_b <= s_db;
                                    rx_perr <= !par_ok;
                                    st <= S_RXA;
                                end
                                default: begin
                                    // unexpected phase (p.19 4x)
                                    if (xact && !xin) flush = 1'b1;
                                    fin_code <= {5'b01001, ph};
                                    st <= S_DRAIN;
                                end
                                endcase
                            end
                            C_RSL:
                                if (ph == PH_MIN) begin
                                    rxk <= rsl_sat ? K_RIDENT : K_AIDENT;
                                    o_ack <= 1'b1;
                                    rx_b <= s_db;
                                    rx_perr <= !par_ok;
                                    st <= S_RXA;
                                end else begin
                                    fin_code <= {5'b01001, ph};
                                    st <= S_DRAIN;
                                end
                            default: begin              // C_ABT: idle, aborted
                                fin_code <= {5'b00101, ph};
                                st <= S_DRAIN;
                            end
                            endcase
                        end
                    end

                // ---- one byte out: data set up a cycle, ACK, REQ goes ----
                S_TX: begin
                    o_ack <= 1'b1;
                    if (xact && !xin && (ctx == C_TI || ctx == C_SAT)) begin
                        if (cnt_dis) begin
                            one_left <= 1'b0;
                            tc <= 24'd0;
                        end else
                            tc <= tc - 24'd1;
                        if (remain == 24'd1) begin
                            xdone <= 1'b1;
                            if (ctx == C_SAT)
                                cp <= 8'h46;
                        end
                    end
                    st <= S_TXA;
                end
                S_TXA: if (!s_req) begin
                    o_ack <= 1'b0;
                    o_den <= 1'b0;
                    st <= S_WREQ;
                end

                // ---- one byte in: ACK asserted, wait for REQ to go ----
                S_RXA: if (!s_req) begin
                    logic hold;
                    hold = (rxk != K_DATA && rxk != K_STAT) ||
                           (rx_perr && hsp) ||
                           (ctx == C_TI && xph == PH_MIN && remain == 24'd1);
                    if (!hold)
                        o_ack <= 1'b0;
                    rx_hold <= hold;
                    if (rx_perr)
                        pe <= 1'b1;
                    st <= S_RXD;
                end
                S_RXD: begin
                    st <= S_WREQ;
                    if (rxk == K_DATA) begin
                        s_push = 1'b1; s_b = rx_b;
                        if (cnt_dis) begin
                            one_left <= 1'b0;
                            tc <= 24'd0;
                        end else
                            tc <= tc - 24'd1;
                        if (rx_perr && hsp) begin
                            // halt on parity: ACK stays (p.9, p.28)
                            fin_code <= o_atn ? 8'h44 : 8'h43;
                            st <= S_DRAIN;
                        end else if (remain == 24'd1) begin
                            xdone <= 1'b1;
                            if (ctx == C_SAT)
                                cp <= 8'h46;
                            else if (xph == PH_MIN) begin
                                // a message in pauses with ACK held (p.28)
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                xact <= 1'b0;
                                mi_wait <= 1'b1; mi_cnt <= T_MI_INT;
                            end
                        end
                    end else begin
                        dreg <= rx_b;
                        unique case (rxk)
                        K_STAT:
                            if (rx_perr) begin
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                post_v = 1'b1; post_c = 8'h47;
                            end else begin
                                tlun <= rx_b;
                                cp <= 8'h50;
                            end
                        K_MSG:
                            if (!rx_perr && rx_b == 8'h02) begin
                                // SAVE DATA POINTER: pause, ACK held (p.29)
                                cp <= 8'h41;
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                post_v = 1'b1; post_c = 8'h21;
                            end else if (!rx_perr && rx_b == 8'h04) begin
                                // DISCONNECT: ACK goes, wait for bus free
                                cp <= 8'h42;
                                o_ack <= 1'b0;
                                st <= S_WBF;
                            end else begin
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                post_v = 1'b1; post_c = 8'h4F;
                            end
                        K_CC:
                            if (!rx_perr && rx_b == 8'h00) begin
                                cp <= 8'h60;
                                o_ack <= 1'b0;
                                if (edi)
                                    st <= S_WBF;            // p.30 EDI
                                else begin
                                    busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                    post_v = 1'b1; post_c = 8'h16;
                                end
                            end else begin
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                post_v = 1'b1; post_c = 8'h4F;
                            end
                        K_IDENT:
                            if (!rx_perr && rx_b == {5'b10000, tlun[2:0]}) begin
                                cp <= 8'h45;
                                o_ack <= 1'b0;
                            end else begin
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                if (adv) tlun <= rx_b;
                                post_v = 1'b1;
                                post_c = adv ? 8'h27 : 8'h4F;
                            end
                        K_RIDENT: begin
                            // another target during a SAT, advanced (p.18 27)
                            busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                            post_v = 1'b1;
                            if (!rx_perr && rx_b[7]) begin
                                tlun <= rx_b;
                                post_c = 8'h27;
                            end else
                                post_c = 8'h4F;
                        end
                        default: begin                  // K_AIDENT, from idle
                            busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                            post_v = 1'b1;
                            post_c = rx_perr ? 8'h43 : rx_b[7] ? 8'h81 : 8'h4F;
                        end
                        endcase
                    end
                end

                // ---- wait for the host to empty the FIFO, then report ----
                S_DRAIN: if (!(xact && xin && fcnt != 4'd0)) begin
                    busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                    xact <= 1'b0; ab <= 1'b0;
                    post_v = 1'b1; post_c = fin_code;
                    req_rep <= s_req;
                end

                // ---- a SAT waiting for the target to let the bus go ----
                S_WBF:
                    if (bus_free) begin
                        o_atn <= 1'b0; o_ack <= 1'b0; o_den <= 1'b0;
                        conn <= 1'b0;
                        if (cp == 8'h42) begin
                            cp <= 8'h43;
                            if (idi) begin
                                busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                                post_v = 1'b1; post_c = 8'h85;
                            end else
                                st <= S_WRSL;
                        end else begin
                            busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                            post_v = 1'b1; post_c = 8'h16;
                        end
                    end else if (s_req) begin
                        busy_l2 <= 1'b0; ctx <= C_NONE; st <= S_IDLE;
                        post_v = 1'b1;
                        post_c = (cp == 8'h60) ? 8'h16 : {5'b01001, ph};
                        req_rep <= cp != 8'h60;
                    end
                // ---- disconnected inside a SAT, IDI clear: wait to be
                // reselected (p.29); the Set IDI command ends this ----
                S_WRSL:
                    if (er && resel) begin
                        rsl_sat <= 1'b1;
                        tmr <= T_RSL;
                        st <= S_RSL;
                    end
                default: st <= S_IDLE;
                endcase
            end

            // ==== DMA ==================================================
            if (dack && drq && !cs) begin
                drq_gap <= !burst;
                if (dack_rw)
                    h_pop = 1'b1;
                else begin
                    h_push = 1'b1;
                    h_b = dack_din;
                    if (ehp && !(^{dack_din, dp_in})) begin
                        pe <= 1'b1;
                        if (hhp) hhp_err <= 1'b1;
                    end
                end
            end

            // ==== host port ============================================
            if (acc_write && !MUXBUS && !a0)
                addr <= din;
            if (ale && MUXBUS)
                addr <= din;
            if ((acc_write || acc_read) && (MUXBUS || a0)) begin
                // auto-increment, but not at Auxiliary Status, Data or
                // Command (p.10); not with ALE, which loads it every cycle
                if (!MUXBUS && addr != 8'h1F && addr != 8'h19 && addr != 8'h18)
                    addr <= addr + 8'd1;
            end
            if (acc_read && (MUXBUS || a0)) begin
                if (addr == 8'h17 && int_r) begin
                    int_r <= 1'b0;              // reading status clears INTRQ
                end
                if (addr == 8'h19 && fcnt != 4'd0 && !(xact && !xin))
                    h_pop = 1'b1;
            end
            if (acc_write && (MUXBUS || a0)) begin
                unique casez (addr)
                8'h00: own_id <= din;
                8'h01: ctrl <= din;
                8'h02: tmo <= din;
                8'h03, 8'h04, 8'h05, 8'h06, 8'h07, 8'h08,
                8'h09, 8'h0A, 8'h0B, 8'h0C, 8'h0D, 8'h0E:
                       cdb[4'(addr - 8'h03)] <= din;
                8'h0F: tlun <= din;
                8'h10: cp <= din;
                8'h11: sync_r <= din;
                8'h12: tc[23:16] <= din;
                8'h13: tc[15:8] <= din;
                8'h14: tc[7:0] <= din;
                8'h15: dest <= din;
                8'h16: src_hi <= din[7:5];
                8'h18:
                    if (din[6:0] == 7'h00) begin
                        // Reset is taken whatever is pending (doc)
                        cmd_r <= din;
                        cip <= 1'b1;
                        sr_arm <= 1'b0;
                        sr_tmr <= '0;
                        cip_cnt <= 3'd0;
                        pe <= 1'b0;
                        lci <= 1'b0;
                    end else if (int_r || pend_v) begin
                        lci <= 1'b1;            // ignored (p.7 LCI)
                    end else if (!cip) begin
                        cmd_r <= din;
                        cip <= 1'b1;
                        sr_arm <= 1'b0;
                        sr_tmr <= '0;
                        cip_cnt <= T_CIP;
                        mi_late <= 1'b0;
                        pe <= 1'b0;             // a new command clears PE (p.7)
                        lci <= 1'b0;
                    end
                8'h19:
                    if (xact && !xin && room != 4'd0) begin
                        h_push = 1'b1;
                        if (ehp && !(^{din, dp_in})) begin
                            pe <= 1'b1;
                            if (hhp) hhp_err <= 1'b1;
                        end
                    end else
                        dreg <= din;
                8'h1A: if (WD33C93B) qtag <= din;
                default: ;
                endcase
            end
            if (start_l2)
                hhp_err <= 1'b0;

            // ==== interrupt: one held behind INTRQ ======================
            if (post_v) begin
                if (!int_r) begin
                    status <= post_c;
                    int_r <= 1'b1;
                end else if (!pend_v) begin
                    pend <= post_c;
                    pend_v <= 1'b1;
                end
            end else if (clk_en && !int_r && pend_v && !(acc_read && addr == 8'h17)) begin
                status <= pend;
                int_r <= 1'b1;
                pend_v <= 1'b0;
            end

            // ==== FIFO ==================================================
            if (flush) begin
                fhead <= 4'd0; ftail <= 4'd0; fcnt <= 4'd0;
            end else begin
                logic [3:0] hd, tl, ct;
                hd = fhead; tl = ftail; ct = fcnt;
                if ((h_pop || s_pop) && ct != 4'd0) begin
                    hd = (hd == 4'd11) ? 4'd0 : hd + 4'd1;
                    ct = ct - 4'd1;
                end
                if (h_push && ct != 4'd12) begin
                    fifo[tl] <= h_b;
                    tl = (tl == 4'd11) ? 4'd0 : tl + 4'd1;
                    ct = ct + 4'd1;
                end
                if (s_push && ct != 4'd12) begin
                    fifo[tl] <= s_b;
                    tl = (tl == 4'd11) ? 4'd0 : tl + 4'd1;
                    ct = ct + 4'd1;
                end
                fhead <= hd; ftail <= tl; fcnt <= ct;
            end
            if (h_pop && fcnt != 4'd0)
                dreg <= fifo[fhead];
        end
    end

    wire unused = unused_in ^ raf ^ rx_hold ^ (^sync_r);

endmodule

`default_nettype wire
