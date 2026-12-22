// esp53c96.sv - NCR 53C96 SCSI controller (ESP family), initiator role,
// with the IOSB's pseudo-DMA ("Turbo SCSI") port in front of its DMA
// side.
//
// Source: NCR 53C94/95/96 data sheet, February 1990 (doc/esp53c96.md has
// every register and command with the page it comes from, and the list
// of what is modelled without a document).
//
// One clock. The 53C96's own CLK is the clock enable `clk_en`; every
// sequencer step, every SCSI timing and the selection time-out count
// it, so the times follow the real part's clock wherever the FPGA clock
// is. The CPU port acts on the clock on which `cs` is high (any clock),
// as the brief's convention says; a command written there starts on the
// next `clk_en`.
//
// The pseudo-DMA port moves bytes on clocks that are neither a `clk_en`
// nor a `cs` clock, so `clk_en` must not be high on every clock (at a
// 16.5 MHz CLK and a 77 MHz FPGA clock it is high one clock in 4.7).
//
// SCSI pins: `*_n` inputs are the line levels (0 = asserted, as on the
// cable); `*_pull` outputs are 1 when this chip asserts the line (pulls
// it low, open collector). The board owns the wired-OR. Inputs pass
// through rc_sync and are looked at on `clk_en` only.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module esp53c96 #(
    // Clocks of `clk_en` a stalled pseudo-DMA access waits before it is
    // ended with a bus error. 0 = wait until the chip interrupts (the
    // IOSB's own time-out is not documented; see doc/esp53c96.md).
    parameter int unsigned PDMA_TIMEOUT = 0
) (
    input  var logic        clk,
    input  var logic        rst,
    input  var logic        clk_en,     // the 53C96 CLK

    // CPU port: $5001 0000, rs = A7..A4
    input  var logic        cs,
    input  var logic        rw,         // 1 = read
    input  var logic [3:0]  rs,
    input  var logic [7:0]  din,
    output var logic [7:0]  dout,
    output var logic        dout_oe,

    // pseudo-DMA port: $5001 0100. A held request: `preq` stays high
    // until `pack` (done) or `perr` (bus error). Data is left justified
    // as the 68040 puts it on its bus for an access to $5001 0100: a
    // byte on D31..24, a word on D31..16, a longword on D31..0, first
    // SCSI byte in the most significant lane.
    input  var logic        preq,
    input  var logic        prw,        // 1 = read (SCSI to memory)
    input  var logic [1:0]  psiz,       // 68040 SIZ: 00 long, 01 byte, 10 word, 11 line
    input  var logic [31:0] pdin,
    output var logic [31:0] pdout,      // valid on the `pack` clock and held after
    output var logic        pack,       // one clock: the access is complete
    output var logic        perr,       // one clock: end the access with a bus error

    output var logic        irq,        // /INT asserted (open drain on the part)
    output var logic        drq,        // DREQ

    // SCSI bus
    input  var logic [7:0]  db_n,
    input  var logic        dbp_n,
    input  var logic        bsy_n,
    input  var logic        sel_n,
    input  var logic        atn_n,
    input  var logic        req_n,
    input  var logic        ack_n,
    input  var logic        cd_n,
    input  var logic        io_n,
    input  var logic        msg_n,
    input  var logic        rst_n,
    output var logic [7:0]  db_pull,
    output var logic        dbp_pull,
    output var logic        bsy_pull,
    output var logic        sel_pull,
    output var logic        atn_pull,
    output var logic        req_pull,   // target role only: never driven
    output var logic        ack_pull,
    output var logic        cd_pull,    // target role only: never driven
    output var logic        io_pull,    // target role only: never driven
    output var logic        msg_pull,   // target role only: never driven
    output var logic        rst_pull
);

    // ---- SCSI inputs, asserted = 1 ---------------------------------------

    localparam int NIN = 18;
    wire  [NIN-1:0] pin_raw = ~{dbp_n, db_n, bsy_n, sel_n, atn_n, req_n,
                                ack_n, cd_n, io_n, msg_n, rst_n};
    logic [NIN-1:0] pin;
    for (genvar i = 0; i < NIN; i++) begin : g_sync
        rc_sync u (.clk, .rst, .tick(clk_en), .pin(pin_raw[i]),
                   .level(), .now(pin[i]), .rise(), .fall());
    end
    wire       s_dbp = pin[17];
    wire [7:0] s_db  = pin[16:9];
    wire       s_bsy = pin[8];
    wire       s_sel = pin[7];
    wire       s_req = pin[5];
    wire       s_rst = pin[0];
    wire [2:0] ph    = {pin[1], pin[3], pin[2]};   // MSG, C/D, I/O
    // ATN and ACK are inputs only in target role, which this core lacks.
    wire       unused_in = pin[6] ^ pin[4];

    localparam logic [2:0] PH_DOUT = 3'd0, PH_DIN = 3'd1, PH_CMD = 3'd2,
                           PH_STAT = 3'd3, PH_MOUT = 3'd6, PH_MIN = 3'd7;

    // ---- interrupt register bits -----------------------------------------

    localparam logic [7:0] I_RST = 8'h80, I_ILL = 8'h40, I_DIS = 8'h20,
                           I_BS = 8'h10, I_FC = 8'h08;

    // ---- sequencer states and contexts ------------------------------------

    typedef enum logic [3:0] {
        S_IDLE, S_BRST, S_ARB_FREE, S_ARB_WIN, S_SEL_ASSERT, S_SEL_DEST,
        S_SEL_REL, S_SEL_WAIT, S_SEL_ABORT, S_SEL_GOT, S_WREQ, S_TX,
        S_TX_ACK, S_RX_ACK, S_DRAIN
    } st_t;
    typedef enum logic [2:0] {
        C_NONE, C_SEL, C_TI, C_ICCS, C_PAD, C_MACC
    } ctx_t;

    // ---- state ----------------------------------------------------------

    logic [7:0]  fifo [16];
    logic [3:0]  head, tail;
    logic [4:0]  cnt;
    logic [15:0] tc_reg, tcnt;
    logic        tc_zero;
    logic [7:0]  q0, q1;
    logic        q1_v, q0_start, cur_act, hold, cdma;
    st_t         st;
    ctx_t        ctx;
    logic [21:0] tmr;
    logic [2:0]  udiv;
    logic [7:0]  intr;
    logic        irq_r, ge, pe;
    logic [2:0]  seq;
    logic [7:0]  cfg1, cfg2, cfg3, tmo;
    logic [2:0]  ccf, dest;
    logic [4:0]  sper;
    logic [3:0]  soff;
    logic        en_sel;
    logic [2:0]  ph_lat;
    logic        ph_open;
    logic        mode_i;
    logic        o_bsy, o_sel, o_atn, o_ack, o_rst, o_den, o_dpar;
    logic [7:0]  o_db;
    logic [1:0]  sel_msgs;
    logic        sel_stop, sel_sent, sel_incmd;
    logic [2:0]  xph;
    logic        got1, rx_hold, rx_stop, iccs2;
    logic [7:0]  fin_code;
    logic [1:0]  txcnt;
    logic        rst_prev;
    logic        p_done, p_half, pack_r, perr_r;
    logic [31:0] p_data;
    logic [23:0] p_tmo;

    // next-state copies
    logic [3:0]  head_n, tail_n;
    logic [4:0]  cnt_n;
    logic [15:0] tc_reg_n, tcnt_n;
    logic        tc_zero_n;
    logic [7:0]  q0_n, q1_n;
    logic        q1_v_n, q0_start_n, cur_act_n, hold_n, cdma_n;
    st_t         st_n;
    ctx_t        ctx_n;
    logic [21:0] tmr_n;
    logic [2:0]  udiv_n;
    logic [7:0]  intr_n;
    logic        irq_n, ge_n, pe_n;
    logic [2:0]  seq_n;
    logic [7:0]  cfg1_n, cfg2_n, cfg3_n, tmo_n;
    logic [2:0]  ccf_n, dest_n;
    logic [4:0]  sper_n;
    logic [3:0]  soff_n;
    logic        en_sel_n;
    logic [2:0]  ph_lat_n;
    logic        ph_open_n;
    logic        mode_i_n;
    logic        o_bsy_n, o_sel_n, o_atn_n, o_ack_n, o_rst_n, o_den_n, o_dpar_n;
    logic [7:0]  o_db_n;
    logic [1:0]  sel_msgs_n;
    logic        sel_stop_n, sel_sent_n, sel_incmd_n;
    logic [2:0]  xph_n;
    logic        got1_n, rx_hold_n, rx_stop_n, iccs2_n;
    logic [7:0]  fin_code_n;
    logic [1:0]  txcnt_n;
    logic        p_done_n, p_half_n, pack_n, perr_n;
    logic [31:0] p_data_n;
    logic [23:0] p_tmo_n;

    // FIFO operations requested this clock
    logic [1:0]  npush, npop;
    logic [7:0]  pb0, pb1;
    logic        flush;
    logic [1:0]  ndec;              // transfer counter decrements

    // ---- derived --------------------------------------------------------

    wire [3:0]  ccf_eff = (ccf == 3'd0) ? 4'd8 : {1'b0, ccf};
    wire        unit    = clk_en && ({1'b0, udiv} == ccf_eff - 4'd1);
    wire [16:0] remain  = tc_zero ? 17'd0 :
                          (tcnt == 16'd0) ? 17'h10000 : {1'b0, tcnt};
    wire [4:0]  room    = 5'd16 - cnt;
    wire [2:0]  my_id   = cfg1[2:0];
    wire        srb     = cfg3[2];
    wire        xph_out = !xph[0];
    wire        data_ph = (ctx == C_TI) && (xph == PH_DOUT || xph == PH_DIN);
    wire        dma_out = cur_act && cdma &&
                          (((ctx == C_SEL) && mode_i) || ((ctx == C_TI) && xph_out));
    wire        dma_in  = cur_act && cdma &&
                          (((ctx == C_TI) && !xph_out) || (ctx == C_ICCS));
    wire        in_end  = tc_zero || rx_stop || !data_ph;
    wire [4:0]  need_out = (remain >= 17'd2) ? 5'd2 : 5'd1;
    // Save residual byte does NOT hold back the last byte going out,
    // whatever the count. The data sheet (p. 21) says it does, for a
    // residual "the microprocessor should remove (or insert)"; the Quadra
    // ROM sets it (config 3 = $04) and then writes a block as one to three
    // bytes through the FIFO register, a DMA count of what is left -- odd
    // when one or three led -- in longs, and its last byte by pseudo-DMA,
    // which waits for DREQ. Recorded on the card (smol68k's 53C96 trace)
    // with Mac OS 7.5.3 stalling there; MAME's ncr53c94 check_drq applies
    // the bit to DMA in only. See doc/esp53c96.md, unverified facts.
    wire        drq_out = dma_out && !tc_zero && (room >= need_out);
    wire        drq_in  = dma_in && ((cnt >= 5'd2) ||
                          ((cnt == 5'd1) && in_end && !(data_ph && srb)));
    // Async data in counts on ACK, everything else on the DMA side.
    wire        dec_on_rx = (ctx == C_TI) && (xph == PH_DIN) && (soff == 4'd0);
    wire        connected = !(st == S_BRST || st == S_ARB_FREE ||
                              st == S_ARB_WIN || st == S_SEL_ASSERT ||
                              st == S_SEL_DEST || st == S_SEL_REL ||
                              st == S_SEL_WAIT || st == S_SEL_ABORT ||
                              st == S_SEL_GOT);

    assign drq = drq_in || drq_out;
    assign irq = irq_r;

    // phase as the status register reports it
    wire [2:0] ph_rep = (cfg2[6] && !ph_open) ? ph_lat : ph;

    // odd parity: the parity line is asserted when the data has an even
    // number of ones; parity test mode copies bit 7 instead.
    function automatic logic par_of(input logic [7:0] b, input logic test);
        par_of = test ? b[7] : ~^b;
    endfunction

    // ---- register reads ------------------------------------------------

    always_comb begin
        unique case (rs)
            4'h0: dout = tcnt[7:0];
            4'h1: dout = tcnt[15:8];
            4'h2: dout = fifo[head];
            4'h3: dout = q0;
            4'h4: dout = {irq_r, ge, pe, tc_zero, 1'b0, ph_rep};
            4'h5: dout = intr;
            4'h6: dout = {5'd0, seq};
            4'h7: dout = {seq, cnt};
            4'h8: dout = cfg1;
            4'hB: dout = cfg2;
            4'hC: dout = cfg3;
            default: dout = 8'h00;
        endcase
    end
    assign dout_oe = cs && rw;

    // ---- outputs ----------------------------------------------------------

    assign db_pull  = o_den ? o_db : 8'h00;
    assign dbp_pull = o_den && o_dpar && par_of(o_db, cfg1[5]);
    assign bsy_pull = o_bsy;
    assign sel_pull = o_sel;
    assign atn_pull = o_atn;
    assign ack_pull = o_ack;
    assign rst_pull = o_rst;
    assign req_pull = 1'b0;
    assign cd_pull  = 1'b0;
    assign io_pull  = 1'b0;
    assign msg_pull = 1'b0;
    assign pdout    = p_data;
    assign pack     = pack_r;
    assign perr     = perr_r;

    // ---- next state -----------------------------------------------------

    logic        fin;            // the current command ends this clock
    logic [7:0]  fin_int;        // ... with these interrupt bits
    logic        start_tx;
    logic [7:0]  tx_byte;
    logic        tx_pop;
    logic        do_rx;
    logic        rx_keep;        // put the received byte in the FIFO
    logic        rx_holdack;     // leave ACK asserted after it
    logic        clr_bus;        // release every SCSI line but RST
    logic        rd_int;
    logic [6:0]  c;
    logic        p_go, p_ok;
    logic [1:0]  p_n, p_k;
    logic        p_last;
    logic [7:0]  pd0, pd1;
    logic        rst_rise;
    logic        soft_reset;
    logic [16:0] rem_after;
    logic [21:0] to_units;

    always_comb begin
        // hold everything
        head_n = head; tail_n = tail; cnt_n = cnt;
        tc_reg_n = tc_reg; tcnt_n = tcnt; tc_zero_n = tc_zero;
        q0_n = q0; q1_n = q1; q1_v_n = q1_v; q0_start_n = q0_start;
        cur_act_n = cur_act; hold_n = hold; cdma_n = cdma;
        st_n = st; ctx_n = ctx; tmr_n = tmr; udiv_n = udiv;
        intr_n = intr; irq_n = irq_r; ge_n = ge; pe_n = pe; seq_n = seq;
        cfg1_n = cfg1; cfg2_n = cfg2; cfg3_n = cfg3; tmo_n = tmo;
        ccf_n = ccf; dest_n = dest; sper_n = sper; soff_n = soff;
        en_sel_n = en_sel; ph_lat_n = ph_lat; ph_open_n = ph_open;
        mode_i_n = mode_i;
        o_bsy_n = o_bsy; o_sel_n = o_sel; o_atn_n = o_atn; o_ack_n = o_ack;
        o_rst_n = o_rst; o_den_n = o_den; o_dpar_n = o_dpar; o_db_n = o_db;
        sel_msgs_n = sel_msgs; sel_stop_n = sel_stop; sel_sent_n = sel_sent;
        sel_incmd_n = sel_incmd; xph_n = xph; got1_n = got1;
        rx_hold_n = rx_hold; rx_stop_n = rx_stop; iccs2_n = iccs2;
        fin_code_n = fin_code; txcnt_n = txcnt;
        p_done_n = p_done; p_half_n = p_half; p_data_n = p_data;
        p_tmo_n = p_tmo; pack_n = 1'b0; perr_n = 1'b0;

        npush = 2'd0; npop = 2'd0; pb0 = 8'h00; pb1 = 8'h00; flush = 1'b0;
        ndec = 2'd0;
        fin = 1'b0; fin_int = 8'h00;
        start_tx = 1'b0; tx_byte = 8'h00; tx_pop = 1'b0;
        do_rx = 1'b0; rx_keep = 1'b0; rx_holdack = 1'b0;
        clr_bus = 1'b0; rd_int = 1'b0; c = q0[6:0];
        p_go = 1'b0; p_ok = 1'b0; p_n = 2'd0; p_k = 2'd0; p_last = 1'b0;
        pd0 = 8'h00; pd1 = 8'h00; soft_reset = 1'b0; rem_after = 17'd0;
        rst_rise = clk_en && s_rst && !rst_prev;
        to_units = (tmo == 8'd0) ? 22'h200000 : {1'b0, tmo, 13'd0};

        // ==== the sequencer: one step per CLK ============================
        if (clk_en) begin
            udiv_n = unit ? 3'd0 : udiv + 3'd1;

            if (mode_i && !s_bsy && connected) begin
                // the target let go of BSY: disconnected (data sheet p. 32)
                clr_bus = 1'b1;
                mode_i_n = 1'b0;
                fin = 1'b1;
                fin_int = I_DIS;
            end else begin
                unique case (st)
                S_IDLE: if (q0_start) begin
                    q0_start_n = 1'b0;
                    cur_act_n = 1'b1;
                    cdma_n = q0[7];
                    ctx_n = C_NONE;
                    // a DMA command loads the counter (p. 15); so does the
                    // DMA NOP, which is how software loads it (p. 13)
                    if (q0[7]) begin
                        tcnt_n = tc_reg;
                        tc_zero_n = 1'b0;
                    end
                    case (c)
                    7'h00: fin = 1'b1;                            // NOP
                    7'h01: begin flush = 1'b1; fin = 1'b1; end    // flush FIFO
                    7'h41, 7'h42, 7'h43, 7'h46:                   // selections
                        if (!mode_i) begin
                            seq_n = 3'd0;
                            ctx_n = C_SEL;
                            sel_msgs_n = (c == 7'h41) ? 2'd0 :
                                         (c == 7'h46) ? 2'd3 : 2'd1;
                            sel_stop_n = (c == 7'h43);
                            sel_sent_n = 1'b0;
                            sel_incmd_n = 1'b0;
                            en_sel_n = 1'b0;
                            st_n = S_ARB_FREE;
                            tmr_n = 22'd4;
                        end else begin
                            fin = 1'b1; fin_int = I_ILL;
                        end
                    7'h44: if (!mode_i) begin en_sel_n = 1'b1; fin = 1'b1; end
                           else begin fin = 1'b1; fin_int = I_ILL; end
                    7'h45: if (!mode_i) begin en_sel_n = 1'b0; fin = 1'b1; fin_int = I_FC; end
                           else begin fin = 1'b1; fin_int = I_ILL; end
                    7'h10, 7'h18:                                  // TI, pad
                        if (mode_i) begin
                            ctx_n = (c == 7'h10) ? C_TI : C_PAD;
                            xph_n = ph;
                            got1_n = 1'b0;
                            rx_stop_n = 1'b0;
                            st_n = S_WREQ;
                        end else begin
                            fin = 1'b1; fin_int = I_ILL;
                        end
                    7'h11: if (mode_i) begin                       // ICCS
                            ctx_n = C_ICCS;
                            iccs2_n = 1'b0;
                            st_n = S_WREQ;
                        end else begin
                            fin = 1'b1; fin_int = I_ILL;
                        end
                    7'h12: if (mode_i) begin                       // message accepted
                            ctx_n = C_MACC;
                            o_ack_n = 1'b0;
                            st_n = S_WREQ;
                        end else begin
                            fin = 1'b1; fin_int = I_ILL;
                        end
                    7'h1A: if (mode_i) begin o_atn_n = 1'b1; fin = 1'b1; end
                           else begin fin = 1'b1; fin_int = I_ILL; end
                    7'h1B: if (mode_i) begin o_atn_n = 1'b0; fin = 1'b1; end
                           else begin fin = 1'b1; fin_int = I_ILL; end
                    // reselect (40), target commands (2x, 04) and every
                    // unused code: not in this role or not implemented
                    default: begin fin = 1'b1; fin_int = I_ILL; end
                    endcase
                end

                S_BRST: if (unit) begin
                    if (tmr == 22'd1) begin
                        o_rst_n = 1'b0;
                        fin = 1'b1;
                    end else
                        tmr_n = tmr - 22'd1;
                end

                // ---- arbitration and selection (ANSI X3.131 timings in
                // units of CCF clocks, nominally 200 ns; doc) ----
                S_ARB_FREE:
                    if (s_bsy || s_sel)
                        tmr_n = 22'd4;
                    else if (unit) begin
                        if (tmr == 22'd1) begin
                            o_bsy_n = 1'b1;
                            o_den_n = 1'b1;
                            o_dpar_n = 1'b0;
                            o_db_n = 8'd1 << my_id;
                            st_n = S_ARB_WIN;
                            tmr_n = 22'd12;
                        end else
                            tmr_n = tmr - 22'd1;
                    end
                S_ARB_WIN: if (unit) begin
                    if (tmr == 22'd1) begin
                        // the highest ID on the bus wins
                        if ((s_db & ~((8'd2 << my_id) - 8'd1)) != 8'h00 || s_sel) begin
                            o_bsy_n = 1'b0;
                            o_den_n = 1'b0;
                            st_n = S_ARB_FREE;
                            tmr_n = 22'd4;
                        end else begin
                            o_sel_n = 1'b1;
                            st_n = S_SEL_ASSERT;
                            tmr_n = 22'd6;
                        end
                    end else
                        tmr_n = tmr - 22'd1;
                end
                S_SEL_ASSERT: if (unit) begin
                    if (tmr == 22'd1) begin
                        o_db_n = (8'd1 << my_id) | (8'd1 << dest);
                        o_atn_n = (c != 7'h41);
                        st_n = S_SEL_DEST;
                        tmr_n = 22'd1;
                    end else
                        tmr_n = tmr - 22'd1;
                end
                S_SEL_DEST: if (unit) begin
                    o_bsy_n = 1'b0;
                    st_n = S_SEL_REL;
                end
                S_SEL_REL: if (unit) begin
                    st_n = S_SEL_WAIT;
                    tmr_n = to_units;
                end
                S_SEL_WAIT:
                    if (s_bsy) begin
                        st_n = S_SEL_GOT;
                    end else if (unit) begin
                        if (tmr == 22'd1) begin
                            // time-out: release the data bus, then allow
                            // the selection abort time (200 us) for BSY
                            o_den_n = 1'b0;
                            st_n = S_SEL_ABORT;
                            tmr_n = 22'd1000;
                        end else
                            tmr_n = tmr - 22'd1;
                    end
                S_SEL_ABORT:
                    if (s_bsy) begin
                        st_n = S_SEL_GOT;
                    end else if (unit) begin
                        if (tmr == 22'd1) begin
                            clr_bus = 1'b1;
                            seq_n = 3'd0;
                            fin = 1'b1;
                            fin_int = I_DIS;
                        end else
                            tmr_n = tmr - 22'd1;
                    end
                S_SEL_GOT: if (unit) begin
                    // two deskew delays after BSY, then let go of SEL
                    o_sel_n = 1'b0;
                    o_den_n = 1'b0;
                    mode_i_n = 1'b1;
                    st_n = S_WREQ;
                end

                // ---- the target is asking: decide ----
                S_WREQ: if (s_req) begin
                    unique case (ctx)
                    // the sequence step is set where the sequence stops,
                    // to the value tables 8-11 give for that stop; it
                    // reads 0 while the sequence runs (doc: unverified)
                    C_SEL:
                        if (sel_msgs != 2'd0) begin
                            if (ph != PH_MOUT) begin
                                seq_n = sel_sent ? 3'd2 : 3'd0;
                                fin = 1'b1; fin_int = I_BS | I_FC;
                            end else if (cnt != 5'd0) begin
                                if (sel_msgs == 2'd1 && !sel_stop)
                                    o_atn_n = 1'b0;
                                start_tx = 1'b1; tx_pop = 1'b1;
                                sel_msgs_n = sel_msgs - 2'd1;
                                sel_sent_n = 1'b1;
                            end
                        end else if (sel_stop) begin
                            seq_n = 3'd1;
                            fin = 1'b1; fin_int = I_BS | I_FC;
                        end else if (ph != PH_CMD) begin
                            seq_n = !sel_incmd ? 3'd2 :
                                    (cnt == 5'd0 && (!cdma || tc_zero)) ? 3'd4 : 3'd3;
                            fin = 1'b1; fin_int = I_BS | I_FC;
                        end else begin
                            sel_incmd_n = 1'b1;
                            if (cnt != 5'd0) begin
                                start_tx = 1'b1; tx_pop = 1'b1;
                            end
                        end
                    C_TI:
                        if (ph != xph) begin
                            // target changed phase (p. 33)
                            rx_stop_n = 1'b1;
                            fin_code_n = I_BS;
                            st_n = S_DRAIN;
                        end else if (xph_out) begin
                            if (cnt == 5'd0 && (!cdma || tc_zero)) begin
                                fin = 1'b1; fin_int = I_BS;
                            end else if (cnt != 5'd0) begin
                                // ATN goes before ACK of the last message byte
                                if (xph == PH_MOUT && cnt == 5'd1 && (!cdma || tc_zero))
                                    o_atn_n = 1'b0;
                                start_tx = 1'b1; tx_pop = 1'b1;
                            end
                        end else begin
                            if (cdma ? tc_zero : got1) begin
                                rx_stop_n = 1'b1;
                                fin_code_n = I_BS;
                                st_n = S_DRAIN;
                            end else if ((cdma && (xph == PH_STAT || xph == PH_MIN))
                                         ? (cnt == 5'd0) : (cnt != 5'd16)) begin
                                do_rx = 1'b1; rx_keep = 1'b1;
                                rx_holdack = (xph == PH_MIN) &&
                                             (!cdma || remain == 17'd1);
                            end
                        end
                    C_PAD:
                        if (ph != xph || (cdma && tc_zero)) begin
                            fin = 1'b1; fin_int = I_BS;
                        end else if (xph_out) begin
                            start_tx = 1'b1; tx_byte = 8'h00;
                            ndec = 2'd1;
                        end else begin
                            do_rx = 1'b1;
                            ndec = 2'd1;
                        end
                    C_ICCS:
                        if (!iccs2) begin
                            if (cnt != 5'd16) begin
                                do_rx = 1'b1; rx_keep = 1'b1;
                                iccs2_n = 1'b1;
                            end
                        end else if (ph != PH_MIN) begin
                            fin = 1'b1; fin_int = I_BS;
                        end else if (cnt != 5'd16) begin
                            do_rx = 1'b1; rx_keep = 1'b1; rx_holdack = 1'b1;
                        end
                    C_MACC: begin
                        fin = 1'b1; fin_int = I_BS;
                    end
                    default: ;
                    endcase
                end

                // ---- one byte out: data, setup, ACK, wait for REQ to go ----
                S_TX:
                    if (txcnt == 2'd0) begin
                        o_ack_n = 1'b1;
                        st_n = S_TX_ACK;
                    end else
                        txcnt_n = txcnt - 2'd1;
                S_TX_ACK: if (!s_req) begin
                    o_ack_n = 1'b0;
                    o_den_n = 1'b0;
                    st_n = S_WREQ;
                end

                // ---- one byte in: ACK asserted, wait for REQ to go ----
                S_RX_ACK: if (!s_req) begin
                    if (rx_hold) begin
                        // last byte of a message in: ACK stays (p. 32)
                        fin_code_n = I_FC;
                        st_n = S_DRAIN;
                    end else begin
                        o_ack_n = 1'b0;
                        st_n = S_WREQ;
                    end
                end

                // ---- wait for the DMA side to take what it will ----
                S_DRAIN: if (!drq_in) begin
                    fin = 1'b1; fin_int = fin_code;
                end

                default: st_n = S_IDLE;
                endcase
            end

            // shared byte engines
            if (start_tx) begin
                if (tx_pop) begin
                    tx_byte = fifo[head];
                    npop = 2'd1;
                end
                o_db_n = tx_byte;
                o_den_n = 1'b1;
                o_dpar_n = 1'b1;
                txcnt_n = cfg1[7] ? 2'd1 : 2'd0;   // slow cable: one CLK more
                st_n = S_TX;
            end
            if (do_rx) begin
                if (rx_keep) begin
                    npush = 2'd1;
                    pb0 = s_db;
                    if (cdma && dec_on_rx)
                        ndec = 2'd1;
                end
                if (cfg1[4] && (^{s_db, s_dbp} == 1'b0)) begin
                    pe_n = 1'b1;
                    o_atn_n = 1'b1;     // initiator: ATN before ACK goes
                end
                if (ctx == C_TI)
                    got1_n = 1'b1;
                o_ack_n = 1'b1;
                rx_hold_n = rx_holdack;
                st_n = S_RX_ACK;
            end
        end

        // ==== a SCSI reset seen on the bus (p. 8) =====================
        if (rst_rise) begin
            if (st != S_BRST) begin
                clr_bus = 1'b1;
                if (cur_act)
                    fin = 1'b1;
            end
            mode_i_n = 1'b0;
            q1_v_n = 1'b0;
            if (!cfg1[6])
                fin_int = fin_int | I_RST;
        end

        if (clr_bus) begin
            o_bsy_n = 1'b0; o_sel_n = 1'b0; o_atn_n = 1'b0; o_ack_n = 1'b0;
            o_den_n = 1'b0;
            mode_i_n = 1'b0;
        end

        // ==== command completion ======================================
        if (fin) begin
            cur_act_n = 1'b0;
            st_n = S_IDLE;
            ctx_n = C_NONE;
        end
        if (fin_int != 8'h00) begin
            intr_n = intr | fin_int;
            irq_n = 1'b1;
            hold_n = 1'b1;
            if (ph_open) begin
                ph_lat_n = ph;
                ph_open_n = 1'b0;
            end
        end else if (fin && q1_v && !hold) begin
            q0_n = q1;
            q0_start_n = 1'b1;
            q1_v_n = 1'b0;
        end

        // ==== pseudo-DMA ===============================================
        // A request moves a 16-bit half (or one byte) at a time, each
        // when DREQ allows, as the IOSB runs one DACK cycle per half.
        if (!preq) begin
            p_done_n = 1'b0;
            p_half_n = 1'b0;
            p_tmo_n = 24'd0;
        end else if (!p_done) begin
            p_go = !cs && !clk_en;
            p_ok = prw ? drq_in : drq_out;
            p_n = (psiz == 2'b01) ? 2'd1 : 2'd2;
            p_last = (psiz != 2'b00 && psiz != 2'b11) || p_half;
            if (p_go && p_ok) begin
                p_tmo_n = 24'd0;
                if (prw) begin
                    p_k = (cnt == 5'd1 || p_n == 2'd1) ? 2'd1 : 2'd2;
                    pd0 = fifo[head];
                    pd1 = (p_k == 2'd2) ? fifo[head + 4'd1] : 8'hFF;
                    npop = p_k;
                    if (!dec_on_rx)
                        ndec = p_k;
                    if (p_n == 2'd1)
                        p_data_n[31:24] = pd0;
                    else if (!p_half)
                        p_data_n[31:16] = {pd0, pd1};
                    else
                        p_data_n[15:0] = {pd0, pd1};
                end else begin
                    p_k = (p_n == 2'd1 || remain == 17'd1) ? 2'd1 : 2'd2;
                    pb0 = p_half ? pdin[15:8] : pdin[31:24];
                    pb1 = p_half ? pdin[7:0]  : pdin[23:16];
                    npush = p_k;
                    ndec = p_k;
                end
                if (p_last) begin
                    p_done_n = 1'b1;
                    p_half_n = 1'b0;
                    pack_n = 1'b1;
                end else
                    p_half_n = 1'b1;
            end else if (!p_ok) begin
                if (clk_en)
                    p_tmo_n = p_tmo + 24'd1;
                // the chip has stopped and nothing more will come
                if ((irq_r && !drq) ||
                    (PDMA_TIMEOUT != 0 && p_tmo >= 24'(PDMA_TIMEOUT))) begin
                    perr_n = 1'b1;
                    p_done_n = 1'b1;
                    p_half_n = 1'b0;
                end
            end
        end

        // ==== CPU port ================================================
        if (cs && rw) begin
            unique case (rs)
            4'h2: if (cnt != 5'd0 && npop == 2'd0) npop = 2'd1;
            4'h5: if (irq_r) rd_int = 1'b1;
            default: ;
            endcase
        end
        if (cs && !rw) begin
            unique case (rs)
            4'h0: tc_reg_n[7:0] = din;
            4'h1: tc_reg_n[15:8] = din;
            4'h2:
                if (cnt == 5'd16 || (npush != 2'd0 && cnt == 5'd15))
                    ge_n = 1'b1;    // top of the FIFO overwritten
                else if (npush == 2'd0) begin
                    npush = 2'd1; pb0 = din;
                end else begin
                    npush = 2'd2; pb1 = din;
                end
            4'h3:
                if (din[6:0] == 7'h02) begin
                    soft_reset = 1'b1;
                    q0_n = din;
                end else if (din[6:0] == 7'h03) begin
                    // reset SCSI bus: executes at once (p. 14)
                    q0_n = din;
                    q0_start_n = 1'b0;
                    q1_v_n = 1'b0;
                    cur_act_n = 1'b1;
                    cdma_n = 1'b0;
                    ctx_n = C_NONE;
                    st_n = S_BRST;
                    tmr_n = 22'd130;
                    o_rst_n = 1'b1;
                    o_bsy_n = 1'b0; o_sel_n = 1'b0; o_atn_n = 1'b0;
                    o_ack_n = 1'b0; o_den_n = 1'b0;
                    mode_i_n = 1'b0;
                end else if (!q0_start_n && !cur_act_n && !hold_n) begin
                    q0_n = din;
                    q0_start_n = 1'b1;
                end else if (!q1_v_n) begin
                    q1_n = din;
                    q1_v_n = 1'b1;
                end else
                    ge_n = 1'b1;    // top of the command register overwritten
            4'h4: dest_n = din[2:0];
            4'h5: tmo_n = din;
            4'h6: sper_n = din[4:0];
            4'h7: soff_n = din[3:0];
            4'h8: cfg1_n = din;
            4'h9: ccf_n = din[2:0];
            4'hB: cfg2_n = din;
            4'hC: cfg3_n = din;
            default: ;   // A: test register, F: FIFO bottom (both gaps)
            endcase
        end

        // reading the interrupt register while INT is asserted clears it,
        // the latched status bits but TC, and the sequence step (p. 16)
        if (rd_int) begin
            intr_n = intr_n & ~intr;
            if (fin_int == 8'h00) begin
                irq_n = 1'b0;
                hold_n = 1'b0;
                ph_open_n = 1'b1;
                if (q1_v_n && !cur_act_n && !q0_start_n) begin
                    q0_n = q1_n;
                    q0_start_n = 1'b1;
                    q1_v_n = 1'b0;
                end
            end
            ge_n = 1'b0;
            pe_n = 1'b0;
            seq_n = 3'd0;
        end

        // ==== FIFO and counter ========================================
        if (npop != 2'd0) begin
            head_n = head + {2'd0, npop};
        end
        if (npush != 2'd0)
            tail_n = tail + {2'd0, npush};
        cnt_n = cnt + {3'd0, npush} - {3'd0, npop};
        if (flush) begin
            head_n = 4'd0; tail_n = 4'd0; cnt_n = 5'd0;
        end
        if (ndec != 2'd0 && cdma && !tc_zero_n) begin
            rem_after = ((tcnt_n == 16'd0) ? 17'h10000 : {1'b0, tcnt_n}) - {15'd0, ndec};
            tcnt_n = rem_after[15:0];
            if (rem_after == 17'd0)
                tc_zero_n = 1'b1;
        end

        // ==== soft reset: as hardware reset but for the registers the
        // data sheet says no reset changes ==============================
        if (soft_reset) begin
            head_n = 4'd0; tail_n = 4'd0; cnt_n = 5'd0;
            tc_zero_n = 1'b0;
            q1_v_n = 1'b0; q0_start_n = 1'b0; cur_act_n = 1'b0; hold_n = 1'b0;
            st_n = S_IDLE; ctx_n = C_NONE;
            intr_n = 8'h00; irq_n = 1'b0; ge_n = 1'b0; pe_n = 1'b0; seq_n = 3'd0;
            cfg1_n = {5'd0, cfg1[2:0]}; cfg2_n = 8'h00; cfg3_n = 8'h00;
            ccf_n = 3'd2; sper_n = 5'd5; soff_n = 4'd0; en_sel_n = 1'b0;
            ph_open_n = 1'b1; mode_i_n = 1'b0;
            o_bsy_n = 1'b0; o_sel_n = 1'b0; o_atn_n = 1'b0; o_ack_n = 1'b0;
            o_rst_n = 1'b0; o_den_n = 1'b0;
        end
    end

    // ---- registers --------------------------------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            head <= 4'd0; tail <= 4'd0; cnt <= 5'd0;
            tc_reg <= 16'd0; tcnt <= 16'd0; tc_zero <= 1'b0;
            q0 <= 8'h00; q1 <= 8'h00; q1_v <= 1'b0; q0_start <= 1'b0;
            cur_act <= 1'b0; hold <= 1'b0; cdma <= 1'b0;
            st <= S_IDLE; ctx <= C_NONE; tmr <= 22'd0; udiv <= 3'd0;
            intr <= 8'h00; irq_r <= 1'b0; ge <= 1'b0; pe <= 1'b0; seq <= 3'd0;
            cfg1 <= 8'h00; cfg2 <= 8'h00; cfg3 <= 8'h00; tmo <= 8'h00;
            ccf <= 3'd2; dest <= 3'd0; sper <= 5'd5; soff <= 4'd0;
            en_sel <= 1'b0; ph_lat <= 3'd0; ph_open <= 1'b1; mode_i <= 1'b0;
            o_bsy <= 1'b0; o_sel <= 1'b0; o_atn <= 1'b0; o_ack <= 1'b0;
            o_rst <= 1'b0; o_den <= 1'b0; o_dpar <= 1'b0; o_db <= 8'h00;
            sel_msgs <= 2'd0; sel_stop <= 1'b0; sel_sent <= 1'b0;
            sel_incmd <= 1'b0; xph <= 3'd0; got1 <= 1'b0; rx_hold <= 1'b0;
            rx_stop <= 1'b0; iccs2 <= 1'b0; fin_code <= 8'h00; txcnt <= 2'd0;
            rst_prev <= 1'b0;
            p_done <= 1'b0; p_half <= 1'b0; pack_r <= 1'b0; perr_r <= 1'b0;
            p_data <= 32'hFFFF_FFFF; p_tmo <= 24'd0;
            fifo[0] <= 8'h00;
        end else begin
            head <= head_n; tail <= tail_n; cnt <= cnt_n;
            tc_reg <= tc_reg_n; tcnt <= tcnt_n; tc_zero <= tc_zero_n;
            q0 <= q0_n; q1 <= q1_n; q1_v <= q1_v_n; q0_start <= q0_start_n;
            cur_act <= cur_act_n; hold <= hold_n; cdma <= cdma_n;
            st <= st_n; ctx <= ctx_n; tmr <= tmr_n; udiv <= udiv_n;
            intr <= intr_n; irq_r <= irq_n; ge <= ge_n; pe <= pe_n; seq <= seq_n;
            cfg1 <= cfg1_n; cfg2 <= cfg2_n; cfg3 <= cfg3_n; tmo <= tmo_n;
            ccf <= ccf_n; dest <= dest_n; sper <= sper_n; soff <= soff_n;
            en_sel <= en_sel_n; ph_lat <= ph_lat_n; ph_open <= ph_open_n;
            mode_i <= mode_i_n;
            o_bsy <= o_bsy_n; o_sel <= o_sel_n; o_atn <= o_atn_n; o_ack <= o_ack_n;
            o_rst <= o_rst_n; o_den <= o_den_n; o_dpar <= o_dpar_n; o_db <= o_db_n;
            sel_msgs <= sel_msgs_n; sel_stop <= sel_stop_n; sel_sent <= sel_sent_n;
            sel_incmd <= sel_incmd_n; xph <= xph_n; got1 <= got1_n;
            rx_hold <= rx_hold_n; rx_stop <= rx_stop_n; iccs2 <= iccs2_n;
            fin_code <= fin_code_n; txcnt <= txcnt_n;
            if (clk_en) rst_prev <= s_rst;
            p_done <= p_done_n; p_half <= p_half_n; pack_r <= pack_n;
            perr_r <= perr_n; p_data <= p_data_n; p_tmo <= p_tmo_n;
            // FIFO storage: up to two bytes in at the tail
            if (npush != 2'd0)
                fifo[tail] <= pb0;
            if (npush == 2'd2)
                fifo[tail + 4'd1] <= pb1;
            // flush and reset zero the bottom element (p. 14, p. 29)
            if (flush || soft_reset)
                fifo[0] <= 8'h00;
        end
    end

    // registers kept for software and not used by an asynchronous-only
    // initiator: the synchronous period and the enable-selection flag
    wire unused = unused_in ^ (^sper) ^ en_sel;

endmodule

`default_nettype wire
