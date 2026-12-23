// cd2401_chan.sv - one channel of the Cirrus Logic CL-CD2401, asynchronous
// mode. Its per-channel registers, the two bit rate generators, the
// transmitter (16-byte FIFO, holding register, shift register, embedded
// transmit commands, CR/NL expansion, special character sending, in-band
// and out-of-band flow control), the receiver (16-byte FIFO of characters
// with their status, the async receive character processing of the data
// sheet's figure 15, the receive timeout timer), the modem inputs and the
// command register. The chip (cd2401.sv) owns the global registers, the
// interrupt contexts and the virtual registers, and drives this channel
// through the service strobes.
//
// Section numbers are those of the data sheet, Intel order number
// 227-04631-0 (2001), "CD2401 Multi-Protocol Communications Controller"
// (doc/cd2401.md has the sources). Addresses are the Motorola column of
// its chapter 4 (BYTESWAP low), as the MVME167 wires the part.
//
// Time: `clk_en` is one clk per CLK period; `ctick` are the five internal
// clocks CLK/8 .. CLK/2048 (5.5), `tmr_tick` the timer prescaler tick of
// TPR (8.7.1). A bit is (BPR + 1) ticks of the chosen clock (5.5). It is
// timed in half bits, the two halves (BPR + 1) / 2 rounded down and up,
// so that 1.5 stop bits exist.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module cd2401_chan #(
    parameter logic [1:0]  CH       = 2'd0,
    parameter int unsigned CMD_CLKS = 32       // CLK periods a CCR command takes
) (
    input  var logic       clk,
    input  var logic       rst,        // RESET* or a Reset All command
    input  var logic       clk_en,
    input  var logic [4:0] ctick,      // Clk0..Clk4: CLK / 8, 32, 128, 512, 2048
    input  var logic       tmr_tick,   // one per TPR period

    // this channel's per-channel registers
    input  var logic       wr,         // one clk: write `wdata` to `addr`
    input  var logic [7:0] addr,
    input  var logic [7:0] wdata,
    output var logic [7:0] rdata,      // the register at `addr`
    input  var logic       ctx_it_en,  // the access is inside an interrupt context
    input  var logic [1:0] ctx_it,     // ... whose LIVR type bits are these

    // the chip's service strobes (one clk each)
    input  var logic       rx_pop,     // RDR read in this channel's receive service
    input  var logic       rx_eoi,     // REOIR ending a receive service of this channel
    input  var logic       rx_eoi_tmo, // ... which was the timeout exception
    input  var logic       tx_push,    // TDR write in this channel's transmit service
    input  var logic [7:0] tx_data,
    input  var logic       mdm_take,   // modem acknowledge: the changes move to MISR

    output var logic       rx_req,     // a receive request
    output var logic       rx_exc,     // ... and it is an exception (vector 00)
    output var logic       rx_tmo,     // ... the timeout exception (no character)
    output var logic [7:0] rx_head_d,  // the character at the head of the FIFO
    output var logic [7:0] rx_head_st, // its status, in RISRl form
    output var logic [4:0] rx_good_run,// good characters ahead of any exception
    output var logic       tx_req,
    output var logic [4:0] tx_space,   // empty places in the transmit FIFO
    output var logic [1:0] tx_cond,    // {TxEmpty, TxDat} as TISR has them
    output var logic       mdm_req,
    output var logic [7:0] mdm_misr,   // the changes latched, in MISR form
    output var logic [7:2] livr_hi,
    output var logic       rst_all,    // one clk: a Reset All command executes

    // line side
    input  var logic       rxd,
    output var logic       txd,
    input  var logic       cts_n,
    input  var logic       dcd_n,
    input  var logic       dsr_n,
    input  var logic       txcin,
    input  var logic       rxcin,
    output var logic       rts_n,
    output var logic       dtr_n,

    // byte-level host side
    output var logic       tx_char_valid,
    output var logic [7:0] tx_char,
    input  var logic       rx_char_valid,
    input  var logic [7:0] rx_char,
    output var logic       rx_char_ready
);

    localparam logic [7:0] CR = 8'h0d, NL = 8'h0a;

    // ---- registers (chapter 8) --------------------------------------------

    logic [7:0] cmr, cor1, cor2, cor3, cor4, cor5, cor6, cor7, ier, livr;
    logic [7:0] schr1, schr2, schr3, schr4, scrl, scrh, lnxt, licr, cpsr;
    logic [7:0] tcor, tbpr, rcor, rbpr, stcr, ccr;
    logic [15:0] rtpr, gt1;
    logic       msvr_rts, msvr_dtr, dtrop;
    logic       rx_en, tx_en, rx_floff, rx_flon, tx_floff, tx_flon;
    // DMA registers: storage only (the DMA engine is a gap)
    logic [11:0][15:0] dmaw;   // 40 42 44 46 48 4A 50 52 54 56 58 5A
    logic [3:0][7:0]   dmab;   // 4F ARBSTS, 4E BRBSTS, 5F ATBSTS, 5E BTBSTS

    // 40..5F: per direction (addr[4]) six words, then two status bytes
    wire        is_dma = addr[7:5] == 3'b010;
    wire        dma_w  = is_dma && addr[3:1] <= 3'd5;
    wire        dma_s  = is_dma && addr[3:1] == 3'd7;
    wire [3:0]  dmaw_i = addr[4] ? 4'd6 + {1'b0, addr[3:1]} : {1'b0, addr[3:1]};
    wire [1:0]  dmab_i = {addr[4], !addr[0]};

    // ---- clocks: the two bit rate generators (5.5, 8.3) ---------------------

    logic txcin_r, rxcin_r, cts_l, dcd_l, dsr_l, rxd_l;
    rc_sync u_txc (.clk, .rst, .tick(1'b1), .pin(txcin), .level(), .now(), .rise(txcin_r), .fall());
    rc_sync u_rxc (.clk, .rst, .tick(1'b1), .pin(rxcin), .level(), .now(), .rise(rxcin_r), .fall());
    rc_sync u_cts (.clk, .rst, .tick(clk_en), .pin(cts_n), .level(cts_l), .now(), .rise(), .fall());
    rc_sync u_dcd (.clk, .rst, .tick(clk_en), .pin(dcd_n), .level(dcd_l), .now(), .rise(), .fall());
    rc_sync u_dsr (.clk, .rst, .tick(clk_en), .pin(dsr_n), .level(dsr_l), .now(), .rise(), .fall());
    rc_sync u_rxd (.clk, .rst, .tick(clk_en), .pin(rxd),   .level(rxd_l), .now(), .rise(), .fall());

    // the pins are active low; the register bits positive-true (8.4.4)
    wire cts_act = !cts_l, dcd_act = !dcd_l, dsr_act = !dsr_l;

    function automatic logic clk_sel(input logic [2:0] s, input logic [4:0] t,
                                     input logic ext);
        case (s)
            3'd0: clk_sel = t[0];
            3'd1: clk_sel = t[1];
            3'd2: clk_sel = t[2];
            3'd3: clk_sel = t[3];
            3'd4: clk_sel = t[4];
            3'd6: clk_sel = ext;        // TXCIN / RXCIN, an n-times clock
            default: clk_sel = 1'b0;    // reserved; 7 (receive clock) is a gap
        endcase
    endfunction

    wire tx_src = clk_sel(tcor[7:5], ctick, txcin_r);
    wire rx_src = clk_sel(rcor[2:0], ctick, rxcin_r);

    // the two halves of a bit, (BPR+1) ticks in all; 1..255 (5.5)
    wire [7:0] tbpr1 = (tbpr == 8'd0) ? 8'd1 : tbpr;
    wire [7:0] rbpr1 = (rbpr == 8'd0) ? 8'd1 : rbpr;
    wire [8:0] tper  = {1'b0, tbpr1} + 9'd1;
    wire [8:0] rper  = {1'b0, rbpr1} + 9'd1;
    wire [7:0] th1 = tper[8:1], th2 = 8'(tper - {1'b0, tper[8:1]});
    wire [7:0] rh1 = rper[8:1];

    // ---- character format (COR1, COR3) --------------------------------------

    wire [3:0] nd   = 4'd5 + {2'b00, cor1[1:0]};       // COR1 Chl: 4..7 = 5..8 bits
    wire       pen  = cor1[6:5] != 2'b00;               // force or normal parity
    wire [3:0] nbits = 4'd1 + nd + {3'b000, pen};       // start, data, parity
    wire [2:0] stop_h = (cor3[2:0] == 3'd3) ? 3'd3 :    // 1.5
                        (cor3[2:0] == 3'd4) ? 3'd4 : 3'd2;
    wire [5:0] frame_h = {1'b0, nbits, 1'b0} + {3'b000, stop_h};  // half bits per character

    function automatic logic [7:0] dmask(input logic [7:0] d, input logic [3:0] n);
        dmask = d & ~(8'hff << n);
    endfunction
    // pm is COR1[7:5]: Parity (1 odd), ParM1, ParM0
    function automatic logic par_of(input logic [7:0] d, input logic [2:0] pm);
        // force: odd = 1, even = 0; normal: odd makes the ones odd (8.2.2)
        par_of = (pm[1:0] == 2'b01) ? pm[2] : (pm[2] ? !(^d) : ^d);
    endfunction
    // the frame LSB first: start bit, data, parity, then marking
    function automatic logic [10:0] mkframe(input logic [7:0] d, input logic [2:0] pm,
                                            input logic [3:0] n, input logic p);
        logic [7:0] m;
        logic [10:0] f;
        m = dmask(d, n);
        f = ~11'd0;
        f[0] = 1'b0;
        for (int i = 0; i < 8; i++)
            if (i < int'(n)) f[i + 1] = m[i];
        if (p) f[n + 1] = par_of(m, pm);
        mkframe = f;
    endfunction

    // ---- transmitter --------------------------------------------------------

    logic [7:0]  tf [16];
    logic [3:0]  thead;
    logic [4:0]  tcnt;
    logic        tnx_v;           // the holding register: a character or a command
    logic [1:0]  tnx_k;           // 0 char, 1 send break, 2 stop break, 3 delay
    logic [7:0]  tnx_d;
    logic [1:0]  esc;             // embedded command state: 0, after 00, after 00 82
    logic        nl_pend;         // ONLCR: the NL after its CR
    logic        tact;            // shift register busy
    logic [10:0] tsh;
    logic [5:0]  thl;             // half bits left in the character
    logic        tph;             // second half of a bit
    logic [7:0]  tsh_d;           // the character, for tx_char
    logic        brk, brk_off;    // line break, and a stop-break waiting
    logic [5:0]  brk_min;         // half bits of break left before it may stop
    logic [7:0]  ttr;             // the transmit timer (8.7.5), in ticks
    logic [7:0]  tbg_cnt;
    logic        tbg_ph;

    wire thalf = tx_src && tbg_cnt <= 8'd1;
    wire [7:0] tf_head = tf[thead];

    // a special character waits for the shift and holding registers (6.2.5)
    wire [2:0] sspc   = stcr[2:0];
    wire       spc_ok = sspc >= 3'd1 && sspc <= 3'd4;
    wire       spc_p  = stcr[3] && spc_ok;
    wire [7:0] spc_d  = (sspc == 3'd1) ? schr1 : (sspc == 3'd2) ? schr2 :
                        (sspc == 3'd3) ? schr3 : schr4;

    // FIFO to holding register: enabled, not flow controlled (6.2.1, 6.2.3)
    wire fetch_ok = tx_en && !tx_floff && (!cor2[1] || cts_act) && !spc_p;
    wire fetch    = fetch_ok && !tnx_v && (nl_pend || tcnt != 5'd0);
    wire etc      = cor2[5];

    // the holding register or a special character into the shift register
    wire sh_idle  = !tact || thl == 6'd1;                   // free at this half bit
    wire hold_go  = tnx_v && tx_en;
    wire waiting  = ttr != 8'd0 || brk_off;
    wire ld_char  = thalf && sh_idle && !waiting &&
                    ((hold_go && tnx_k == 2'd0) || (!hold_go && spc_p));
    wire ld_d_sel = hold_go && tnx_k == 2'd0;
    wire [7:0] ld_d = ld_d_sel ? tnx_d : spc_d;
    wire ld_cmd   = thalf && sh_idle && !waiting && hold_go && tnx_k != 2'd0;
    wire tdone    = thalf && tact && thl == 6'd1;
    wire ld_spc   = ld_char && !ld_d_sel;

    wire tx_line  = brk ? 1'b0 : (tact ? tsh[0] : 1'b1);

    wire txempty_c = tcnt == 5'd0 && !tnx_v && !tact && !nl_pend && esc == 2'd0 &&
                     ttr == 8'd0 && !brk && !spc_p;
    assign tx_space = 5'd16 - tcnt;
    wire   txdat_c  = tx_space > {1'b0, cor4[3:0]};
    assign tx_cond  = {txempty_c, txdat_c};
    assign tx_req   = (ier[0] && txdat_c) || (ier[1] && txempty_c);

    // ---- receiver -----------------------------------------------------------

    logic [7:0]  rf [16];
    logic [6:0]  rs [16];        // OE PE FE BRK SCdet[2:0]
    logic [3:0]  rhead;
    logic [4:0]  rcnt;
    logic [1:0]  rstate;         // 0 hunt, 1 in a character, 2 wait for mark
    logic [8:0]  rcnt_t;         // ticks to the next sample
    logic [3:0]  rbit;           // samples taken
    logic [10:0] rsh;
    logic        lnext_p;        // LNE: the next character is literal
    logic        brk_seen;       // a break exception, its end to be reported
    logic        tmo_data, tmo_exc;
    logic [15:0] rt_cnt;
    logic        rt_run;
    logic [1:0]  pq_n;           // characters waiting to enter the FIFO
    logic [7:0]  pq_d [3];
    logic [6:0]  pq_s;

    // the host's characters, as a line (the generator)
    logic        gact;
    logic [10:0] gsh;
    logic [5:0]  ghl;
    logic        gph;
    logic [7:0]  gbg_cnt;
    logic        gbg_ph;
    wire ghalf = rx_src && gbg_cnt <= 8'd1;

    wire gen_line = gact ? gsh[0] : 1'b1;
    wire ext_line = rxd_l && gen_line;
    wire rx_line  = tcor[1] ? tx_line : ext_line;           // TCOR LLM
    assign txd    = cor2[3] ? ext_line : tx_line;            // COR2 RLM

    wire rx_go   = rx_en && (!cor2[0] || dsr_act);           // COR2 DsrAE
    wire rsample = rx_src && rstate == 2'd1 && rcnt_t <= 9'd1;
    wire [3:0] rlast = nbits;                                // the stop bit's sample
    wire rdone   = rsample && rbit == rlast;

    // the character, its parity and its stop bit, from the samples
    // after this sample, sample j is at [10 - nbits + j]
    wire [10:0] rframe = {rx_line, rsh[10:1]};
    logic [7:0] rd_raw;
    logic       rpar, rpe, rfe, rbrk;
    always_comb begin
        // samples: [0] start .. [nd] last data, [nd+1] parity
        logic [10:0] fr;
        fr = rframe >> (4'd10 - rlast);
        rd_raw = '0;
        for (int i = 0; i < 8; i++)
            if (i < int'(nd)) rd_raw[i] = fr[i + 1];
        rpar = pen ? fr[nd + 1] : 1'b0;
        rpe  = pen && !cor1[4] && rpar != par_of(rd_raw, cor1[7:5]);   // COR1 Ignore
        rfe  = !rx_line;
        rbrk = rfe && rd_raw == 8'd0 && !rpar;
    end

    // async receive character processing (figure 15, COR3, COR6, COR7)
    logic [1:0] p_n;
    logic [7:0] p_d0, p_d1, p_d2;
    logic [6:0] p_s;
    logic       p_xon, p_xoff, p_any, p_lnext_set, p_lnext_clr, p_brk;
    always_comb begin
        logic [7:0] c, cm;
        p_n = 2'd0; p_d0 = '0; p_d1 = '0; p_d2 = '0; p_s = '0;
        p_xon = 1'b0; p_xoff = 1'b0; p_any = 1'b0;
        p_lnext_set = 1'b0; p_lnext_clr = 1'b0; p_brk = 1'b0;
        c  = cor7[7] ? {1'b0, rd_raw[6:0]} : rd_raw;         // IStrip
        cm = cor3[3] ? {1'b0, c[6:0]} : c;                   // special char I-strip
        if (rbrk) begin
            p_lnext_clr = 1'b1;
            case (cor6[4:3])                                 // IgnBrk, NBrkInt
                2'b01: begin p_n = 2'd1; end                 // a NULL, as data
                2'b11: ;                                     // discarded
                default: begin p_n = 2'd1; p_s = 7'b0001000; p_brk = 1'b1; end
            endcase
        end else if (rpe || rfe) begin
            p_lnext_clr = 1'b1;
            case (cor6[2:0])                                 // ParMrk, INPCK, ParInt
                3'b001: p_n = 2'd1;                          // a NULL, as data
                3'b010: begin p_n = 2'd1; p_d0 = rd_raw; end // the error ignored
                3'b011: ;                                    // discarded
                3'b101: begin p_n = 2'd3; p_d0 = 8'hff; p_d1 = 8'h00; p_d2 = rd_raw; end
                default: begin
                    p_n = 2'd1; p_d0 = rd_raw; p_s = {1'b0, rpe, rfe, 4'b0000};
                end
            endcase
        end else if (lnext_p) begin
            p_n = 2'd1; p_d0 = c; p_lnext_clr = 1'b1; p_any = 1'b1;
        end else if (cor7[6] && rd_raw == lnxt) begin
            p_n = 2'd1; p_d0 = c; p_lnext_set = 1'b1; p_any = 1'b1;
        end else if (cor3[4] && cm == schr1) begin           // SCDE: XON
            p_xon = cor2[6];
            if (!(cor2[6] && cor3[5])) begin p_n = 2'd1; p_d0 = c; p_s = 7'd1; end
        end else if (cor3[4] && cm == schr2) begin           // SCDE: XOFF
            p_xoff = cor2[6];
            if (!(cor2[6] && cor3[5])) begin p_n = 2'd1; p_d0 = c; p_s = 7'd2; end
        end else if (cor3[7] && cm == schr3) begin           // ESCDE
            p_n = 2'd1; p_d0 = c; p_s = 7'd3; p_any = 1'b1;
        end else if (cor3[7] && cm == schr4) begin
            p_n = 2'd1; p_d0 = c; p_s = 7'd4; p_any = 1'b1;
        end else if (cor3[6] && cm >= scrl && cm <= scrh) begin  // RngDE
            p_n = 2'd1; p_d0 = c; p_s = 7'd7; p_any = 1'b1;
        end else begin
            p_any = 1'b1;
            if (c == CR && cor6[7]) ;                        // IgnCR
            else if (c == CR && cor6[6]) begin p_n = 2'd1; p_d0 = NL; end   // ICRNL
            else if (c == NL && cor6[5]) begin p_n = 2'd1; p_d0 = CR; end   // INLCR
            else if (c == 8'hff && cor6[2:0] == 3'b101) begin
                p_n = 2'd2; p_d0 = 8'hff; p_d1 = 8'hff;      // FF doubled (ParMrk)
            end else begin p_n = 2'd1; p_d0 = c; end
        end
    end

    // FIFO contents seen by the chip
    wire [6:0] head_s = rs[rhead];
    assign rx_head_d  = rf[rhead];
    assign rx_head_st = {1'b0, head_s[2:0], head_s[6], head_s[5], head_s[4], head_s[3]};
    logic [4:0] good_run;
    logic       exc_any;
    always_comb begin
        logic stop;
        good_run = '0; exc_any = 1'b0; stop = 1'b0;
        for (int i = 0; i < 16; i++) begin
            if (5'(i) < rcnt) begin
                if (rs[4'(rhead + 4'(i))] != 7'd0) begin exc_any = 1'b1; stop = 1'b1; end
                else if (!stop) good_run = good_run + 5'd1;
            end
        end
    end
    assign rx_good_run = good_run;

    wire exc_head = rcnt != 5'd0 && head_s != 7'd0;
    wire good_rq  = rcnt != 5'd0 && !exc_head &&
                    (good_run > {1'b0, cor4[3:0]} || exc_any || tmo_data);
    assign rx_tmo = rcnt == 5'd0 && tmo_exc;
    assign rx_exc = exc_head || rx_tmo;
    assign rx_req = (ier[3] && (exc_head || good_rq)) || (ier[5] && rx_tmo);

    // ---- modem (8.4.4, COR4, COR5, IER Mdm) ---------------------------------

    logic [2:0] mprev, mchg;     // DSR CD CTS, positive-true
    wire  [2:0] mnow = {dsr_act, dcd_act, cts_act};
    wire  [2:0] m01  = ~mprev & mnow;      // pin one to zero: COR4 zd
    wire  [2:0] m10  = mprev & ~mnow;      // pin zero to one: COR5 od
    wire  [2:0] mdet = (m01 & cor4[7:5]) | (m10 & cor5[7:5]);
    assign mdm_misr = {mchg, 5'b00000};
    assign mdm_req  = ier[7] && mchg != 3'd0;

    wire rts_auto = cor2[2] && (tcnt != 5'd0 || tnx_v || tact);
    wire rts_act  = msvr_rts || rts_auto;
    wire dtr_act  = (cor5[3:0] != 4'd0) ? (rcnt <= {1'b0, cor5[3:0]}) : msvr_dtr;
    assign rts_n  = !rts_act;
    assign dtr_n  = !dtr_act;
    wire [7:0] msvr = {dsr_act, dcd_act, cts_act, dtrop, 2'b00, dtr_act, rts_act};

    // ---- commands (8.4.1) ---------------------------------------------------

    logic [$clog2(CMD_CLKS + 1)-1:0] ccr_t;
    wire ccr_go  = clk_en && ccr != 8'd0 && ccr_t == '0;
    wire m1      = ccr_go && !ccr[7];
    assign rst_all = m1 && ccr[4];
    wire c_clrch  = m1 && !ccr[4] && ccr[6];
    wire c_init   = m1 && !ccr[4] && ccr[5];
    wire c_enrx   = m1 && !ccr[4] && ccr[1];
    wire c_disrx  = m1 && !ccr[4] && ccr[0];
    wire c_entx   = m1 && !ccr[4] && ccr[3];
    wire c_distx  = m1 && !ccr[4] && ccr[2];
    wire c_clrt1  = ccr_go && ccr[7] && ccr[6];
    wire c_clrrcv = ccr_go && ccr[7] && ccr[4];
    wire rx_clear = c_clrch || c_clrrcv;

    // ---- the registers, written -------------------------------------------

    wire w = wr;
    always_ff @(posedge clk) begin
        if (rst) begin
            cmr <= 8'h02; cor1 <= '0; cor2 <= '0; cor3 <= '0; cor4 <= '0; cor5 <= '0;
            cor6 <= '0; cor7 <= '0; ier <= '0; livr <= '0; schr1 <= '0; schr2 <= '0;
            schr3 <= '0; schr4 <= '0; scrl <= '0; scrh <= '0; lnxt <= '0;
            licr <= {4'b0000, CH, 2'b00}; cpsr <= '0;
            tcor <= '0; tbpr <= 8'h81; rcor <= '0; rbpr <= 8'h81;
            stcr <= '0; ccr <= '0; ccr_t <= '0; rtpr <= '0; gt1 <= '0;
            msvr_rts <= 1'b0; msvr_dtr <= 1'b0; dtrop <= 1'b0;
            dmaw <= '0; dmab <= '0;
        end else begin
            if (w) case (addr)
                8'h07: cor7 <= wdata;
                8'h09: livr <= wdata;
                8'h10: cor1 <= wdata;
                8'h11: ier  <= wdata;
                8'h12: stcr <= wdata;
                8'h13: if (ccr == 8'd0) begin
                           ccr <= wdata;
                           ccr_t <= ($clog2(CMD_CLKS + 1))'(CMD_CLKS - 1);
                       end
                8'h14: cor5 <= wdata;
                8'h15: cor4 <= wdata;
                8'h16: cor3 <= wdata;
                8'h17: cor2 <= wdata;
                8'h18: cor6 <= wdata;
                8'h1b: cmr  <= wdata;
                8'h1c: schr4 <= wdata;
                8'h1d: schr3 <= wdata;
                8'h1e: schr2 <= wdata;
                8'h1f: schr1 <= wdata;
                8'h22: scrh <= wdata;
                8'h23: scrl <= wdata;
                8'h24: rtpr[15:8] <= wdata;
                8'h25: rtpr[7:0]  <= wdata;
                8'h26: licr <= wdata;
                8'h2a: gt1[15:8] <= wdata;
                8'h2b: gt1[7:0]  <= wdata;
                8'h2e: lnxt <= wdata;
                8'hc0: tcor <= wdata;
                8'hc3: tbpr <= wdata;
                8'hc8: rcor <= wdata;
                8'hcb: rbpr <= wdata;
                8'hd6: cpsr <= wdata;
                8'hde: msvr_rts <= wdata[0];
                8'hdf: begin msvr_dtr <= wdata[1]; dtrop <= wdata[4]; end
                default: ;
            endcase
            if (w && dma_w) begin
                if (addr[0]) dmaw[dmaw_i][7:0]  <= wdata;
                else         dmaw[dmaw_i][15:8] <= wdata;
            end
            if (w && dma_s) dmab[dmab_i] <= wdata;
            // a command runs CMD_CLKS CLK periods after it is written
            if (clk_en && ccr != 8'd0 && ccr_t != '0) ccr_t <= ccr_t - 1'b1;
            if (ccr_go) ccr <= '0;
            if (c_clrch) dmab <= '0;
            if (c_clrrcv) begin dmab[0] <= '0; dmab[1] <= '0; end
            if (c_clrt1) gt1 <= '0;
            // STCR: a special character is accepted when it is loaded; any
            // other command (abort, append complete: synchronous and DMA
            // only) is accepted at once and does nothing
            if (ld_spc) stcr <= '0;
            else if (clk_en && stcr != 8'd0 && !spc_p) stcr <= '0;
        end
    end

    // ---- transmitter, sequential ------------------------------------------

    always_ff @(posedge clk) begin
        tx_char_valid <= 1'b0;
        if (rst || c_clrch) begin
            for (int i = 0; i < 16; i++) tf[i] <= '0;
            thead <= '0; tcnt <= '0; tnx_v <= 1'b0; tnx_k <= '0; tnx_d <= '0;
            esc <= '0; nl_pend <= 1'b0; tact <= 1'b0; tsh <= '1; thl <= '0; tph <= 1'b0;
            tsh_d <= '0; brk <= 1'b0; brk_off <= 1'b0; brk_min <= '0; ttr <= '0;
            tbg_cnt <= '0; tbg_ph <= 1'b0; tx_char <= '0;
            // Clear Channel runs first, then the enables (8.4.1)
            tx_en <= !rst && c_entx && !c_distx;
            tx_floff <= 1'b0; tx_flon <= 1'b0;
            rx_floff <= 1'b0; rx_flon <= 1'b0;
        end else begin
            // the bit rate generator, in half bits
            if (tx_src) begin
                if (tbg_cnt <= 8'd1) begin
                    tbg_cnt <= tbg_ph ? th1 : th2;
                    tbg_ph  <= !tbg_ph;
                end else
                    tbg_cnt <= tbg_cnt - 8'd1;
            end

            // TDR into the FIFO
            if (tx_push && tcnt != 5'd16)
                tf[4'(thead + tcnt[3:0])] <= tx_data;

            // FIFO to holding register, with the embedded commands (COR2
            // ETC, table 13) and the CR/NL translation (COR7)
            if (fetch) begin
                if (nl_pend) begin
                    tnx_v <= 1'b1; tnx_k <= 2'd0; tnx_d <= NL; nl_pend <= 1'b0;
                end else begin
                    thead <= thead + 4'd1;
                    case (esc)
                        2'd1: begin
                            esc <= 2'd0;
                            case (tf_head)
                                8'h81:   begin tnx_v <= 1'b1; tnx_k <= 2'd1; end
                                8'h82:   esc <= 2'd2;
                                8'h83:   begin tnx_v <= 1'b1; tnx_k <= 2'd2; end
                                default: begin tnx_v <= 1'b1; tnx_k <= 2'd0; tnx_d <= tf_head; end
                            endcase
                        end
                        2'd2: begin
                            esc <= 2'd0; tnx_v <= 1'b1; tnx_k <= 2'd3; tnx_d <= tf_head;
                        end
                        default: begin
                            if (etc && tf_head == 8'h00) esc <= 2'd1;
                            else begin
                                tnx_v <= 1'b1; tnx_k <= 2'd0;
                                if (cor7[0] && tf_head == CR)      tnx_d <= NL;   // OCRNL
                                else if (cor7[1] && tf_head == NL) begin          // ONLCR
                                    tnx_d <= CR; nl_pend <= 1'b1;
                                end else tnx_d <= tf_head;
                            end
                        end
                    endcase
                end
            end

            // FIFO count: one in from TDR, one out to the holding register
            tcnt <= tcnt + ((tx_push && tcnt != 5'd16) ? 5'd1 : 5'd0)
                         - ((fetch && !nl_pend) ? 5'd1 : 5'd0);

            // the transmit timer counts down an inserted delay
            if (tmr_tick && ttr != 8'd0) ttr <= ttr - 8'd1;
            if (thalf && brk_min != 6'd0) brk_min <= brk_min - 6'd1;
            if (brk_off && brk_min == 6'd0) begin brk <= 1'b0; brk_off <= 1'b0; end

            // the shift register, a half bit at a time
            if (thalf && tact) begin
                thl <= thl - 6'd1;
                tph <= !tph;
                if (tph) tsh <= {1'b1, tsh[10:1]};
            end
            if (tdone) begin
                tact <= 1'b0;
                tx_char_valid <= 1'b1;
                tx_char <= tsh_d;
            end
            if (ld_char) begin
                tact  <= 1'b1;
                tsh   <= mkframe(ld_d, cor1[7:5], nd, pen);
                thl   <= frame_h;
                tph   <= 1'b0;
                tsh_d <= dmask(ld_d, nd);
                if (ld_d_sel) tnx_v <= 1'b0;
                tx_flon <= 1'b0;          // transmission has resumed
                if (ld_spc && sspc == 3'd2) begin rx_floff <= 1'b1; rx_flon <= 1'b0; end
                if (ld_spc && sspc == 3'd1) begin rx_flon <= 1'b1; rx_floff <= 1'b0; end
            end
            if (ld_cmd) begin
                tnx_v <= 1'b0;
                case (tnx_k)
                    2'd1: begin brk <= 1'b1; brk_min <= frame_h; end   // a character time
                    2'd2: brk_off <= 1'b1;
                    default: ttr <= tnx_d;
                endcase
            end

            // in-band flow control from the receiver (6.2.1)
            if (rdone && p_xoff) begin tx_floff <= 1'b1; tx_flon <= 1'b0; end
            else if (rdone && tx_floff && (p_xon || (cor2[7] && p_any))) begin
                tx_floff <= 1'b0; tx_flon <= 1'b1;
            end
            if (rdone && rx_flon && !p_xon && !p_xoff) rx_flon <= 1'b0;

            // CCR (8.4.1): enabling or disabling clears the flow states
            if (c_init) begin esc <= '0; nl_pend <= 1'b0; end
            if (c_init || c_entx || c_distx) begin tx_floff <= 1'b0; tx_flon <= 1'b0; end
            if (c_init || c_enrx || c_disrx || c_clrrcv) begin rx_floff <= 1'b0; rx_flon <= 1'b0; end
            if (c_entx)  tx_en <= 1'b1;
            if (c_distx) tx_en <= 1'b0;
        end
    end

    // ---- receiver, sequential ---------------------------------------------

    wire       push = pq_n != 2'd0;
    wire [3:0] tail = 4'(rhead + rcnt[3:0]);

    always_ff @(posedge clk) begin
        if (rst || rx_clear) begin
            for (int i = 0; i < 16; i++) begin rf[i] <= '0; rs[i] <= '0; end
            rhead <= '0; rcnt <= '0; rstate <= '0; rcnt_t <= '0; rbit <= '0; rsh <= '1;
            lnext_p <= 1'b0; brk_seen <= 1'b0; tmo_data <= 1'b0; tmo_exc <= 1'b0;
            rt_cnt <= '0; rt_run <= 1'b0; pq_n <= '0; pq_s <= '0;
            for (int i = 0; i < 3; i++) pq_d[i] <= '0;
            gact <= 1'b0; gsh <= '1; ghl <= '0; gph <= 1'b0; gbg_cnt <= '0; gbg_ph <= 1'b0;
            if (rst || c_clrch) rx_en <= !rst && c_enrx && !c_disrx;
        end else begin

            // the line, sampled in the middle of each bit
            if (rx_src) begin
                case (rstate)
                    2'd0: if (rx_go && !rx_line) begin
                              rstate <= 2'd1; rcnt_t <= {1'b0, rh1}; rbit <= '0;
                          end
                    2'd1: begin
                              if (rcnt_t <= 9'd1) begin
                                  rcnt_t <= rper;
                                  rsh <= rframe;
                                  rbit <= rbit + 4'd1;
                                  if (rbit == 4'd0 && rx_line) rstate <= 2'd0;  // false start
                                  else if (rdone) rstate <= rx_line ? 2'd0 : 2'd2;
                              end else
                                  rcnt_t <= rcnt_t - 9'd1;
                          end
                    default: if (rx_line) begin
                                 rstate <= 2'd0;
                                 // the end of a break (8.2.7, COR6)
                                 if (brk_seen && ier[5]) tmo_exc <= 1'b1;
                                 brk_seen <= 1'b0;
                             end
                endcase
            end
            if (!rx_en && rstate == 2'd1) rstate <= 2'd0;

            // a character complete: through the processing into the queue
            if (rdone) begin
                pq_n <= p_n;
                pq_d[0] <= p_d0; pq_d[1] <= p_d1; pq_d[2] <= p_d2;
                pq_s <= p_s;
                if (p_lnext_set) lnext_p <= 1'b1;
                if (p_lnext_clr) lnext_p <= 1'b0;
                if (p_brk) brk_seen <= 1'b1;
            end else if (push) begin
                pq_n <= pq_n - 2'd1;
                pq_d[0] <= pq_d[1]; pq_d[1] <= pq_d[2];
                pq_s <= '0;
            end

            // the FIFO: one in from the queue, one out to RDR
            if (push) begin
                if (rcnt == 5'd16 && !rx_pop)
                    rs[4'(rhead - 4'd1)] <= rs[4'(rhead - 4'd1)] | 7'b1000000;  // overrun
                else begin
                    rf[tail] <= pq_d[0];
                    rs[tail] <= pq_s;
                end
            end
            if (rx_pop && rcnt != 5'd0) rhead <= rhead + 4'd1;
            rcnt <= rcnt + ((push && (rcnt != 5'd16 || rx_pop)) ? 5'd1 : 5'd0)
                         - ((rx_pop && rcnt != 5'd0) ? 5'd1 : 5'd0);

            // the receive timeout timer (5.3.5, 8.7.2)
            if (push || rx_pop) begin
                rt_cnt <= rtpr;
                rt_run <= rtpr != 16'd0;
            end else if (rtpr == 16'd0) begin
                rt_run <= 1'b0;                  // RTPR 0 disables it (5.3.5)
            end else if (tmr_tick && rt_run) begin
                if (rt_cnt <= 16'd1) begin
                    rt_run <= 1'b0;
                    if (ier[5]) begin
                        if (rcnt != 5'd0) tmo_data <= 1'b1;
                        else if (rstate != 2'd1) tmo_exc <= 1'b1;
                    end
                end else
                    rt_cnt <= rt_cnt - 16'd1;
            end
            if (rcnt == 5'd0 && !push) tmo_data <= 1'b0;
            if (rx_eoi) tmo_data <= 1'b0;
            if (push || (rx_eoi && rx_eoi_tmo)) tmo_exc <= 1'b0;

            // the host's character, put on the line at the receive rate
            if (rx_char_valid && rx_char_ready) begin
                gact <= 1'b1;
                gsh  <= mkframe(rx_char, cor1[7:5], nd, pen);
                ghl  <= frame_h;
                gph  <= 1'b0;
                gbg_cnt <= rh1;
                gbg_ph  <= 1'b0;
            end else if (rx_src) begin
                if (gbg_cnt <= 8'd1) begin
                    gbg_cnt <= gbg_ph ? rh1 : 8'(rper - {1'b0, rh1});
                    gbg_ph  <= !gbg_ph;
                end else
                    gbg_cnt <= gbg_cnt - 8'd1;
                if (ghalf && gact) begin
                    ghl <= ghl - 6'd1;
                    gph <= !gph;
                    if (gph) gsh <= {1'b1, gsh[10:1]};
                    if (ghl == 6'd1) gact <= 1'b0;
                end
            end

            if (c_init) lnext_p <= 1'b0;
            if (c_enrx)  rx_en <= 1'b1;
            if (c_disrx) rx_en <= 1'b0;
        end
    end

    assign rx_char_ready = rx_en && !gact && rstate == 2'd0 && rxd_l && !tcor[1];

    // ---- modem, sequential --------------------------------------------------

    always_ff @(posedge clk) begin
        if (rst) begin
            mprev <= {dsr_act, dcd_act, cts_act};
            mchg <= '0;
        end else begin
            if (clk_en) mprev <= mnow;
            if (mdm_take) mchg <= '0;
            if (clk_en && ier[7]) mchg <= (mdm_take ? 3'd0 : mchg) | mdet;
        end
    end

    // ---- the registers, read ----------------------------------------------

    wire [7:0] csr = {rx_en, rx_floff, rx_flon, 1'b0, tx_en, tx_floff, tx_flon, 1'b0};
    assign livr_hi = livr[7:2];
    // RCOR bit 7 reads TLVal (the register bit is not kept); rsh[0] is the
    // sample that shifts out as the stop bit arrives
    wire unused = rcor[7] ^ rsh[0];
    always_comb begin
        case (addr)
            8'h07: rdata = cor7;
            8'h09: rdata = {livr[7:2], ctx_it_en ? ctx_it : livr[1:0]};
            8'h10: rdata = cor1;
            8'h11: rdata = ier;
            8'h12: rdata = stcr;
            8'h13: rdata = ccr;
            8'h14: rdata = cor5;
            8'h15: rdata = cor4;
            8'h16: rdata = cor3;
            8'h17: rdata = cor2;
            8'h18: rdata = cor6;
            8'h1a: rdata = csr;
            8'h1b: rdata = cmr;
            8'h1c: rdata = schr4;
            8'h1d: rdata = schr3;
            8'h1e: rdata = schr2;
            8'h1f: rdata = schr1;
            8'h22: rdata = scrh;
            8'h23: rdata = scrl;
            8'h24: rdata = rtpr[15:8];
            8'h25: rdata = rtpr[7:0];
            8'h26: rdata = licr;
            8'h29: rdata = ttr;
            8'h2a: rdata = gt1[15:8];
            8'h2b: rdata = gt1[7:0];
            8'h2e: rdata = lnxt;
            8'hc0: rdata = tcor;
            8'hc3: rdata = tbpr;
            8'hc8: rdata = {tx_line, rcor[6:0]};     // RCOR TLVal
            8'hcb: rdata = rbpr;
            8'hd6: rdata = cpsr;
            8'hde, 8'hdf: rdata = msvr;
            default: begin
                rdata = 8'h00;
                if (dma_w)      rdata = addr[0] ? dmaw[dmaw_i][7:0] : dmaw[dmaw_i][15:8];
                else if (dma_s) rdata = dmab[dmab_i];
            end
        endcase
    end

endmodule

`default_nettype wire
