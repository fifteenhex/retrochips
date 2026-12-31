// cd2401.sv - Cirrus Logic CL-CD2401 four-channel multi-protocol
// communications controller, asynchronous mode. Functional core.
//
// Four channels (cd2401_chan.sv), the global registers, the internal
// clocks, the timer prescaler, and the interrupt machinery: three request
// groups (modem/timer, transmit, receive), each with its own request line,
// priority interrupt level register and interrupt register (MIR, TIR,
// RIR), an acknowledge that enters a service context, a three-level
// context stack (STK) and the end-of-interrupt registers that leave it.
// Data sheet: Intel order number 227-04631-0 (2001), sections cited as
// numbers; doc/cd2401.md.
//
// THE HOST PORT. A register access is held on `req` (with `we`, `wide`,
// `addr`, `wdata`) until a one-clk `ack`. `addr` is the byte offset in the
// Motorola map (BYTESWAP low, 5.1.2: the even address is the high byte),
// which is the map the MVME167 PRG's table 1-11 gives. A byte access
// takes `wdata[7:0]` and returns `rdata[7:0]` (`rdata[15:8]` zero). A
// `wide` (16-bit) access at an even offset is the byte at `addr` in
// [15:8] and the byte at `addr`+1 in [7:0], done as those two byte
// accesses in that order, each with its own side effects; `wide` at an
// odd offset is a byte access. Timing: the access is made on the clk on
// which an idle port sees `req`, `ack` is high the following clk (a wide
// access: the clk after that), `rdata` is registered and holds until the
// next access, and the port ignores `req` on the `ack` clk, so a host
// lowers `req` when it sees `ack`. Side effects happen once per access.
//
// THE ACKNOWLEDGE PORT. `iack_req` with `iack_addr` (the value on A7..A0
// of the acknowledge cycle; A6..A0 are compared with the PILRs, 5.2.4)
// is answered the same way on `iack_ack`, with `iack_hit` set and the
// vector on `iack_vec` when the chip takes the acknowledge, and
// `iack_hit` clear when it does not (5.2.5.1: it passes the cycle on
// IACKOUT* and never asserts DTACK*; the board decides what an
// unanswered cycle does). A taken acknowledge enters the service context
// of its group and channel; the matching EOIR write leaves it.
//
// `irq_mdm`, `irq_tx`, `irq_rx` are IREQ1*, IREQ2*, IREQ3* as active-high
// levels (the pins are open drain, 5.2.4).
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module cd2401 #(
    parameter logic [7:0]  GFRCR_REV = 8'h0d,  // revision M (8.1.1)
    parameter int unsigned INIT_CLKS = 1024,   // CLK periods of the firmware initialisation
    parameter int unsigned CMD_CLKS  = 32      // CLK periods a CCR command takes
) (
    input  var logic            clk,
    input  var logic            rst,        // RESET*, synchronous, active high
    input  var logic            clk_en,     // one clk per CLK period

    // host register port
    input  var logic            req,
    input  var logic            we,
    input  var logic            wide,       // 16-bit access
    input  var logic [7:0]      addr,
    input  var logic [15:0]     wdata,
    output var logic            ack,
    output var logic [15:0]     rdata,

    // interrupt acknowledge
    input  var logic            iack_req,
    input  var logic [7:0]      iack_addr,
    output var logic            iack_ack,
    output var logic            iack_hit,   // 0: not answered (passed on IACKOUT*)
    output var logic [7:0]      iack_vec,

    // the DMA bus master (5.4): one cycle at a time, `dma_req` held until
    // `dma_ack` or `dma_err` (one clk) and low for a clk before the next. A
    // byte (`dma_sz` low) is right-justified in `dma_wdata`/`dma_rdata`; a
    // 16-bit word at an even `dma_addr` has the byte at `dma_addr` in [15:8]
    // and the byte at `dma_addr`+1 in [7:0].
    output var logic            dma_req,
    output var logic            dma_we,
    output var logic            dma_sz,
    output var logic [31:0]     dma_addr,
    output var logic [15:0]     dma_wdata,
    input  var logic            dma_ack,
    input  var logic            dma_err,
    input  var logic [15:0]     dma_rdata,

    output var logic            irq_mdm,    // IREQ1*
    output var logic            irq_tx,     // IREQ2*
    output var logic            irq_rx,     // IREQ3*

    // the four channels' lines
    input  var logic [3:0]      rxd,
    output var logic [3:0]      txd,
    input  var logic [3:0]      cts_n,
    input  var logic [3:0]      dcd_n,      // CD*
    input  var logic [3:0]      dsr_n,
    input  var logic [3:0]      txcin,
    input  var logic [3:0]      rxcin,
    output var logic [3:0]      rts_n,
    output var logic [3:0]      dtr_n,      // TXCOUT/DTR*

    // byte-level host side, per channel
    output var logic [3:0]      tx_char_valid,  // one clk: a character left TxD
    output var logic [3:0][7:0] tx_char,
    input  var logic [3:0]      rx_char_valid,  // offer a character...
    input  var logic [3:0][7:0] rx_char,
    output var logic [3:0]      rx_char_ready   // ...taken on a clk with both high
);

    // ---- reset, firmware initialisation (8.1.1, 7.1) ------------------------

    logic [3:0] rst_all;
    wire srst = rst || rst_all != 4'd0;      // a Reset All is a power-on reset

    localparam int IW = $clog2(INIT_CLKS + 1);
    logic [IW-1:0] init_cnt;
    logic [7:0]    gfrcr;

    // ---- internal clocks (5.5) and the timer prescaler (5.3.3, 8.7.1) -------

    logic [10:0] pre;
    logic [7:0]  tpr, tpr_cnt;
    wire  [4:0]  ctick = {clk_en && &pre[10:0], clk_en && &pre[8:0],
                          clk_en && &pre[6:0],  clk_en && &pre[4:0],
                          clk_en && &pre[2:0]};
    wire         tmr_tick = ctick[4] && tpr_cnt <= 8'd1;

    // ---- global registers --------------------------------------------------

    logic [1:0] car;
    logic [6:0] rpilr, tpilr, mpilr;
    logic [7:0] bercnt;

    // the three groups: request, active, end of interrupt, vector, channel
    logic       r_ren, r_ract, r_reoi, r_svc;  logic [1:0] r_vct, r_ch;
    logic       t_ren, t_ract, t_reoi, t_svc;  logic [1:0] t_ch;
    logic       m_ren, m_ract, m_reoi, m_svc;  logic [1:0] m_ch;
    logic [1:0] clvl, mlvl, tlvl;              // the stack (8.5.1.4)

    // what the services see
    logic [4:0] rfoc_s, tftc_s;
    logic [7:0] risrl_s, tisr_s, misr_s;
    logic       rtmo_s;

    wire in_rx  = clvl == 2'd3;
    wire in_tx  = clvl == 2'd2;
    wire in_mdm = clvl == 2'd1;
    wire [1:0] cur_ch = in_rx ? r_ch : in_tx ? t_ch : in_mdm ? m_ch : car;
    wire [1:0] cur_it = in_rx ? r_vct : in_tx ? 2'b10 : 2'b01;

    // ---- the channels --------------------------------------------------------

    logic [3:0]       c_wr, c_rx_pop, c_rx_eoi, c_tx_push, c_mdm_take;
    logic [3:0][7:0]  c_rdata, c_head_d, c_head_st, c_misr;
    logic [3:0][5:0]  c_livr;
    logic [3:0][4:0]  c_good_run, c_tx_space;
    logic [3:0][1:0]  c_tx_cond;
    logic [3:0]       c_rx_req, c_rx_exc, c_rx_tmo, c_tx_req, c_mdm_req;
    logic [7:0]       op_addr, op_wd;
    logic [3:0]       c_tx_eoi, c_tx_take, c_rx_take, c_dma_ev_rx, c_dma_ev_tx, c_ber_dec;
    logic [3:0]       c_rx_isdma, c_rx_b, c_want, c_mreq, c_mwe, c_msz, c_mack, c_merr, c_gnt;
    logic [3:0][7:0]  c_rx_dst, c_tx_dst;
    logic [3:0][31:0] c_maddr;
    logic [3:0][15:0] c_mwdata;
    logic [7:0]       risrh_s;
    logic             rk_exc, rk_dma, tk_dma;      // what the service in progress was
    logic             byte_dma;                    // DMR ByteDMA (8.6.1; EnSync is a gap)

    for (genvar c = 0; c < 4; c++) begin : g_ch
        cd2401_chan #(.CH(2'(c)), .CMD_CLKS(CMD_CLKS)) u_ch (
            .clk, .rst(srst), .clk_en, .ctick, .tmr_tick,
            .wr(c_wr[c]), .addr(op_addr), .wdata(op_wd), .rdata(c_rdata[c]),
            .ctx_it_en(clvl != 2'd0), .ctx_it(cur_it),
            .rx_pop(c_rx_pop[c]), .rx_eoi(c_rx_eoi[c]), .rx_eoi_tmo(rtmo_s),
            .rx_eoi_exc(rk_exc), .rx_eoi_dma(rk_dma), .eoi_val(op_wd),
            .tx_eoi(c_tx_eoi[c]), .tx_eoi_dma(tk_dma),
            .tx_push(c_tx_push[c]), .tx_data(op_wd), .mdm_take(c_mdm_take[c]),
            .rx_req(c_rx_req[c]), .rx_exc(c_rx_exc[c]), .rx_tmo(c_rx_tmo[c]),
            .rx_head_d(c_head_d[c]), .rx_head_st(c_head_st[c]),
            .rx_good_run(c_good_run[c]),
            .tx_req(c_tx_req[c]), .tx_space(c_tx_space[c]), .tx_cond(c_tx_cond[c]),
            .tx_take(c_tx_take[c]), .tx_dma_ev(c_dma_ev_tx[c]), .tx_dma_st(c_tx_dst[c]),
            .rx_take(c_rx_take[c]), .rx_dma_ev(c_dma_ev_rx[c]), .rx_dma_st(c_rx_dst[c]),
            .rx_isdma(c_rx_isdma[c]), .rx_cur_b(c_rx_b[c]),
            .byte_dma, .bercnt, .ber_dec(c_ber_dec[c]),
            .m_want(c_want[c]), .m_gnt(c_gnt[c]), .m_req(c_mreq[c]), .m_we(c_mwe[c]),
            .m_sz(c_msz[c]), .m_addr(c_maddr[c]), .m_wdata(c_mwdata[c]),
            .m_ack(c_mack[c]), .m_err(c_merr[c]), .m_rdata(dma_rdata),
            .mdm_req(c_mdm_req[c]), .mdm_misr(c_misr[c]), .livr_hi(c_livr[c]),
            .rst_all(rst_all[c]),
            .rxd(rxd[c]), .txd(txd[c]), .cts_n(cts_n[c]), .dcd_n(dcd_n[c]),
            .dsr_n(dsr_n[c]), .txcin(txcin[c]), .rxcin(rxcin[c]),
            .rts_n(rts_n[c]), .dtr_n(dtr_n[c]),
            .tx_char_valid(tx_char_valid[c]), .tx_char(tx_char[c]),
            .rx_char_valid(rx_char_valid[c]), .rx_char(rx_char[c]),
            .rx_char_ready(rx_char_ready[c]));
    end

    // the bus: a channel that wants it gets it, round robin, for one burst
    // (5.4.1: the chip owns the bus for a channel and a direction, then lets go)
    logic       arb_v;
    logic [1:0] arb_ch;
    always_ff @(posedge clk) begin
        if (srst) begin arb_v <= 1'b0; arb_ch <= 2'd3; end
        else if (arb_v) begin
            if (!c_want[arb_ch]) arb_v <= 1'b0;
        end else if (c_want != 4'd0) begin
            arb_v <= 1'b1;
            if (c_want[arb_ch + 2'd1])      arb_ch <= arb_ch + 2'd1;
            else if (c_want[arb_ch + 2'd2]) arb_ch <= arb_ch + 2'd2;
            else if (c_want[arb_ch + 2'd3]) arb_ch <= arb_ch + 2'd3;
            else                          arb_ch <= arb_ch;
        end
    end
    always_comb begin
        for (int c = 0; c < 4; c++) begin
            c_gnt[c]  = arb_v && arb_ch == 2'(c);
            c_mack[c] = c_gnt[c] && dma_ack;
            c_merr[c] = c_gnt[c] && dma_err;
        end
    end
    assign dma_req   = arb_v && c_mreq[arb_ch];
    assign dma_we    = c_mwe[arb_ch];
    assign dma_sz    = c_msz[arb_ch];
    assign dma_addr  = c_maddr[arb_ch];
    assign dma_wdata = c_mwdata[arb_ch];

    // the lowest-numbered requesting channel of each group
    // (only used when one of them requests, so channel 3 needs no test)
    function automatic logic [1:0] first(input logic [2:0] v);
        first = v[0] ? 2'd0 : v[1] ? 2'd1 : v[2] ? 2'd2 : 2'd3;
    endfunction
    // A7 takes no part in the acknowledge (5.2.4)
    wire unused = iack_addr[7];
    wire [1:0] r_win = first(c_rx_req[2:0]);
    wire [1:0] t_win = first(c_tx_req[2:0]);
    wire [1:0] m_win = first(c_mdm_req[2:0]);

    // ---- the host port and the acknowledge port ----------------------------

    logic [1:0] st;                  // 0 idle, 1 second byte of a word, 2 ack
    wire  word    = wide && !addr[0];
    wire  do_iack = st == 2'd0 && iack_req;
    wire  op      = (st == 2'd0 && req && !iack_req) || st == 2'd1;
    assign op_addr = (st == 2'd1) ? {addr[7:1], 1'b1} : addr;
    assign op_wd   = (st == 2'd1 || !word) ? wdata[7:0] : wdata[15:8];
    wire  op_wr   = op && we;
    wire  op_rd   = op && !we;

    logic is_glob;
    always_comb begin
        case (op_addr)
            8'h30, 8'h80, 8'h81, 8'h84, 8'h85, 8'h86, 8'h88, 8'h89, 8'h8a, 8'h8b,
            8'h8e, 8'hda, 8'he0, 8'he1, 8'he2, 8'he3, 8'hec, 8'hed, 8'hee, 8'hef,
            8'hf6, 8'hf8: is_glob = 1'b1;
            default:      is_glob = 1'b0;
        endcase
    end

    wire rdr_rd   = op_rd && op_addr == 8'hf8 && in_rx && rfoc_s != 5'd0;
    wire tdr_wr   = op_wr && op_addr == 8'hf8 && in_tx && tftc_s != 5'd0;
    wire reoi     = op_wr && op_addr == 8'h84 && in_rx;
    wire teoi     = op_wr && op_addr == 8'h85 && in_tx;
    wire meoi     = op_wr && op_addr == 8'h86 && in_mdm;
    wire pop_stk  = reoi || teoi || meoi;

    always_comb begin
        for (int c = 0; c < 4; c++) begin
            c_wr[c]       = op_wr && !is_glob && cur_ch == 2'(c);
            c_rx_pop[c]   = rdr_rd && r_ch == 2'(c);
            c_rx_eoi[c]   = reoi && r_ch == 2'(c);
            c_tx_eoi[c]   = teoi && t_ch == 2'(c);

            c_tx_push[c]  = tdr_wr && t_ch == 2'(c);
        end
    end

    wire [7:0] stk  = {clvl[1], mlvl[1], tlvl[1], 2'b00, tlvl[0], mlvl[0], clvl[0]};
    wire [7:0] rir  = {r_ren, r_ract, r_reoi, 1'b0, r_vct, r_ch};
    wire [7:0] tir  = {t_ren, t_ract, t_reoi, 1'b0, (t_ren || t_ract) ? 2'b10 : 2'b00, t_ch};
    wire [7:0] mir  = {m_ren, m_ract, m_reoi, 1'b0, (m_ren || m_ract) ? 2'b01 : 2'b00, m_ch};

    logic [7:0] rd_b;
    always_comb begin
        case (op_addr)
            8'h30: rd_b = in_rx ? {3'b000, rfoc_s} : 8'h00;
            8'h80: rd_b = in_tx ? {3'b000, tftc_s} : 8'h00;
            8'h81: rd_b = gfrcr;
            8'h88: rd_b = in_rx ? risrh_s : 8'h00;
            8'h89: rd_b = in_rx ? risrl_s : 8'h00;
            8'h8a: rd_b = in_tx ? tisr_s : 8'h00;
            8'h8b: rd_b = in_mdm ? misr_s : 8'h00;
            8'h8e: rd_b = bercnt;
            8'hda: rd_b = tpr;
            8'he0: rd_b = {1'b0, tpilr};
            8'he1: rd_b = {1'b0, rpilr};
            8'he2: rd_b = stk;
            8'he3: rd_b = {1'b0, mpilr};
            8'hec: rd_b = tir;
            8'hed: rd_b = rir;
            8'hee: rd_b = {6'b000000, car};
            8'hef: rd_b = mir;
            8'hf8: rd_b = rdr_rd ? c_head_d[r_ch] : 8'h00;
            default: rd_b = is_glob ? 8'h00 : c_rdata[cur_ch];   // 84-86, 88, F6 read 0
        endcase
    end

    // the acknowledge (5.2.4, 5.2.5.1): A6..A0 against each PILR; with
    // several matching, receive before transmit before modem (5.2.4.1)
    wire [6:0] lvl   = iack_addr[6:0];
    wire hit_r = r_ren && lvl == rpilr;
    wire hit_t = t_ren && lvl == tpilr;
    wire hit_m = m_ren && lvl == mpilr;
    wire ack_r = do_iack && hit_r;
    wire ack_t = do_iack && hit_t && !hit_r;
    wire ack_m = do_iack && hit_m && !hit_r && !hit_t;
    wire [1:0] ack_lvl = ack_r ? 2'd3 : ack_t ? 2'd2 : 2'd1;
    wire [7:0] vec = ack_r ? {c_livr[r_ch], r_vct} :
                     ack_t ? {c_livr[t_ch], 2'b10} : {c_livr[m_ch], 2'b01};

    always_comb begin
        for (int c = 0; c < 4; c++) begin
            c_mdm_take[c] = ack_m && m_ch == 2'(c);
            c_tx_take[c]  = ack_t && t_ch == 2'(c);
            c_rx_take[c]  = ack_r && r_ch == 2'(c);
        end
    end

    always_ff @(posedge clk) begin
        if (srst) begin
            pre <= '0; tpr <= 8'hff; tpr_cnt <= 8'hff;
            car <= 2'd3; rpilr <= '0; tpilr <= '0; mpilr <= '0; bercnt <= '0;
            init_cnt <= IW'(INIT_CLKS); gfrcr <= 8'h00;
            r_ren <= 1'b0; r_ract <= 1'b0; r_reoi <= 1'b0; r_svc <= 1'b0; r_vct <= '0; r_ch <= '0;
            t_ren <= 1'b0; t_ract <= 1'b0; t_reoi <= 1'b0; t_svc <= 1'b0; t_ch <= '0;
            m_ren <= 1'b0; m_ract <= 1'b0; m_reoi <= 1'b0; m_svc <= 1'b0; m_ch <= '0;
            clvl <= '0; mlvl <= '0; tlvl <= '0;
            rfoc_s <= '0; tftc_s <= '0; risrl_s <= '0; tisr_s <= '0; misr_s <= '0; rtmo_s <= 1'b0;
            risrh_s <= '0; rk_exc <= 1'b0; rk_dma <= 1'b0; tk_dma <= 1'b0; byte_dma <= 1'b0;
        end else begin
            if (clk_en) pre <= pre + 11'd1;
            if (ctick[4]) tpr_cnt <= (tpr_cnt <= 8'd1) ? tpr : tpr_cnt - 8'd1;
            if (op_wr && op_addr == 8'hda) tpr_cnt <= op_wd;   // a new period at once
            if (clk_en && init_cnt != '0) begin
                init_cnt <= init_cnt - 1'b1;
                if (init_cnt == IW'(1)) gfrcr <= GFRCR_REV;
            end

            // global register writes
            if (op_wr) case (op_addr)
                8'h81: gfrcr  <= op_wd;
                8'h8e: bercnt <= op_wd;
                8'hf6: byte_dma <= op_wd[3];
                8'hda: tpr    <= op_wd;
                8'he0: tpilr  <= op_wd[6:0];
                8'he1: rpilr  <= op_wd[6:0];
                8'he3: mpilr  <= op_wd[6:0];
                8'hee: car    <= op_wd[1:0];
                default: ;
            endcase

            // a bus error retry uses up one count (8.6.2)
            if (|c_ber_dec && bercnt != 8'd0 && !(op_wr && op_addr == 8'h8e)) bercnt <= bercnt - 8'd1;

            // the virtual registers count what the service has moved
            if (rdr_rd) rfoc_s <= rfoc_s - 5'd1;
            if (tdr_wr) tftc_s <= tftc_s - 5'd1;

            // the stack: an acknowledge pushes, an end of interrupt pops
            if (ack_r || ack_t || ack_m) begin
                clvl <= ack_lvl; mlvl <= clvl; tlvl <= mlvl;
            end else if (pop_stk) begin
                clvl <= mlvl; mlvl <= tlvl; tlvl <= '0;
            end

            // receive group (8.5.2.2)
            if (ack_r) begin
                r_ren <= 1'b0; r_svc <= 1'b1;
                rk_exc <= 1'b0; rk_dma <= 1'b0;
                // RISRh (DMA mode): the buffer and what happened to it
                risrh_s <= !c_rx_isdma[r_ch] ? 8'h00 :
                           c_dma_ev_rx[r_ch] ? c_rx_dst[r_ch] : {4'b0000, c_rx_b[r_ch], 3'b000};
                if (c_dma_ev_rx[r_ch]) begin
                    rfoc_s <= 5'd0; risrl_s <= 8'h00; rtmo_s <= 1'b0; rk_dma <= 1'b1;
                end else if (r_vct == 2'b11) begin
                    rfoc_s <= c_good_run[r_ch]; risrl_s <= 8'h00; rtmo_s <= 1'b0;
                end else if (c_rx_tmo[r_ch]) begin
                    rfoc_s <= 5'd0; risrl_s <= 8'h80; rtmo_s <= 1'b1;   // RISRl Timeout
                end else begin
                    rfoc_s <= 5'd1; risrl_s <= c_head_st[r_ch]; rtmo_s <= 1'b0; rk_exc <= 1'b1;
                end
            end else if (reoi) begin
                r_svc <= 1'b0; r_ract <= 1'b0; r_reoi <= 1'b1;
            end else if (!r_svc) begin
                r_ren <= c_rx_req != 4'd0; r_ract <= c_rx_req != 4'd0;
                if (c_rx_req != 4'd0) begin
                    r_reoi <= 1'b0; r_ch <= r_win;
                    r_vct <= c_rx_exc[r_win] ? 2'b00 : 2'b11;
                end
            end

            // transmit group (8.5.3.2)
            if (ack_t) begin
                t_ren <= 1'b0; t_svc <= 1'b1;
                tftc_s <= c_tx_space[t_ch];
                // a DMA event (end of buffer, bus error) or the plain TxMpty/TxDat
                tisr_s <= c_dma_ev_tx[t_ch] ? {c_tx_dst[t_ch][7:3], 3'b000} : {6'b000000, c_tx_cond[t_ch]};
                tk_dma <= c_dma_ev_tx[t_ch];
            end else if (teoi) begin
                t_svc <= 1'b0; t_ract <= 1'b0; t_reoi <= 1'b1;
            end else if (!t_svc) begin
                t_ren <= c_tx_req != 4'd0; t_ract <= c_tx_req != 4'd0;
                if (c_tx_req != 4'd0) begin t_reoi <= 1'b0; t_ch <= t_win; end
            end

            // modem group (8.5.4.2)
            if (ack_m) begin
                m_ren <= 1'b0; m_svc <= 1'b1;
                misr_s <= c_misr[m_ch];
            end else if (meoi) begin
                m_svc <= 1'b0; m_ract <= 1'b0; m_reoi <= 1'b1;
            end else if (!m_svc) begin
                m_ren <= c_mdm_req != 4'd0; m_ract <= c_mdm_req != 4'd0;
                if (c_mdm_req != 4'd0) begin m_reoi <= 1'b0; m_ch <= m_win; end
            end
        end
    end

    // the ports' handshake
    always_ff @(posedge clk) begin
        if (rst) begin
            st <= 2'd0; ack <= 1'b0; rdata <= '0;
            iack_ack <= 1'b0; iack_hit <= 1'b0; iack_vec <= '0;
        end else begin
            ack <= 1'b0; iack_ack <= 1'b0;
            case (st)
                2'd0: if (iack_req) begin
                          iack_ack <= 1'b1;
                          iack_hit <= ack_r || ack_t || ack_m;
                          iack_vec <= (ack_r || ack_t || ack_m) ? vec : 8'h00;
                          st <= 2'd2;
                      end else if (req) begin
                          if (word) begin rdata[15:8] <= rd_b; st <= 2'd1; end
                          else begin rdata <= {8'h00, rd_b}; ack <= 1'b1; st <= 2'd2; end
                      end
                2'd1: begin rdata[7:0] <= rd_b; ack <= 1'b1; st <= 2'd2; end
                default: st <= 2'd0;
            endcase
        end
    end

    assign irq_rx  = r_ren;
    assign irq_tx  = t_ren;
    assign irq_mdm = m_ren;

endmodule

`default_nettype wire
