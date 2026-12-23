#!/usr/bin/env bash
# mutants-cd2401.sh - put CD2401 defects back; tb_cd2401 must fail on each.
#
# The defects a model of this part is likely to grow: a bit rate one
# source clock out or on the wrong prescaler tap, a half bit rounded the
# same way twice, the character format (length, parity sense, forced
# parity, stop lengths, bit order) wrong, the FIFO threshold compared
# with >= instead of >, TxEmpty before the line is idle, an overrun
# flagged on the wrong character, the receiver sampling at the edge
# instead of the middle, the status bits of RISRl in the wrong places,
# the COR6/COR7 actions swapped, the special character codes off by one,
# flow control ignoring XON or IXM, the modem change directions crossed,
# the CCR clearing early or its command order reversed, the acknowledge
# comparing A7 or ignoring the PILR, the group priorities reversed, the
# stack pushing in the wrong order, CAR used inside a service, and the
# virtual registers readable outside one. Each is a one-line edit.
#
# Every edit must match (an edit that matches nothing is BROKEN, see
# tb/mutlib.sh).
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=cd2401
MUT_TB=tb/tb_cd2401.cpp
MUT_SRC="common/rc_sync.sv cd2401/cd2401_chan.sv cd2401/cd2401.sv"
MUT_INC="common cd2401"
C=cd2401/cd2401_chan.sv
T=cd2401/cd2401.sv
mut_init

# ---- clocks and the character format ----------------------------------
mutate "Clk1 taken from the CLK/8 tap" $C '
s = s.replace("""3\x27d1: clk_sel = t[1];""", """3\x27d1: clk_sel = t[0];""", 1)'
mutate "Clk3 taken from the CLK/2048 tap" $C '
s = s.replace("""3\x27d3: clk_sel = t[3];""", """3\x27d3: clk_sel = t[4];""", 1)'
mutate "external clock never ticks" $C '
s = s.replace("""3\x27d6: clk_sel = ext;""", """3\x27d6: clk_sel = 1\x27b0;""", 1)'
mutate "a CCR write while one is pending replaces it" $C '
s = s.replace("""8\x27h13: if (ccr == 8\x27d0) begin""", """8\x27h13: begin""", 1)'
mutate "prescaler CLK/32 tap is CLK/16" $T '
s = s.replace("""clk_en && &pre[6:0],  clk_en && &pre[4:0],""", """clk_en && &pre[6:0],  clk_en && &pre[3:0],""", 1)'
mutate "bit is BPR source clocks, not BPR+1" $C '
s = s.replace("""wire [8:0] tper  = {1\x27b0, tbpr1} + 9\x27d1;""", """wire [8:0] tper  = {1\x27b0, tbpr1};""", 1)'
mutate "receive bit is BPR+2 clocks" $C '
s = s.replace("""wire [8:0] rper  = {1\x27b0, rbpr1} + 9\x27d1;""", """wire [8:0] rper  = {1\x27b0, rbpr1} + 9\x27d2;""", 1)'
mutate "the two half bits both rounded down" $C '
s = s.replace("""th2 = 8\x27(tper - {1\x27b0, tper[8:1]});""", """th2 = tper[8:1];""", 1)'
mutate "Chl decoded as 4..7 = 4..7 bits" $C '
s = s.replace("""wire [3:0] nd   = 4\x27d5 + {2\x27b00, cor1[1:0]};""", """wire [3:0] nd   = 4\x27d4 + {2\x27b00, cor1[1:0]};""", 1)'
mutate "1.5 stop bits sent as two" $C '
s = s.replace("""wire [2:0] stop_h = (cor3[2:0] == 3\x27d3) ? 3\x27d3 :""", """wire [2:0] stop_h = (cor3[2:0] == 3\x27d3) ? 3\x27d4 :""", 1)'
mutate "two stop bits sent as one" $C '
s = s.replace("""(cor3[2:0] == 3\x27d4) ? 3\x27d4 : 3\x27d2;""", """(cor3[2:0] == 3\x27d4) ? 3\x27d2 : 3\x27d2;""", 1)'
mutate "normal parity sense inverted" $C '
s = s.replace("""(pm[2] ? !(^d) : ^d);""", """(pm[2] ? ^d : !(^d));""", 1)'
mutate "forced parity ignores the Parity bit" $C '
s = s.replace("""par_of = (pm[1:0] == 2\x27b01) ? pm[2] :""", """par_of = (pm[1:0] == 2\x27b01) ? 1\x27b1 :""", 1)'
mutate "data sent MSB first" $C '
s = s.replace("""if (i < int\x27(n)) f[i + 1] = m[i];""", """if (i < int\x27(n)) f[i + 1] = m[int\x27(n) - 1 - i];""", 1)'
mutate "COR1 Ignore not honoured" $C '
s = s.replace("""rpe  = pen && !cor1[4] && rpar""", """rpe  = pen && rpar""", 1)'

# ---- transmitter --------------------------------------------------------
mutate "TxD request at space >= threshold" $C '
s = s.replace("""wire   txdat_c  = tx_space > {1\x27b0, cor4[3:0]};""", """wire   txdat_c  = tx_space >= {1\x27b0, cor4[3:0]};""", 1)'
mutate "TxEmpty with the shift register still busy" $C '
s = s.replace("""wire txempty_c = tcnt == 5\x27d0 && !tnx_v && !tact && !nl_pend""", """wire txempty_c = tcnt == 5\x27d0 && !tnx_v && !nl_pend""", 1)'
mutate "TxMpty enable bit is IER bit 2" $C '
s = s.replace("""(ier[1] && txempty_c)""", """(ier[2] && txempty_c)""", 1)'
mutate "no holding register: a char waits for the shifter to finish" $C '
s = s.replace("""wire sh_idle  = !tact || thl == 6\x27d1;""", """wire sh_idle  = !tact;""", 1)'
mutate "transmitter disabled still sends" $C '
s = s.replace("""wire hold_go  = tnx_v && tx_en;""", """wire hold_go  = tnx_v;""", 1)'
mutate "special character waits on the transmitter enable" $C '
s = s.replace("""((hold_go && tnx_k == 2\x27d0) || (!hold_go && spc_p));""", """((hold_go && tnx_k == 2\x27d0) || (!hold_go && spc_p && tx_en));""", 1)'
mutate "STCR cleared at once, before the special char goes" $C '
s = s.replace("""else if (clk_en && stcr != 8\x27d0 && !spc_p) stcr <= \x270;""", """else if (clk_en && stcr != 8\x27d0) stcr <= \x270;""", 1)'
mutate "special character 3 sends SCHR4" $C '
s = s.replace("""(sspc == 3\x27d3) ? schr3 : schr4;""", """(sspc == 3\x27d3) ? schr4 : schr4;""", 1)'
mutate "XOFF ignored by the fetch" $C '
s = s.replace("""wire fetch_ok = tx_en && !tx_floff && (!cor2[1] || cts_act) && !spc_p;""", """wire fetch_ok = tx_en && (!cor2[1] || cts_act) && !spc_p;""", 1)'
mutate "CtsAE ignored" $C '
s = s.replace("""wire fetch_ok = tx_en && !tx_floff && (!cor2[1] || cts_act) && !spc_p;""", """wire fetch_ok = tx_en && !tx_floff && !spc_p;""", 1)'
mutate "ETC: send break ignored" $C '
s = s.replace("""8\x27h81:   begin tnx_v <= 1\x27b1; tnx_k <= 2\x27d1; end""", """8\x27h81:   ;""", 1)'
mutate "ETC: the escape is data even with ETC set" $C '
s = s.replace("""if (etc && tf_head == 8\x27h00) esc <= 2\x27d1;""", """if (1\x27b0) esc <= 2\x27d1;""", 1)'
mutate "break shorter than a character time" $C '
s = s.replace("""2\x27d1: begin brk <= 1\x27b1; brk_min <= frame_h; end""", """2\x27d1: begin brk <= 1\x27b1; brk_min <= 6\x27d2; end""", 1)'
mutate "inserted delay ignored" $C '
s = s.replace("""wire waiting  = ttr != 8\x27d0 || brk_off;""", """wire waiting  = brk_off;""", 1)'
mutate "ONLCR sends NL only" $C '
s = s.replace("""tnx_d <= CR; nl_pend <= 1\x27b1;""", """tnx_d <= NL;""", 1)'
mutate "OCRNL ignored" $C '
s = s.replace("""if (cor7[0] && tf_head == CR)      tnx_d <= NL;""", """if (1\x27b0)      tnx_d <= NL;""", 1)'
mutate "tx_char_valid when the stop bit starts" $C '
s = s.replace("""wire tdone    = thalf && tact && thl == 6\x27d1;""", """wire tdone    = thalf && tact && thl == 6\x27d3;""", 1)'
mutate "RtsAO ignored" $C '
s = s.replace("""wire rts_act  = msvr_rts || rts_auto;""", """wire rts_act  = msvr_rts;""", 1)'

# ---- receiver -----------------------------------------------------------
mutate "receiver samples at the edge, not mid bit" $C '
s = s.replace("""rstate <= 2\x27d1; rcnt_t <= {1\x27b0, rh1}; rbit <= \x270;""", """rstate <= 2\x27d1; rcnt_t <= 9\x27d1; rbit <= \x270;""", 1)'
mutate "no false start check" $C '
s = s.replace("""if (rbit == 4\x27d0 && rx_line) rstate <= 2\x27d0;  // false start""", """if (1\x27b0) rstate <= 2\x27d0;""", 1)'
mutate "framing error not detected" $C '
s = s.replace("""rfe  = !rx_line;""", """rfe  = 1\x27b0;""", 1)'
mutate "break needs only the stop bit low" $C '
s = s.replace("""rbrk = rfe && rd_raw == 8\x27d0 && !rpar;""", """rbrk = rfe;""", 1)'
mutate "FIFO threshold compared with >=" $C '
s = s.replace("""(good_run > {1\x27b0, cor4[3:0]} || exc_any || tmo_data);""", """(good_run >= {1\x27b0, cor4[3:0]} || exc_any || tmo_data);""", 1)'
mutate "good data below the threshold not delivered before an exception" $C '
s = s.replace("""(good_run > {1\x27b0, cor4[3:0]} || exc_any || tmo_data);""", """(good_run > {1\x27b0, cor4[3:0]} || tmo_data);""", 1)'
mutate "overrun flagged on the oldest character" $C '
s = s.replace("""rs[4\x27(rhead - 4\x27d1)] <= rs[4\x27(rhead - 4\x27d1)] | 7\x27b1000000;""", """rs[rhead] <= rs[rhead] | 7\x27b1000000;""", 1)'
mutate "FIFO 15 deep" $C '
s = s.replace("""if (rcnt == 5\x27d16 && !rx_pop)""", """if (rcnt >= 5\x27d15 && !rx_pop)""", 1)'
mutate "RISRl PE and FE swapped" $C '
s = s.replace("""head_s[6], head_s[5], head_s[4], head_s[3]};""", """head_s[6], head_s[4], head_s[5], head_s[3]};""", 1)'
mutate "receiver runs while disabled" $C '
s = s.replace("""wire rx_go   = rx_en && (!cor2[0] || dsr_act);""", """wire rx_go   = (!cor2[0] || dsr_act);""", 1)
s = s.replace("""if (!rx_en && rstate == 2\x27d1) rstate <= 2\x27d0;""", """""", 1)'
mutate "DsrAE ignored" $C '
s = s.replace("""wire rx_go   = rx_en && (!cor2[0] || dsr_act);""", """wire rx_go   = rx_en;""", 1)'
mutate "break to NULL becomes discard" $C '
s = s.replace("""2\x27b01: begin p_n = 2\x27d1; end                 // a NULL, as data""", """2\x27b01: ;""", 1)'
mutate "parity error to NULL keeps the character" $C '
s = s.replace("""3\x27b001: p_n = 2\x27d1;                          // a NULL, as data""", """3\x27b001: begin p_n = 2\x27d1; p_d0 = rd_raw; end""", 1)'
mutate "ParMrk sequence without the 00" $C '
s = s.replace("""p_n = 2\x27d3; p_d0 = 8\x27hff; p_d1 = 8\x27h00; p_d2 = rd_raw;""", """p_n = 2\x27d2; p_d0 = 8\x27hff; p_d1 = rd_raw;""", 1)'
mutate "xFF not doubled with ParMrk" $C '
s = s.replace("""else if (c == 8\x27hff && cor6[2:0] == 3\x27b101) begin""", """else if (1\x27b0) begin""", 1)'
mutate "IgnCR ignored" $C '
s = s.replace("""if (c == CR && cor6[7]) ;                        // IgnCR""", """if (1\x27b0) ;""", 1)'
mutate "ICRNL and INLCR bits swapped" $C '
s = s.replace("""else if (c == CR && cor6[6]) begin""", """else if (c == CR && cor6[5]) begin""", 1)'
mutate "IStrip ignored" $C '
s = s.replace("""c  = cor7[7] ? {1\x27b0, rd_raw[6:0]} : rd_raw;""", """c  = rd_raw;""", 1)'
mutate "special char I-strip ignored" $C '
s = s.replace("""cm = cor3[3] ? {1\x27b0, c[6:0]} : c;""", """cm = c;""", 1)'
mutate "SCHR2 reported as SCdet 001" $C '
s = s.replace("""if (!(cor2[6] && cor3[5])) begin p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d2; end""", """if (!(cor2[6] && cor3[5])) begin p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d1; end""", 1)'
mutate "SCHR3 matched without ESCDE" $C '
s = s.replace("""end else if (cor3[7] && cm == schr3) begin""", """end else if (cm == schr3) begin""", 1)'
mutate "range exclusive at the top" $C '
s = s.replace("""cm >= scrl && cm <= scrh""", """cm >= scrl && cm < scrh""", 1)'
mutate "range reported as SCdet 110" $C '
s = s.replace("""p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d7; p_any = 1\x27b1;""", """p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d6; p_any = 1\x27b1;""", 1)'
mutate "LNE: the next character still matched" $C '
s = s.replace("""if (p_lnext_set) lnext_p <= 1\x27b1;""", """if (1\x27b0) lnext_p <= 1\x27b1;""", 1)'
mutate "FCT strips the flow characters without TxIBE" $C '
s = s.replace("""if (!(cor2[6] && cor3[5])) begin p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d1; end""", """if (!cor3[5]) begin p_n = 2\x27d1; p_d0 = c; p_s = 7\x27d1; end""", 1)'
mutate "XON does not restart" $C '
s = s.replace("""else if (rdone && tx_floff && (p_xon || (cor2[7] && p_any))) begin""", """else if (rdone && tx_floff && (cor2[7] && p_any)) begin""", 1)'
mutate "IXM ignored" $C '
s = s.replace("""else if (rdone && tx_floff && (p_xon || (cor2[7] && p_any))) begin""", """else if (rdone && tx_floff && p_xon) begin""", 1)'
mutate "TxFlon never cleared by resuming" $C '
s = s.replace("""tx_flon <= 1\x27b0;          // transmission has resumed""", """;""", 1)'
mutate "sending XOFF does not set RxFloff" $C '
s = s.replace("""if (ld_spc && sspc == 3\x27d2) begin rx_floff <= 1\x27b1; rx_flon <= 1\x27b0; end""", """;""", 1)'
mutate "DTR* flow threshold compared with <" $C '
s = s.replace("""(rcnt <= {1\x27b0, cor5[3:0]})""", """(rcnt < {1\x27b0, cor5[3:0]})""", 1)'

# ---- timeout ------------------------------------------------------------
mutate "receive timer not restarted by an RDR read" $C '
s = s.replace("""if (push || rx_pop) begin
                rt_cnt <= rtpr;""", """if (push) begin
                rt_cnt <= rtpr;""", 1)'
mutate "receive timer one tick short" $C '
s = s.replace("""if (rt_cnt <= 16\x27d1) begin
                    rt_run <= 1\x27b0;""", """if (rt_cnt <= 16\x27d2) begin
                    rt_run <= 1\x27b0;""", 1)'
mutate "timeout exception without RET" $C '
s = s.replace("""(ier[5] && rx_tmo);""", """rx_tmo;""", 1)'
mutate "timeout exception repeats while idle" $C '
s = s.replace("""if (push || (rx_eoi && rx_eoi_tmo)) tmo_exc <= 1\x27b0;""", """if (push || (rx_eoi && rx_eoi_tmo)) begin tmo_exc <= 1\x27b0; rt_run <= rtpr != 16\x27d0; rt_cnt <= rtpr; end""", 1)'
mutate "no timeout after the end of a break" $C '
s = s.replace("""if (brk_seen && ier[5]) tmo_exc <= 1\x27b1;""", """;""", 1)'
mutate "timer prescaler period TPR+1" $T '
s = s.replace("""wire         tmr_tick = ctick[4] && tpr_cnt <= 8\x27d1;""", """wire         tmr_tick = ctick[4] && tpr_cnt == 8\x27d0;""", 1)'

# ---- modem ------------------------------------------------------------
mutate "COR4 detects the rising edge" $C '
s = s.replace("""wire  [2:0] mdet = (m01 & cor4[7:5]) | (m10 & cor5[7:5]);""", """wire  [2:0] mdet = (m10 & cor4[7:5]) | (m10 & cor5[7:5]);""", 1)'
mutate "COR5 detects the falling edge" $C '
s = s.replace("""wire  [2:0] mdet = (m01 & cor4[7:5]) | (m10 & cor5[7:5]);""", """wire  [2:0] mdet = (m01 & cor4[7:5]) | (m01 & cor5[7:5]);""", 1)'
mutate "MSVR inputs read negative-true" $C '
s = s.replace("""wire cts_act = !cts_l, dcd_act = !dcd_l, dsr_act = !dsr_l;""", """wire cts_act = cts_l, dcd_act = !dcd_l, dsr_act = !dsr_l;""", 1)'
mutate "MISR changes one bit low" $C '
s = s.replace("""assign mdm_misr = {mchg, 5\x27b00000};""", """assign mdm_misr = {1\x27b0, mchg, 4\x27b0000};""", 1)'
mutate "changes latched with IER Mdm clear" $C '
s = s.replace("""if (clk_en && ier[7]) mchg <=""", """if (clk_en) mchg <=""", 1)'
mutate "MSVR-DTR write also sets RTS" $C '
s = s.replace("""8\x27hdf: begin msvr_dtr <= wdata[1]; dtrop <= wdata[4]; end""", """8\x27hdf: begin msvr_dtr <= wdata[1]; msvr_rts <= wdata[0]; end""", 1)'

# ---- commands -----------------------------------------------------------
mutate "CCR accepted at once" $C '
s = s.replace("""ccr_t <= ($clog2(CMD_CLKS + 1))\x27(CMD_CLKS - 1);""", """ccr_t <= \x270;""", 1)'
mutate "Clear Channel keeps the transmit FIFO" $C '
s = s.replace("""            for (int i = 0; i < 16; i++) tf[i] <= \x270;
            thead <= \x270; tcnt <= \x270;""", """            for (int i = 0; i < 16; i++) tf[i] <= \x270;
            thead <= \x270;""", 1)'
mutate "Clear Channel then enables: enables lost" $C '
s = s.replace("""tx_en <= !rst && c_entx && !c_distx;""", """tx_en <= 1\x27b0;""", 1)'
mutate "enable processed after disable" $C '
s = s.replace("""            if (c_enrx)  rx_en <= 1\x27b1;
            if (c_disrx) rx_en <= 1\x27b0;""", """            if (c_disrx) rx_en <= 1\x27b0;
            if (c_enrx)  rx_en <= 1\x27b1;""", 1)'
mutate "ClrRcv clears RxEn" $C '
s = s.replace("""if (rst || c_clrch) rx_en <= !rst && c_enrx && !c_disrx;""", """rx_en <= !rst && c_enrx && !c_disrx;""", 1)'
mutate "EnTx keeps the flow state" $C '
s = s.replace("""if (c_init || c_entx || c_distx) begin tx_floff <= 1\x27b0; tx_flon <= 1\x27b0; end""", """if (c_init) begin tx_floff <= 1\x27b0; tx_flon <= 1\x27b0; end""", 1)'
mutate "Reset All does not reset the channels" $T '
s = s.replace(""".clk, .rst(srst), .clk_en, .ctick, .tmr_tick,""", """.clk, .rst(rst), .clk_en, .ctick, .tmr_tick,""", 1)'
mutate "GFRCR set at once after reset" $T '
s = s.replace("""init_cnt <= IW\x27(INIT_CLKS); gfrcr <= 8\x27h00;""", """init_cnt <= IW\x27(INIT_CLKS); gfrcr <= GFRCR_REV;""", 1)'
mutate "LICR reset to zero" $C '
s = s.replace("""licr <= {4\x27b0000, CH, 2\x27b00};""", """licr <= \x270;""", 1)'
mutate "CAR resets to 0" $T '
s = s.replace("""car <= 2\x27d3;""", """car <= 2\x27d0;""", 1)'
mutate "TBPR reset value 80" $C '
s = s.replace("""tcor <= \x270; tbpr <= 8\x27h81;""", """tcor <= \x270; tbpr <= 8\x27h80;""", 1)'

# ---- interrupts and contexts ---------------------------------------------
mutate "acknowledge compares A7" $T '
s = s.replace("""wire [6:0] lvl   = iack_addr[6:0];""", """wire [6:0] lvl   = iack_addr[7:1];""", 1)'
mutate "receive acknowledged at any level" $T '
s = s.replace("""wire hit_r = r_ren && lvl == rpilr;""", """wire hit_r = r_ren;""", 1)'
mutate "transmit before receive with equal PILRs" $T '
s = s.replace("""wire ack_r = do_iack && hit_r;""", """wire ack_r = do_iack && hit_r && !hit_t;""", 1)'
mutate "vector type bits for transmit 01" $T '
s = s.replace("""ack_t ? {c_livr[t_ch], 2\x27b10} : {c_livr[m_ch], 2\x27b01};""", """ack_t ? {c_livr[t_ch], 2\x27b01} : {c_livr[m_ch], 2\x27b01};""", 1)'
mutate "good data vector 10" $T '
s = s.replace("""r_vct <= c_rx_exc[r_win] ? 2\x27b00 : 2\x27b11;""", """r_vct <= c_rx_exc[r_win] ? 2\x27b00 : 2\x27b10;""", 1)'
mutate "IREQ held through the service" $T '
s = s.replace("""r_ren <= 1\x27b0; r_svc <= 1\x27b1;""", """r_svc <= 1\x27b1;""", 1)'
mutate "Reoi never set" $T '
s = s.replace("""t_svc <= 1\x27b0; t_ract <= 1\x27b0; t_reoi <= 1\x27b1;""", """t_svc <= 1\x27b0; t_ract <= 1\x27b0;""", 1)'
mutate "stack push loses the oldest level" $T '
s = s.replace("""clvl <= ack_lvl; mlvl <= clvl; tlvl <= mlvl;""", """clvl <= ack_lvl; mlvl <= clvl;""", 1)'
mutate "STK bits in natural order" $T '
s = s.replace("""wire [7:0] stk  = {clvl[1], mlvl[1], tlvl[1], 2\x27b00, tlvl[0], mlvl[0], clvl[0]};""", """wire [7:0] stk  = {2\x27b00, tlvl, mlvl, clvl};""", 1)'
mutate "CAR selects the channel inside a service" $T '
s = s.replace("""wire [1:0] cur_ch = in_rx ? r_ch : in_tx ? t_ch : in_mdm ? m_ch : car;""", """wire [1:0] cur_ch = car;""", 1)'
mutate "EOIR of the wrong group pops the stack" $T '
s = s.replace("""wire teoi     = op_wr && op_addr == 8\x27h85 && in_tx;""", """wire teoi     = op_wr && op_addr == 8\x27h85 && clvl != 2\x27d0;""", 1)'
mutate "TFTC readable outside the transmit service" $T '
s = s.replace("""8\x27h80: rd_b = in_tx ? {3\x27b000, tftc_s} : 8\x27h00;""", """8\x27h80: rd_b = {3\x27b000, tftc_s};""", 1)'
mutate "RFOC not counted down by RDR reads" $T '
s = s.replace("""if (rdr_rd) rfoc_s <= rfoc_s - 5\x27d1;""", """;""", 1)'
mutate "TDR accepted beyond TFTC" $T '
s = s.replace("""wire tdr_wr   = op_wr && op_addr == 8\x27hf8 && in_tx && tftc_s != 5\x27d0;""", """wire tdr_wr   = op_wr && op_addr == 8\x27hf8 && in_tx;""", 1)'
mutate "exception RFOC 0" $T '
s = s.replace("""rfoc_s <= 5\x27d1; risrl_s <= c_head_st[r_ch]; rtmo_s <= 1\x27b0;""", """rfoc_s <= 5\x27d0; risrl_s <= c_head_st[r_ch]; rtmo_s <= 1\x27b0;""", 1)'
mutate "LIVR type bits outside the context" $C '
s = s.replace("""8\x27h09: rdata = {livr[7:2], ctx_it_en ? ctx_it : livr[1:0]};""", """8\x27h09: rdata = livr;""", 1)'
mutate "PILR bit 7 kept" $T '
s = s.replace("""8\x27he1: rd_b = {1\x27b0, rpilr};""", """8\x27he1: rd_b = {1\x27b1, rpilr};""", 1)'
mutate "TISR snapshot of the wrong channel" $T '
s = s.replace("""tisr_s <= {6\x27b000000, c_tx_cond[t_ch]};""", """tisr_s <= {6\x27b000000, c_tx_cond[0]};""", 1)'

# ---- the host port --------------------------------------------------------
mutate "word access low byte first" $T '
s = s.replace("""if (word) begin rdata[15:8] <= rd_b; st <= 2\x27d1; end""", """if (word) begin rdata[7:0] <= rd_b; st <= 2\x27d1; end""", 1)'
mutate "word write takes both bytes from the low half" $T '
s = s.replace("""assign op_wd   = (st == 2\x27d1 || !word) ? wdata[7:0] : wdata[15:8];""", """assign op_wd   = wdata[7:0];""", 1)'
mutate "ack one clk late" $T '
s = s.replace("""else begin rdata <= {8\x27h00, rd_b}; ack <= 1\x27b1; st <= 2\x27d2; end""", """else begin rdata <= {8\x27h00, rd_b}; st <= 2\x27d1; end""", 1)'

# ---- loopback and the host side ---------------------------------------------
mutate "local loopback not routed" $C '
s = s.replace("""wire rx_line  = tcor[1] ? tx_line : ext_line;""", """wire rx_line  = ext_line;""", 1)'
mutate "remote loopback not routed" $C '
s = s.replace("""assign txd    = cor2[3] ? ext_line : tx_line;""", """assign txd    = tx_line;""", 1)'
mutate "rx_char_ready while a character is on the line" $C '
s = s.replace("""assign rx_char_ready = rx_en && !gact && rstate == 2\x27d0 && rxd_l && !tcor[1];""", """assign rx_char_ready = rx_en && rstate == 2\x27d0 && rxd_l && !tcor[1];""", 1)'
mutate "rx_char_ready with the receiver disabled" $C '
s = s.replace("""assign rx_char_ready = rx_en && !gact && rstate == 2\x27d0 && rxd_l && !tcor[1];""", """assign rx_char_ready = !gact && rstate == 2\x27d0 && rxd_l && !tcor[1];""", 1)'

mut_done
