#!/usr/bin/env bash
# mutants-mc68901.sh - put MC68901 defects back; tb_mc68901 must fail on each.
#
# The defects an MFP model is known to grow: the interrupt priority run
# backwards, an in-service bit that does not block its own channel, the
# S bit's sense taken from the 1984 Figure 3-4(c) misprint, pending bits
# that a write ORs instead of ANDs, disabled channels that still record,
# channels mapped to the wrong bit, the AER sense turned round or not
# turned round in pulse-width mode, event-count mode taking the GPIP
# channel (the 1984 text), timers off by one count or one prescaler
# step, a data-register write that reloads a running counter, the
# counter read live instead of from the /DS capture, and the USART's
# parity sense, stop bits, overrun and break rules, error routing,
# underrun and END, loopback, auto-turnaround and the synchronous
# search.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc68901
MUT_TB=tb/tb_mc68901.cpp
MUT_SRC="common/rc_sync.sv mc68901/mc68901_timer.sv mc68901/mc68901_usart.sv mc68901/mc68901.sv"
MUT_INC="common mc68901"
F=mc68901/mc68901.sv
T=mc68901/mc68901_timer.sv
U=mc68901/mc68901_usart.sv
mut_init

# ---- interrupt controller ----
mutate "priority runs backwards (channel 0 highest)" $F '
s = s.replace("for (int c = 0; c < 16; c++)\n            if (elig[c])", "for (int c = 15; c >= 0; c--)\n            if (elig[c])")'
mutate "an in-service bit does not block its own channel" $F '
s = s.replace("blk = blk || isr[c];\n            above[c] = !blk;", "above[c] = !blk;\n            blk = blk || isr[c];")'
mutate "in-service bits ignored (lower channels may request)" $F '
s = s.replace("wire [15:0] elig = req & above;", "wire [15:0] elig = req;")'
mutate "S bit sense reversed (the 1984 Figure 3-4(c) reading)" $F '
s = s.replace("if (!(w(A_VR) ? din[3] : s_bit))", "if ((w(A_VR) ? din[3] : s_bit))")'
mutate "clearing S does not force the in-service bits low" $F '
s = s.replace("if (!(w(A_VR) ? din[3] : s_bit))\n                isr <= 16\x27d0;\n            else\n", "")'
mutate "IACK does not clear the pending bit" $F '
s = s.replace(" & ~ack)", ")")'
mutate "IPR write ORs (writing ones sets)" $F '
s = s.replace("(ipr & {w(A_IPRA) ? din : 8\x27hFF, w(A_IPRB) ? din : 8\x27hFF} & ~ack)", "((ipr | {w(A_IPRA) ? din : 8\x27h00, w(A_IPRB) ? din : 8\x27h00}) & ~ack)")'
mutate "ISR write can set bits" $F '
s = s.replace("isr <= (isr & {w(A_ISRA) ? din : 8\x27hFF, w(A_ISRB) ? din : 8\x27hFF})", "isr <= (isr | {w(A_ISRA) ? din : 8\x27h00, w(A_ISRB) ? din : 8\x27h00})")'
mutate "disabling a channel leaves its pending bit" $F '
s = s.replace("| (ev & ier)) & ier_n;", "| (ev & ier));")'
mutate "a disabled channel records events" $F '
s = s.replace("| (ev & ier)) & ier_n;", "| ev);")'
mutate "the mask does not gate /IRQ" $F '
s = s.replace("wire [15:0] req = ipr & imr;", "wire [15:0] req = ipr;")'
mutate "vector takes VR bits 3..0" $F '
s = s.replace("vr    <= din[7:4];", "vr    <= din[3:0];")'
mutate "VR reads back its low bits" $F '
s = s.replace("A_VR:    dout = {vr, s_bit, 3\x27b000};", "A_VR:    dout = {vr, s_bit, 3\x27b111};")'
mutate "receive full and receive error channels swapped" $F '
s = s.replace("to_a, ev_rxf, ev_rxe,", "to_a, ev_rxe, ev_rxf,")'
mutate "timer C and D channels swapped" $F '
s = s.replace("gp_ev[4], to_c, to_d,", "gp_ev[4], to_d, to_c,")'
mutate "timer A and B channels swapped" $F '
s = s.replace("gp_ev[6], to_a,", "gp_ev[6], to_b,").replace("ev_txr, to_b,", "ev_txr, to_a,")'
mutate "I5 and I4 channels swapped" $F '
s = s.replace("gp_ev[5], gp_ev[4], to_c", "gp_ev[4], gp_ev[5], to_c")'
mutate "the receive error channel enable taken from IERA bit 4" $F '
s = s.replace(".err_en(ier[11])", ".err_en(ier[12])")'

# ---- GPIP ----
mutate "AER sense inverted" $F '
s = s.replace("wire [7:0] det = ~(src ^ edg);", "wire [7:0] det = src ^ edg;")'
mutate "pulse width mode does not turn the edge round" $F '
s = s.replace("src[4] = tai_lv; edg[4] = !aer[4];", "src[4] = tai_lv; edg[4] = aer[4];")'
mutate "event count mode takes channel 6 (the 1984 text)" $F '
s = s.replace("wire a_pw = acr[3] && acr[2:0] != 3\x27d0;", "wire a_pw = acr[3];")'
mutate "pulse width mode leaves I4 on channel 6" $F '
s = s.replace("if (a_pw) begin src[4] = tai_lv; edg[4] = !aer[4]; end", "")'
mutate "timer B pulse width input on the wrong channel" $F '
s = s.replace("if (b_pw) begin src[3] = tbi_lv; edg[3] = !aer[3]; end", "if (b_pw) begin src[2] = tbi_lv; edg[2] = !aer[3]; end")'
mutate "GPIP read of an output line returns the pin" $F '
s = s.replace("wire [7:0] gpip_rd = (gpdr & ddr) | (gp_s & ~ddr);", "wire [7:0] gpip_rd = gp_s;")'
mutate "an output line does not see its own transitions" $F '
s = s.replace("src = gpip_rd;", "src = gp_s;")'
mutate "DDR not cleared by RESET" $F '
s = s.replace("gpdr <= 8\x27d0; aer <= 8\x27d0; ddr <= 8\x27d0;", "gpdr <= 8\x27d0; aer <= 8\x27d0;")'
mutate "VR reset to 0F (the 1984 text)" $F '
s = s.replace("vr <= 4\x27d0; s_bit <= 1\x27b0;", "vr <= 4\x27d0; s_bit <= 1\x27b1;")'
mutate "TBI active level taken from AER bit 4" $F '
s = s.replace("wire b_act  = aer[3] ? tbi_lv : !tbi_lv;", "wire b_act  = aer[4] ? tbi_lv : !tbi_lv;").replace("wire b_edge = aer[3] ? tbi_r : tbi_f;", "wire b_edge = aer[4] ? tbi_r : tbi_f;")'

# ---- timers ----
mutate "prescaler one step long" $T '
s = s.replace("psc >= div - 8\x27d1", "psc >= div")'
mutate "divide-by-50 is 64" $T '
s = s.replace("3\x27d4:    div = 8\x27d50;", "3\x27d4:    div = 8\x27d64;")'
mutate "divide-by-200 is 100" $T '
s = s.replace("default: div = 8\x27d200;", "default: div = 8\x27d100;")'
mutate "time out at 00 instead of counting through 01" $T '
s = s.replace("assign timeout = pulse && count == 8\x27d1;", "assign timeout = pulse && count == 8\x27d0;").replace("count <= (count == 8\x27d1) ? tdr", "count <= (count == 8\x27d0) ? tdr")'
mutate "a data write while running reloads the counter" $T '
s = s.replace("if (wr_data && stopped)", "if (wr_data)")'
mutate "a data write while stopped does not load the counter" $T '
s = s.replace("if (wr_data && stopped)\n            count <= din;\n        else if (pulse)", "if (pulse)")'
mutate "stopping keeps the prescaler residue" $T '
s = s.replace("if (rst || stopped || event_m)", "if (rst || event_m)")'
mutate "the output does not toggle" $T '
s = s.replace("out <= !out;", "out <= 1\x27b1;")'
mutate "the reset bit does not force the output low" $T '
s = s.replace("if (rst || out_clr)", "if (rst)")'
mutate "event count runs the prescaler too" $T '
s = s.replace("wire pulse   = event_m ? aux_edge : psc_end;", "wire pulse   = psc_end || (event_m && aux_edge);").replace("wire run_psc = xtal_en && !stopped && !event_m &&", "wire run_psc = xtal_en && !stopped &&").replace("if (rst || stopped || event_m)", "if (rst || stopped)")'
mutate "pulse width mode is not gated by the input" $T '
s = s.replace("(!pw_m || aux_act)", "1\x27b1")'
mutate "RESET clears the data register" $T '
s = s.replace("if (por) begin\n            tdr   <= 8\x27d0;", "if (rst) begin\n            tdr   <= 8\x27d0;")'
mutate "timer data reads the live counter, not the /DS capture" $F '
s = s.replace("A_TADR:  dout = cap_a;", "A_TADR:  dout = cnt_a;")'
mutate "timer C takes the D field" $F '
s = s.replace(".mode({1\x27b0, ccr})", ".mode({1\x27b0, dcr})")'
mutate "TACR stores the reset bit" $F '
s = s.replace("if (w(A_TACR)) acr <= din[3:0];", "if (w(A_TACR)) acr <= din[3:0] | {3\x27d0, din[4]};")'

# ---- USART: format ----
mutate "parity sense reversed" $U '
s = s.replace("par_of = ev ? ^(d & m) : ~^(d & m);", "par_of = ev ? ~^(d & m) : ^(d & m);")'
mutate "two stop bits sent as one and a half" $U '
s = s.replace("(st == 2\x27b01 ? 6\x27d16 : st == 2\x27b10 ? 6\x27d24 : 6\x27d32)", "(st == 2\x27b01 ? 6\x27d16 : 6\x27d24)")'
mutate "word length field read the other way round" $U '
s = s.replace("wire [3:0] nbits = 4\x27d8 - {2\x27b00, ucr_q[5:4]};", "wire [3:0] nbits = 4\x27d5 + {2\x27b00, ucr_q[5:4]};")'
mutate "divide-by-16 bit clock" $U '
s = s.replace("cell_len     = clk16 ? 5\x27d16 : 5\x27d1;", "cell_len     = clk16 ? 5\x27d8 : 5\x27d1;")'
mutate "SCR not masked to the word length" $U '
s = s.replace("scr <= din & (8\x27hFF >> (4\x27d8 - (nbits + {3\x27b000, pen && nbits != 4\x27d8})));", "scr <= din;")'
mutate "data sent MSB first" $U '
s = s.replace("tline <= tsh[0];", "tline <= tsh[7];").replace("tline <= tsh[tbit + 4\x27d1];\n                        end\n                    end\n                T_PAR", "tline <= tsh[4\x27d6 - tbit];\n                        end\n                    end\n                T_PAR")'

# ---- USART: transmitter ----
mutate "no one bit before the first word" $U '
s = s.replace("tst   <= T_MARK;\n                        tline <= 1\x27b1;", "tst   <= T_IDLE;\n                        tline <= 1\x27b1;")'
mutate "no underrun" $U '
s = s.replace("if (underrun)\n                ue <= 1\x27b1;", "")'
mutate "UE not cleared by reading the TSR" $U '
s = s.replace("if (rd_tsr)\n                ue <= 1\x27b0;", "")'
mutate "underrun flagged though the transmitter was disabled" $U '
s = s.replace("wire underrun   = te && (", "wire underrun   = (")'
mutate "END set at once though a word is in progress" $U '
s = s.replace("(tx_word_end && !te) ||", "(!te) ||")'
mutate "END not set" $U '
s = s.replace("endf <= 1\x27b1;\n                at   <= 1\x27b0;", "at   <= 1\x27b0;")'
mutate "a word written during a break ends it (BE sets)" $U '
s = s.replace("else if (!brk) begin\n                                tst   <= T_BSTOP;", "else if (!brk || !be) begin\n                                tst   <= T_BSTOP;")'
mutate "no interrupt at break character boundaries" $U '
s = s.replace("assign ev_tx_err   = underrun || went_off || brk_char;", "assign ev_tx_err   = underrun || went_off;")'
mutate "H and L swapped" $U '
s = s.replace("so    = h;\n            so_oe = h || l;", "so    = l;\n            so_oe = h || l;")'
mutate "SO driven after a reset" $U '
s = s.replace("if (so_hiz) begin", "if (1\x27b0) begin")'
mutate "auto-turnaround does not enable the receiver" $U '
s = s.replace("if (turnaround)\n                re <= 1\x27b1;", "")'
mutate "/TR polarity" $U '
s = s.replace("assign tr_n = !be;", "assign tr_n = be;")'
mutate "RESET does not clear TE" $U '
s = s.replace("te <= 1\x27b0; ue <= 1\x27b0; at <= 1\x27b0; endf <= 1\x27b1;\n        end else begin", "ue <= 1\x27b0; at <= 1\x27b0; endf <= 1\x27b1;\n        end else begin")'

# ---- USART: receiver ----
mutate "no false-start check (a glitch starts a word)" $U '
s = s.replace("if (rline) begin\n                            rs  <= R_IDLE;          // a false start", "if (1\x27b0) begin\n                            rs  <= R_IDLE;          // a false start")'
mutate "CIP never set" $U '
s = s.replace("cip <= 1\x27b1;            // stable for three edges", "cip <= 1\x27b0;")'
mutate "an overrun overwrites the buffer" $U '
s = s.replace("wire load    = got && !hold_off && !bf;", "wire load    = got && !hold_off;")'
mutate "OE set at once instead of when the buffer is read" $U '
s = s.replace("if (overrun)\n                ovr_pend <= 1\x27b1;", "if (overrun)\n                oe <= 1\x27b1;")'
mutate "OE not cleared by reading the RSR" $U '
s = s.replace("if (rd_rsr) begin\n                oe <= 1\x27b0;", "if (rd_rsr) begin")'
mutate "words assembled while OE waits to be read" $U '
s = s.replace("wire hold_off = oe || ovr_pend;", "wire hold_off = ovr_pend;")'
mutate "an error word interrupts on the full channel too" $U '
s = s.replace("assign ev_rx_full = re && ((load && !(g_pe || g_fe)) ||", "assign ev_rx_full = re && (load ||")'
mutate "frame error not counted as an error (the 1984 list)" $U '
s = s.replace("wire err_word  = load && (g_pe || g_fe);", "wire err_word  = load && g_pe;").replace("((load && !(g_pe || g_fe)) ||", "((load && !g_pe) ||")'
mutate "parity error never flagged" $U '
s = s.replace("wire       w_pe    = pen && (rpar != par_of(wdata, dmask, even));", "wire       w_pe    = 1\x27b0;")'
mutate "frame error never flagged" $U '
s = s.replace("wire g_fe    = a_word && !w_stop;", "wire g_fe    = 1\x27b0;")'
mutate "a break is loaded as a word" $U '
s = s.replace("wire a_word  = last_async && !w_brk;", "wire a_word  = last_async;")'
mutate "B cleared without an RSR read" $U '
s = s.replace("wire brk_end = b_f && brk_read && brk_high;", "wire brk_end = b_f && brk_high;")'
mutate "B cleared while the line is still low" $U '
s = s.replace("wire brk_end = b_f && brk_read && brk_high;", "wire brk_end = b_f && brk_read;")'
mutate "a break while full sets B at once" $U '
s = s.replace("if (bf)\n                    brk_pend <= 1\x27b1;\n                else begin", "begin")'
mutate "RE = 0 does not clear the flags" $U '
s = s.replace("if (rst || !re_now) begin", "if (rst) begin")'
mutate "loopback does not feed the receiver" $U '
s = s.replace("wire rline = lb ? tline   : si;", "wire rline = si;")'
mutate "/RR polarity" $U '
s = s.replace("assign rr_n = !bf;", "assign rr_n = bf;")'

# ---- USART: synchronous ----
mutate "synchronous: matching words loaded with SS = 0" $U '
s = s.replace("wire s_load  = s_word && (!s_match || ss);", "wire s_load  = s_word;")'
mutate "synchronous: found at once (no search)" $U '
s = s.replace("wire       s_found = s_bit && !synced && s_match;", "wire       s_found = s_bit && !synced;")'
mutate "synchronous: no interrupt for a found character" $U '
s = s.replace("rd_sets_oe || rd_sets_b || s_found;", "rd_sets_oe || rd_sets_b;")'
mutate "synchronous: writing F/S = 0 does not restart the search" $U '
s = s.replace("fs     <= 1\x27b0;\n                synced <= 1\x27b0;", "fs     <= 1\x27b0;")'
mutate "synchronous transmitter idles high instead of sending SCR" $U '
s = s.replace("wire [7:0] sync_w   = !be ? tbuf : scr;", "wire [7:0] sync_w   = !be ? tbuf : 8\x27hFF;")'

mut_done
