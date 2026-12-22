#!/usr/bin/env bash
# mutants-via6522.sh - put 6522 defects back; tb_via6522 must fail on each.
#
# The list is the defects a 6522 model is known to grow: timer periods
# one tick out, a one-shot that fires twice, IRB returning pins instead
# of ORB on output bits, the "no handshake" register F behaving like
# register 1, the IER set/clear convention reversed, the shift register
# going LSB first. Each is a one-line edit of the kind that boots a
# machine and breaks one driver.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=via6522
MUT_TB=tb/tb_via6522.cpp
MUT_SRC="common/rc_sync.sv via6522/via6522.sv"
MUT_INC="common via6522"
F=via6522/via6522.sv
mut_init

# ---- timer 1 ----
mutate "T1 free-run reloads without the FFFF tick (period N+1)" $F '
s = s.replace("t1_reload <= 1\x27b1;", "t1_reload <= 1\x27b0;")'
mutate "T1 one-shot never disarms (fires every wrap)" $F '
s = s.replace("""                        end else if (t1_armed) begin
                            t1_armed <= 1\x27b0;""", """                        end else if (t1_armed) begin
                            t1_armed <= 1\x27b1;""")'
mutate "reading T1C-L does not clear IFR6" $F '
s = s.replace("if (rd && (rs == 4\x27h4)) ifr_clr[6] = 1\x27b1;", "")'
mutate "writing T1L-H does not clear IFR6" $F '
s = s.replace("((rs == 4\x27h5) || (rs == 4\x27h7))", "(rs == 4\x27h5)")'
mutate "T1C-L write loads nothing (latch only on T1L-L)" $F '
s = s.replace("4\x27h4, 4\x27h6: if (HAS_TIMERS) t1_ll <= din;", "4\x27h6: if (HAS_TIMERS) t1_ll <= din;\n                    4\x27h4: ;")'
mutate "reset clears the T1 latch" $F '
s = s.replace("t1_armed <= 1\x27b0; t1_reload <= 1\x27b0;", "t1_ll <= 8\x27d0; t1_armed <= 1\x27b0; t1_reload <= 1\x27b0;")'
mutate "PB7 timer output needs DDRB7 as well" $F '
s = s.replace("{ddrb[7] | (HAS_TIMERS && acr[7]), ddrb[6:0]}", "ddrb")'

# ---- timer 2 ----
mutate "T2 one-shot rearms itself" $F '
s = s.replace("""                    if (t2_cnt == 16\x27d0 && t2_armed)
                        t2_armed <= 1\x27b0;""", """                    if (t2_cnt == 16\x27d0 && t2_armed)
                        t2_armed <= 1\x27b1;""")'
mutate "T2 pulse mode also counts PHI2" $F '
s = s.replace("end else if (acr[5]) begin\n                    if (pb6_fall) begin", "end else if (acr[5]) begin\n                    if (phi2_en) begin")'
mutate "T2-rate shift clock half period N+1" $F '
s = s.replace("""                            if (t2_cnt[7:0] == 8\x27d0)
                                t2_lo_reload <= 1\x27b1;
                            t2_cnt[7:0] <= t2_cnt[7:0] - 8\x27d1;""", """                            t2_cnt[7:0] <= (t2_cnt[7:0] == 8\x27d0) ? t2_ll : t2_cnt[7:0] - 8\x27d1;""")'

# ---- ports ----
mutate "IRB returns the pins on output bits" $F '
s = s.replace("4\x27h0: dout = (orb & ddrb) | (pb_val & ~ddrb);", "4\x27h0: dout = pb_val;")'
mutate "IRA returns ORA on output bits" $F '
s = s.replace("4\x27h1, 4\x27hF: dout = pa_val;", "4\x27h1, 4\x27hF: dout = (ora & ddra) | (pa_val & ~ddra);")'
mutate "PA input latch (ACR0) ignored" $F '
s = s.replace("acr[0] ? pa_latch : pa_lvl", "pa_lvl")'

# ---- handshake ----
mutate "register F has the handshake too" $F '
s = s.replace("wire ora_acc = acc && (rs == 4\x27h1);", "wire ora_acc = acc && ((rs == 4\x27h1) || (rs == 4\x27hF));")'
mutate "independent CA2 cleared by an ORA access" $F '
s = s.replace("ifr_clr[0] = !ca2_indep;", "ifr_clr[0] = 1\x27b1;")'
mutate "CB2 handshake also on an ORB read" $F '
s = s.replace("if (orb_wr) cb2_o <= 1\x27b0;", "if (orb_acc) cb2_o <= 1\x27b0;")'
mutate "CA2 pulse never returns high" $F '
s = s.replace("ca2_pulse <= ora_acc;", "ca2_pulse <= ora_acc | ca2_pulse;")'
mutate "CA1 active edge polarity reversed" $F '
s = s.replace("wire ca1_act = pcr[0] ? ca1_r : ca1_f;", "wire ca1_act = pcr[0] ? ca1_f : ca1_r;")'

# ---- interrupt logic ----
mutate "IER written as a plain value" $F '
s = s.replace("4\x27hE: ier <= din[7] ? (ier | {1\x27b0, din[6:0]})", "4\x27hE: ier <= din[7] ? {1\x27b0, din[6:0]}")'
mutate "IFR7 set by any flag, ignoring IER" $F '
s = s.replace("4\x27hD: dout = {|act,", "4\x27hD: dout = {|ifr,")'
mutate "/IRQ from flags without the mask" $F '
s = s.replace("assign irq_pull = |act;", "assign irq_pull = |ifr;")'

# ---- shift register ----
mutate "shift-in goes LSB first" $F '
s = s.replace("sr <= {sr[6:0], cb2_lvl};", "sr <= {cb2_lvl, sr[7:1]};")'
mutate "shift-out presents the LSB" $F '
s = s.replace("""                            sr_bit <= sr[7];
                            sr     <= {sr[6:0], sr[7]};""", """                            sr_bit <= sr[0];
                            sr     <= {sr[0], sr[7:1]};""")'
mutate "external-clock shift interrupts after seven bits" $F '
s = s.replace("if (sr_left_eff == 4\x27d1 &&", "if (sr_left_eff == 4\x27d2 &&")'
mutate "free-running mode 4 sets IFR2" $F '
s = s.replace("end else if (sr_edge && sr_mode != 3\x27d4 && !sr_clk &&", "end else if (sr_edge && !sr_clk &&")'
mutate "internal shift stops after seven clocks" $F '
s = s.replace("sr_left <= 4\x27d8;\n                    sr_run", "sr_left <= 4\x27d7;\n                    sr_run")'

# ---- synchroniser ----
mutate "port A read through the tick sampler" $F '
s = s.replace(".level(), .now(pa_lvl[i])", ".level(pa_lvl[i]), .now()")'
mutate "sync samples on every clock, not on the tick" common/rc_sync.sv '
s = s.replace("if (rst || tick)\n            held <= s2;", "held <= s2;")'

mut_done
