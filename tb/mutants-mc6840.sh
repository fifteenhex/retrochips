#!/usr/bin/env bash
# mutants-mc6840.sh - put MC6840 defects back; tb_mc6840 must fail on each.
#
# The defects a 6840 model is known to grow: CR1 and CR3 swapped at
# address 0, the reset state of CR1 bit 0 or of the latches; the MSB
# buffer at one address only, or the two halves of a latch swapped; the
# LSB buffer loaded with the wrong byte, a counter read returning the
# latch; the internal reset not holding the timers, not clearing the
# flags, reloading the latches, or acting a write late; the time out at
# zero instead of one count after it, or the reload one short; the
# continuous mode not gated, or gated the wrong way; the single shot
# needing the gate; initialisation on the wrong gate edge, on every latch
# write or on none; dual 8-bit operation ignored, reloading the low byte
# wrong, never decrementing the high byte, or its output one period long
# or repeating in single shot; the single shot pulsing every time out;
# the output enable ignored or on the wrong bit; the prescaler on every
# timer, dividing by four, or counting E instead of /C3; the external
# clock bit inverted, both /C edges counted, or /C sampled between E
# cycles; the gate edge taken as a level; in the comparison modes, the
# "<" mode re-initialising on every edge or never after a time out, a
# flag ignored by initialisation or by the "<" test, "<" and ">"
# swapped, pulse width ending on the falling edge, the counter enable not
# cleared by the gate, a latch write or the flag, or set without a gate
# edge, a latch-write E still counting, and the ">" output following the
# single-shot rule; the flag cleared by a counter read alone, by a status
# read that did not see it, by another timer's or the LSB buffer's read,
# not cleared by initialisation, cleared by a latch write in a comparison
# mode, or set only at the first time out; the composite interrupt
# ignoring the enables or taking them from bit 7; the status bits out of
# order or bits 6..3 not zero; dout_oe on writes. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc6840
MUT_TB=tb/tb_mc6840.cpp
MUT_SRC="mc6840/mc6840.sv"
MUT_INC="mc6840"
F=mc6840/mc6840.sv
mut_init

# ---- registers and the bus ----
mutate "CR2 bit 0 selects CR3, not CR1" $F '
s = s.replace("                if (cr[1][0]) cr[0] <= din;", "                if (!cr[1][0]) cr[0] <= din;")'
mutate "hardware reset leaves CR1 bit 0 clear" $F '
s = s.replace("            cr[0]   <= 8\x27h01;", "            cr[0]   <= 8\x27h00;")'
mutate "hardware reset clears the latches" $F '
s = s.replace("                latch[i] <= 16\x27hffff;", "                latch[i] <= 16\x27h0000;")'
mutate "MSB buffer at RS=2 only" $F '
s = s.replace("wire wr_msb  = wr && !rs[0] && rs != 3\x27d0;", "wire wr_msb  = wr && rs == 3\x27d2;")'
mutate "latch halves swapped" $F '
s = s.replace("wire [15:0] new_latch = {msb_buf, din};", "wire [15:0] new_latch = {din, msb_buf};")'
mutate "LSB buffer loaded with the MSB" $F '
s = s.replace("else if (rd_cnt[0]) lsb_buf <= cnt[0][7:0];", "else if (rd_cnt[0]) lsb_buf <= cnt[0][15:8];")'
mutate "counter MSB read returns the latch" $F '
s = s.replace("3\x27d2:          dout = cnt[0][15:8];", "3\x27d2:          dout = latch[0][15:8];")'
mutate "counter MSB read returns the low byte" $F '
s = s.replace("3\x27d4:          dout = cnt[1][15:8];", "3\x27d4:          dout = cnt[1][7:0];")'
mutate "counters at RS = i+2, not 2i+2" $F '
s = s.replace("assign rd_cnt[i] = rd && rs == 3\x27(2 * i + 2);", "assign rd_cnt[i] = rd && rs == 3\x27(i + 2);")'
mutate "status flags in reverse order" $F '
s = s.replace("wire [7:0] sr = {irq, 4\x27b0000, flag};", "wire [7:0] sr = {irq, 4\x27b0000, flag[0], flag[1], flag[2]};")'
mutate "status bits 6..3 not zero" $F '
s = s.replace("wire [7:0] sr = {irq, 4\x27b0000, flag};", "wire [7:0] sr = {irq, 1\x27b0, flag, flag};")'
mutate "composite interrupt ignores CRx6" $F '
s = s.replace("wire irq = |(flag & {cr[2][6], cr[1][6], cr[0][6]});", "wire irq = |flag;")'
mutate "interrupt enable on CRx7" $F '
s = s.replace("wire irq = |(flag & {cr[2][6], cr[1][6], cr[0][6]});", "wire irq = |(flag & {cr[2][7], cr[1][7], cr[0][7]});")'
mutate "dout_oe on writes too" $F '
s = s.replace("assign dout_oe  = cs && rw;", "assign dout_oe  = cs;")'

# ---- internal reset ----
mutate "internal reset does not clear the flags" $F '
s = s.replace("                flag[i]  <= 1\x27b0;\n                armed[i] <= 1\x27b0;", "                armed[i] <= 1\x27b0;")'
mutate "internal reset does not hold the timers" $F '
s = s.replace("wire preset   = rst || ires || ires_set;", "wire preset   = rst || ires_set;")'
mutate "internal reset reloads the latches with FFFF" $F '
s = s.replace("            if (rst) begin\n                latch[i]", "            if (rst || ires) begin\n                latch[i]")'
mutate "internal reset acts one E late" $F '
s = s.replace("wire ires_set = wr_cr13 && cr[1][0] && din[0];", "wire ires_set = 1\x27b0;")'

# ---- counting ----
mutate "reload at the time out one short" $F '
s = s.replace("                        cnt[i] <= latch[i];\n                        tos[i] <= 1\x27b1;", "                        cnt[i] <= latch[i] - 16\x27d1;\n                        tos[i] <= 1\x27b1;")'
mutate "initialisation loads the latch less one" $F '
s = s.replace("                    cnt[i]   <= wr_lat[i] ? new_latch : latch[i];\n                    outq", "                    cnt[i]   <= wr_lat[i] ? new_latch - 16\x27d1 : latch[i] - 16\x27d1;\n                    outq")'
mutate "write initialisation loads the old latch" $F '
s = s.replace("                    cnt[i]   <= wr_lat[i] ? new_latch : latch[i];\n                    outq", "                    cnt[i]   <= latch[i];\n                    outq")'
mutate "continuous mode not gated" $F '
s = s.replace("wire en = meas ? (ce[i] && !wr_lat[i]) : (ss || !g_n[i]);", "wire en = meas ? (ce[i] && !wr_lat[i]) : 1\x27b1;")'
mutate "continuous mode counts with the gate high" $F '
s = s.replace("wire en = meas ? (ce[i] && !wr_lat[i]) : (ss || !g_n[i]);", "wire en = meas ? (ce[i] && !wr_lat[i]) : (ss || g_n[i]);")'
mutate "single shot needs the gate low" $F '
s = s.replace("wire en = meas ? (ce[i] && !wr_lat[i]) : (ss || !g_n[i]);", "wire en = meas ? (ce[i] && !wr_lat[i]) : !g_n[i];")'
mutate "falling gate does not initialise" $F '
s = s.replace(": (g_fall[i] || (wr_lat[i] && wini));", ": (wr_lat[i] && wini);")'
mutate "rising gate initialises" $F '
s = s.replace(": (g_fall[i] || (wr_lat[i] && wini));", ": (g_rise[i] || (wr_lat[i] && wini));")'
mutate "every latch write initialises" $F '
s = s.replace("wire       wini = !c[4];", "wire       wini = 1\x27b1;")'
mutate "no latch write initialises" $F '
s = s.replace("wire       wini = !c[4];", "wire       wini = 1\x27b0;")'
mutate "gate edge taken as a level" $F '
s = s.replace("wire [2:0] g_fall = e_en ? (g_q & ~g_n) : 3\x27b000;", "wire [2:0] g_fall = e_en ? ~g_n : 3\x27b000;")'

# ---- dual 8-bit ----
mutate "dual 8-bit ignored" $F '
s = s.replace("wire       dual = c[2];", "wire       dual = 1\x27b0;")'
mutate "dual: low byte reloads with FF" $F '
s = s.replace("cnt[i] <= {cnt[i][15:8] - 8\x27d1, latch[i][7:0]};", "cnt[i] <= {cnt[i][15:8] - 8\x27d1, 8\x27hff};")'
mutate "dual: high byte never decremented" $F '
s = s.replace("cnt[i] <= {cnt[i][15:8] - 8\x27d1, latch[i][7:0]};", "cnt[i] <= {cnt[i][15:8], latch[i][7:0]};")'
mutate "dual: output high for L+1 periods" $F '
s = s.replace("end else if (hi_zero && !lo_zero && !(ss && fired[i])) begin", "end else if ((hi_zero || (cnt[i][15:8] == 8\x27d1 && lo_zero)) && !(ss && fired[i])) begin")'
mutate "dual single shot: pulse at every time out" $F '
s = s.replace("end else if (hi_zero && !lo_zero && !(ss && fired[i])) begin", "end else if (hi_zero && !lo_zero) begin")'

# ---- outputs ----
mutate "16-bit single shot pulses at every time out" $F '
s = s.replace("                        end else if (!fired[i]) begin\n                            outq[i] <= 1\x27b1;", "                        end else begin\n                            outq[i] <= 1\x27b1;")'
mutate "single shot high from the initialisation" $F '
s = s.replace("                    outq[i]  <= 1\x27b0;\n                    fired[i] <= 1\x27b0;\n                    tos[i]   <= 1\x27b0;", "                    outq[i]  <= ss && !meas;\n                    fired[i] <= 1\x27b0;\n                    tos[i]   <= 1\x27b0;")'
mutate "continuous output a pulse, not a toggle" $F '
s = s.replace("                        if (to) outq[i] <= !outq[i];", "                        outq[i] <= to;")'
mutate "output enable ignored" $F '
s = s.replace("assign o[i] = c[7] && outq[i];", "assign o[i] = outq[i];")'
mutate "output enable on bit 6" $F '
s = s.replace("assign o[i] = c[7] && outq[i];", "assign o[i] = c[6] && outq[i];")'
mutate "comparison output follows the single-shot rule" $F '
s = s.replace("if (meas || (!ss && !dual)) begin", "if (!ss && !dual) begin")'

# ---- prescaler and external clock ----
mutate "prescaler on every timer" $F '
s = s.replace("        if (i == 2) begin : g_pre", "        if (1) begin : g_pre")'
mutate "prescaler divides by four" $F '
s = s.replace("assign pre_ok = !c[0] || presc == 3\x27d7;", "assign pre_ok = !c[0] || presc[1:0] == 2\x27d3;")'
mutate "prescaler counts E, not the external clock" $F '
s = s.replace("else if (clk_ev_v[2] && en_v[2] && cr[2][0])", "else if (e_en && en_v[2] && cr[2][0])")'
mutate "external clock bit inverted" $F '
s = s.replace("wire       ext = !c[1];", "wire       ext = c[1];")'
mutate "both /C edges counted" $F '
s = s.replace("wire [2:0] c_fall = e_en ? (c_q & ~c_n) : 3\x27b000;", "wire [2:0] c_fall = e_en ? (c_q ^ c_n) : 3\x27b000;")'
mutate "/C sampled on every core clock" $F '
s = s.replace("wire [2:0] c_fall = e_en ? (c_q & ~c_n) : 3\x27b000;", "wire [2:0] c_fall = c_q & ~c_n;")' \
    $F 's = s.replace("        if (rst || e_en) begin\n            c_q <= c_n;", "        if (1\x27b1) begin\n            c_q <= c_n;")'

# ---- comparison modes ----
mutate "frequency <: every falling gate initialises" $F '
s = s.replace("(ss || pw || !ce[i] || tos[i])", "1\x27b1")'
mutate "frequency <: no re-initialisation after a time out" $F '
s = s.replace("(ss || pw || !ce[i] || tos[i])", "(ss || pw || !ce[i])")'
mutate "comparison initialisation ignores the flag" $F '
s = s.replace("wire init = meas ? (g_fall[i] && !flag[i] &&", "wire init = meas ? (g_fall[i] &&")'
mutate "< test ignores the time out" $F '
s = s.replace(": (cmp_end && ce[i] && !tos[i] && !flag[i]))", ": (cmp_end && ce[i] && !flag[i]))")'
mutate "< and > swapped" $F '
s = s.replace("assign flag_set[i] = meas ? (ss ? (to && ce[i])", "assign flag_set[i] = meas ? (!ss ? (to && ce[i])")'
mutate "pulse width ends on the falling gate" $F '
s = s.replace("wire cmp_end = pw ? g_rise[i] : g_fall[i];", "wire cmp_end = g_fall[i];")'
mutate "counter enable not cleared by the gate (pulse width)" $F '
s = s.replace("if (wr_lat[i] || flag[i] || flag_set[i] || (pw && g_n[i]))", "if (wr_lat[i] || flag[i] || flag_set[i])")'
mutate "counter enable not cleared by a latch write" $F '
s = s.replace("if (wr_lat[i] || flag[i] || flag_set[i] || (pw && g_n[i]))", "if (flag[i] || flag_set[i] || (pw && g_n[i]))")' \
    $F 's = s.replace("wire en = meas ? (ce[i] && !wr_lat[i])", "wire en = meas ? ce[i]")'
mutate "counter enable not cleared by the flag" $F '
s = s.replace("if (wr_lat[i] || flag[i] || flag_set[i] || (pw && g_n[i]))", "if (wr_lat[i] || (pw && g_n[i]))")'
mutate "counter enable set without a gate edge" $F '
s = s.replace("                else if (meas && g_fall[i])", "                else if (meas)")'
mutate "the latch-write E still counts" $F '
s = s.replace("wire en = meas ? (ce[i] && !wr_lat[i])", "wire en = meas ? ce[i]")'

# ---- flag clearing ----
mutate "counter read clears without a status read" $F '
s = s.replace("end else if (init || (rd_cnt[i] && armed[i])) begin", "end else if (init || rd_cnt[i]) begin")'
mutate "status read arms a clear flag" $F '
s = s.replace("                    armed[i] <= flag[i];", "                    armed[i] <= 1\x27b1;")'
mutate "any counter read clears an armed flag" $F '
s = s.replace("end else if (init || (rd_cnt[i] && armed[i])) begin", "end else if (init || ((|rd_cnt) && armed[i])) begin")'
mutate "LSB buffer read clears an armed flag" $F '
s = s.replace("end else if (init || (rd_cnt[i] && armed[i])) begin", "end else if (init || ((rd_cnt[i] || (rd && rs == 3\x27(2 * i + 3))) && armed[i])) begin")'
mutate "initialisation does not clear the flag" $F '
s = s.replace("end else if (init || (rd_cnt[i] && armed[i])) begin", "end else if (rd_cnt[i] && armed[i]) begin")'
mutate "latch write clears the flag in a comparison mode" $F '
s = s.replace("end else if (init || (rd_cnt[i] && armed[i])) begin", "end else if (init || wr_lat[i] || (rd_cnt[i] && armed[i])) begin")'
mutate "flag only at the first time out" $F '
s = s.replace("                                  : to;", "                                  : to && !tos[i];")'

mut_done
