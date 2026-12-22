#!/usr/bin/env bash
# mutants-ym2149.sh - put YM2149 defects back; tb_ym2149 must fail on each.
#
# The defects a PSG model is known to grow: a tone at 8 TP instead of
# 16 TP (or 32 TP), the coarse register in the wrong bits, the zero
# period, the noise prescaler and taps, the mixer bits shifted or their
# sense inverted, both-disabled read as silence, the fixed level on the
# wrong rung of the 5-bit curve, the M bit ignored, an AY envelope on a
# YM (16 steps, 16 EP), CONT/ALT/HOLD wrong in one of the ten shapes, no
# restart on a write to RD, the chip select missing a term, a deselected
# chip still writing or driving, ports with the wrong direction bit or
# reading the wrong side, /SEL inverted or ignored, reset leaving state.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ym2149
MUT_TB=tb/tb_ym2149.cpp
MUT_SRC="ym2149/ym2149.sv"
MUT_INC="ym2149"
F=ym2149/ym2149.sv
mut_init

# ---- tone ----
mutate "tone counts the /16 prescaler (32 TP)" $F '
s = s.replace("end else if (tick8) begin\n                if (tcnt[i]", "end else if (tick16) begin\n                if (tcnt[i]")'
mutate "tone prescaler /4 (8 TP)" $F '
s = s.replace("wire tick8  = mtick && (pre[2:0] == 3\x27d7);", "wire tick8  = mtick && (pre[1:0] == 2\x27d3);")'
mutate "tone half period one count long (>)" $F '
s = s.replace("if (tcnt[i] + 12\x27d1 >= ", "if (tcnt[i] >= ")'
mutate "TP = 0 as 2" $F '
s = s.replace("((tp[i] == 12\x27d0) ? 12\x27d1 : tp[i])", "((tp[i] == 12\x27d0) ? 12\x27d2 : tp[i])")'
mutate "coarse tune from DA7..DA4" $F '
s = s.replace("4\x27h1: tp[0][11:8] <= din[3:0];", "4\x27h1: tp[0][11:8] <= din[7:4];")'
mutate "R3 is channel C coarse" $F '
s = s.replace("4\x27h3: tp[1][11:8] <= din[3:0];", "4\x27h3: tp[2][11:8] <= din[3:0];")'
mutate "R4 is channel B fine" $F '
s = s.replace("4\x27h4: tp[2][7:0]  <= din;", "4\x27h4: tp[1][7:0]  <= din;")'
mutate "R5 coarse only three bits" $F '
s = s.replace("4\x27h5: tp[2][11:8] <= din[3:0];", "4\x27h5: tp[2][11:8] <= {1\x27b0, din[2:0]};")'

# ---- noise ----
mutate "noise steps on the /8 prescaler" $F '
s = s.replace("end else if (tick16) begin\n            if (ncnt", "end else if (tick8) begin\n            if (ncnt")'
mutate "noise feedback tap 2 instead of 3" $F '
s = s.replace("lfsr[0] ^ lfsr[3]", "lfsr[0] ^ lfsr[2]")'
mutate "noise register 16 bits" $F '
s = s.replace("lfsr <= {lfsr[0] ^ lfsr[3], lfsr[16:1]};", "lfsr <= {1\x27b0, lfsr[0] ^ lfsr[3], lfsr[15:1]};")'
mutate "noise output from bit 1" $F '
s = s.replace("wire noise = lfsr[0];", "wire noise = lfsr[1];")'
mutate "NP four bits" $F '
s = s.replace("4\x27h6: np          <= din[4:0];", "4\x27h6: np          <= {1\x27b0, din[3:0]};")'
mutate "NP = 0 as 2" $F '
s = s.replace("((np == 5\x27d0) ? 5\x27d1 : np)", "((np == 5\x27d0) ? 5\x27d2 : np)")'
mutate "noise counter compare one late" $F '
s = s.replace("if (ncnt + 5\x27d1 >= ", "if (ncnt >= ")'

# ---- mixer and levels ----
mutate "noise enables taken from B4..B2" $F '
s = s.replace("({3{noise}} | mix[5:3])", "({3{noise}} | mix[4:2])")'
mutate "tone enable sense inverted" $F '
s = s.replace("(tone | mix[2:0])", "(tone | ~mix[2:0])")'
mutate "tone OR noise instead of AND" $F '
s = s.replace("wire [2:0] on = (tone | mix[2:0]) & (", "wire [2:0] on = (tone | mix[2:0]) | (")'
mutate "both disabled is silence" $F '
s = s.replace("& ({3{noise}} | mix[5:3]);", "& ({3{noise}} | mix[5:3]) & ~(mix[2:0] & mix[5:3]);")'
mutate "fixed level is 2L, not 2L + 1" $F '
s = s.replace("{amp[i][3:0], 1\x27b0} : {amp[i][3:0], 1\x27b1};", "{amp[i][3:0], 1\x27b0} : {amp[i][3:0], 1\x27b0};")'
mutate "fixed level is L, not on the 5-bit curve" $F '
s = s.replace("{amp[i][3:0], 1\x27b0} : {amp[i][3:0], 1\x27b1};", "{amp[i][3:0], 1\x27b0} : {1\x27b0, amp[i][3:0]};")'
mutate "M bit ignored" $F '
s = s.replace("amp[i][4] ? env_lvl : fixed", "fixed")'
mutate "level register keeps bit 5" $F '
s = s.replace("4\x27h8: amp[0]      <= din[4:0];", "4\x27h8: amp[0]      <= din[4:0] | {din[5], 4\x27h0};")'
mutate "channel C level from R9" $F '
s = s.replace("assign lvl_c = lvl[2];", "assign lvl_c = lvl[1];")'

# ---- envelope ----
mutate "envelope steps every 16 EP (AY rate on a YM)" $F '
s = s.replace("wire etick  = AY ? tick16 : tick8;", "wire etick  = tick16;")'
mutate "envelope of 16 levels on a YM" $F '
s = s.replace("localparam logic [4:0] EMAX = AY ? 5\x27d15 : 5\x27d31;", "localparam logic [4:0] EMAX = 5\x27d15;")'
mutate "envelope direction inverted" $F '
s = s.replace("wire [4:0] env = att ? estep : (EMAX - estep);", "wire [4:0] env = att ? (EMAX - estep) : estep;")'
mutate "CONT = 0 repeats" $F '
s = s.replace("wire e_hold = cont ? s_hold : 1\x27b1;", "wire e_hold = cont ? s_hold : 1\x27b0;")'
mutate "CONT = 0 holds the last level (01xx stays at max)" $F '
s = s.replace("wire e_alt  = cont ? s_alt  : s_att;", "wire e_alt  = cont ? s_alt  : 1\x27b0;")'
mutate "ALT ignored" $F '
s = s.replace("if (e_alt) att <= !att;", "")'
mutate "HOLD ignored" $F '
s = s.replace("if (e_hold) holding <= 1\x27b1;\n                        else estep <= \x270;", "estep <= \x270;")'
mutate "hold flips ALT again on every step" $F '
s = s.replace("if (!holding) begin\n                    if (estep == EMAX)", "if (!holding || e_alt) begin\n                    if (estep == EMAX)")'
mutate "no restart on a write to RD" $F '
s = s.replace("wire env_restart = wr_ok && (addr == 4\x27hD);", "wire env_restart = 1\x27b0;")'
mutate "restart takes ATT from the old shape" $F '
s = s.replace("att <= din[2]; holding <= 1\x27b0;", "att <= shape[2]; holding <= 1\x27b0;")'
mutate "RC written to the low byte" $F '
s = s.replace("4\x27hC: ep[15:8]    <= din;", "4\x27hC: ep[7:0]     <= din;")'
mutate "EP = 0 as 2" $F '
s = s.replace("((ep == 16\x27d0) ? 16\x27d1 : ep)", "((ep == 16\x27d0) ? 16\x27d2 : ep)")'
mutate "envelope period one count late" $F '
s = s.replace("if (ecnt + 16\x27d1 >= ", "if (ecnt >= ")'

# ---- clock ----
mutate "/SEL sense inverted" $F '
s = s.replace("wire mtick  = clk_en && (AY || sel_n || half);", "wire mtick  = clk_en && (AY || !sel_n || half);")'
mutate "/SEL ignored" $F '
s = s.replace("wire mtick  = clk_en && (AY || sel_n || half);", "wire mtick  = clk_en;")'

# ---- bus, select, read-back ----
mutate "chip select ignores A8" $F '
s = s.replace("wire match = a8 && !a9_n &&", "wire match = !a9_n &&")'
mutate "chip select ignores /A9" $F '
s = s.replace("wire match = a8 && !a9_n &&", "wire match = a8 &&")'
mutate "chip select ignores DA7..DA4" $F '
s = s.replace("(din[7:4] == UPPER)", "1\x27b1")'
mutate "chip select compares DA6..DA4 only" $F '
s = s.replace("(din[7:4] == UPPER)", "(din[6:4] == UPPER[2:0])")'
mutate "a non-matching address does not deselect" $F '
s = s.replace("selected <= match;", "if (match) selected <= 1\x27b1;")'
mutate "a deselected chip still writes" $F '
s = s.replace("wire wr_ok = wr && selected;", "wire wr_ok = wr;")'
mutate "a deselected chip still drives the bus" $F '
s = s.replace("assign dout_oe = rd && selected;", "assign dout_oe = rd;")'
mutate "bus driven outside read mode" $F '
s = s.replace("assign dout_oe = rd && selected;", "assign dout_oe = selected;")'
mutate "RD reads back four extra 1s" $F '
s = s.replace("4\x27hD: dout = {4\x27h0, shape};", "4\x27hD: dout = {4\x27hF, shape};")'
mutate "R1 reads R3" $F '
s = s.replace("4\x27h1: dout = {4\x27h0, tp[0][11:8]};", "4\x27h1: dout = {4\x27h0, tp[1][11:8]};")'
mutate "reset leaves the tone periods" $F '
s = s.replace("tp[i]  <= \x270;", "")'
mutate "reset leaves R7" $F '
s = s.replace("np <= \x270; mix <= \x270;", "np <= \x270;")'

# ---- ports ----
mutate "port A direction from B7" $F '
s = s.replace("assign ioa_oe  = {8{mix[6]}};", "assign ioa_oe  = {8{mix[7]}};")'
mutate "port B direction from B6" $F '
s = s.replace("assign iob_oe  = {8{mix[7]}};", "assign iob_oe  = {8{mix[6]}};")'
mutate "direction sense inverted (0 = output)" $F '
s = s.replace("assign ioa_oe  = {8{mix[6]}};", "assign ioa_oe  = {8{!mix[6]}};")'
mutate "RE always reads the register" $F '
s = s.replace("4\x27hE: dout = mix[6] ? ioa_r : ioa_in;", "4\x27hE: dout = ioa_r;")'
mutate "RF always reads the pins" $F '
s = s.replace("default: dout = mix[7] ? iob_r : iob_in;", "default: dout = iob_in;")'
mutate "port A drives RF" $F '
s = s.replace("assign ioa_out = ioa_r;", "assign ioa_out = iob_r;")'

mut_done
