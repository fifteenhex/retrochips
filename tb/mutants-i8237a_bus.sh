#!/usr/bin/env bash
# mutants-i8237a_bus.sh - put back the defects of the 8237A's bus layer;
# tb_i8237a_bus must fail on each.
#
# The list: a read performed on every clock of a long strobe (the
# flip-flop moved more than once), the held byte taken late, the data
# bus not driven for a read or driven after it, A15..A8 missing from the
# data bus in S1, the strobes and A7..A0 driven in the Idle cycle, /MEMR
# and /MEMW or /IOR and /IOW swapped, and /EOP taken at the wrong sense.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8237a_bus
MUT_TB=tb/tb_i8237a_bus.cpp
MUT_SRC="i8237a/i8237a.sv i8237a/i8237a_bus.sv"
MUT_INC="i8237a"
B=i8237a/i8237a_bus.sv
mut_init

mutate "a read on every clock of the strobe" $B '
s = s.replace("wire c_rd_go = c_rd && !c_rd_q;", "wire c_rd_go = c_rd;")'
mutate "the held byte follows the core through the strobe" $B '
s = s.replace("        if (c_rd_go) begin\n            hold", "        if (c_rd) begin\n            hold")'
mutate "a register read not driven on D7..D0" $B '
s = s.replace("assign d_oe  = c_drive || adb_oe;", "assign d_oe  = adb_oe;")'
mutate "D7..D0 driven after /IOR rises" $B '
s = s.replace("wire c_drive = c_rd_q && c_rd && hold_oe && !cs_n && !ior_n_in;", "wire c_drive = c_rd_q && hold_oe;")'
mutate "A15..A8 not put on D7..D0 in S1" $B '
s = s.replace("assign d_out = c_drive ? hold : adb_out;", "assign d_out = c_drive ? hold : 8\x27h00;")'
mutate "strobes driven in the Idle cycle" $B '
s = s.replace("assign ctl_oe    = c_aen;", "assign ctl_oe    = 1\x27b1;")'
mutate "A7..A0 driven in the Idle cycle" $B '
s = s.replace("assign a_oe      = c_aen;", "assign a_oe      = 1\x27b1;")'
mutate "/MEMR and /MEMW swapped" $B '
s = s.replace("assign memr_n    = !memr;\n    assign memw_n    = !memw;", "assign memr_n    = !memw;\n    assign memw_n    = !memr;")'
mutate "/IOR and /IOW outputs swapped" $B '
s = s.replace("assign ior_n_out = !ior_o;\n    assign iow_n_out = !iow_o;", "assign ior_n_out = !iow_o;\n    assign iow_n_out = !ior_o;")'
mutate "/EOP taken active high" $B '
s = s.replace("dreq, hlda, ready, !eop_n};", "dreq, hlda, ready, eop_n};")'
mutate "a memory-to-memory read taken before READY is sampled" $B '
s = s.replace(".mem_done(mem_req && clk_en && rdy_smp && s_ready)", ".mem_done(mem_req)")'

mut_done
