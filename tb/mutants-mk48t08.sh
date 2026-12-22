#!/usr/bin/env bash
# mutants-mk48t08.sh - defects in what the MK48T08 build changes;
# tb_mk48t08 (tb_mk48t02.cpp with MK48T08 defined) must fail on each.
#
# The parameters reaching too little of the core: the clock decode fixed
# at the 2K part's address, the kick start bit kept where the MK48T08
# has none, the calibration step fixed at the MK48T02's 128 cycles.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mk48t02
MUT_TOP_PARAMS="-GABITS=13 -GKICK_START=0 -GCAL_CYCLES=256"
MUT_TB=tb/tb_mk48t08.cpp
MUT_SRC="mk48t02/mk48t02.sv"
MUT_INC="mk48t02"
F=mk48t02/mk48t02.sv
mut_init

mutate "clock decode fixed at the 2K part (A10..A3)" $F '
s = s.replace("wire        top_w = &addr[ABITS-1:3];", "wire        top_w = &addr[10:3];")'
mutate "read decode fixed at the 2K part" $F '
s = s.replace("wire       top_r = &a_q[ABITS-1:3];", "wire       top_r = &a_q[10:3];")'
mutate "kick start bit kept on the MK48T08" $F '
s = s.replace("wire ks_v = KICK_START ? ks_l : 1\x27b0;", "wire ks_v = ks_l;")'
mutate "calibration step fixed at 128 cycles" $F '
s = s.replace("CAL      = 16\x27(CAL_CYCLES);", "CAL      = 16\x27d128;")'
mutate "RAM writes decode only A10..A0" $F '
s = s.replace("if (wr_go && !top_w) mem[addr] <= din;", "if (wr_go && !top_w) mem[{2\x27b00, addr[10:0]}] <= din;")'
mutate "RAM reads decode only A10..A0" $F '
s = s.replace("mem_q <= mem[addr];", "mem_q <= mem[{2\x27b00, addr[10:0]}];")'

mut_done
