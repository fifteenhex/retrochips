#!/usr/bin/env bash
# mutants-sc499_bus.sh - put AT-bus layer defects back; tb_sc499_bus must
# fail on each.
#
# The defects a bus layer grows: AEN ignored, an address bit left out of
# the decode, a read performed on every clock of its strobe (a DMA byte
# taken several times), a write taken as the strobe starts (before the
# data is good), the data bus left driven after /IOR, the read value not
# held, T/C dropped, and a /DACK cycle decoded as a register access.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=sc499_bus
MUT_TB=tb/tb_sc499_bus.cpp
MUT_SRC="sc499/sc499.sv sc499/sc499_bus.sv"
MUT_INC="sc499"
F=sc499/sc499_bus.sv
mut_init

mutate "AEN ignored" $F '
s = s.replace("wire s_cs = !s_aen && (s_a[9:2] == BASE[9:2]) && !s_dack;", "wire s_cs = (s_a[9:2] == BASE[9:2]) && !s_dack;")'
mutate "A2 not decoded" $F '
s = s.replace("(s_a[9:2] == BASE[9:2])", "(s_a[9:3] == BASE[9:3])")'
mutate "A8 not decoded" $F '
s = s.replace("(s_a[9:2] == BASE[9:2])", "(s_a[9] == BASE[9] && s_a[7:2] == BASE[7:2])")'
mutate "a read on every clock of its strobe" $F '
s = s.replace("wire rd_go = rd && !rd_q;", "wire rd_go = rd;")'
mutate "a write as its strobe starts" $F '
s = s.replace("wire wr_go = wr_q && !wr;", "wire wr_go = wr && !wr_q;")'
mutate "D driven after /IOR" $F '
s = s.replace("assign d_oe  = rd_q && rd && hold_oe && !ior_n;", "assign d_oe  = rd_q && rd && hold_oe;")'
mutate "read value not held" $F '
s = s.replace("assign d_out = hold;", "assign d_out = core_dout;")'
mutate "T/C dropped" $F '
s = s.replace(".tc(rd_go ? s_tc : (wr_go && w_tc)),", ".tc(1\x27b0),")'
mutate "a /DACK cycle decoded as a register" $F '
s = s.replace("wire s_cs = !s_aen && (s_a[9:2] == BASE[9:2]) && !s_dack;", "wire s_cs = (s_a[9:2] == BASE[9:2]);")'
mutate "D driven for ports that do not answer" $F '
s = s.replace("            hold_oe <= core_oe;", "            hold_oe <= 1\x27b1;")'

mut_done
