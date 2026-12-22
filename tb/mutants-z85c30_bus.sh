#!/usr/bin/env bash
# mutants-z85c30_bus.sh - bus-protocol defects; tb_z85c30_bus must fail.
#
# The defects a model of the SCC's asynchronous bus grows: /CE ignored,
# the drivers left on after /RD, a read value that follows the core
# after the access moved the pointer, write data or A//B sampled at the
# wrong edge, no /RD-and-/WR reset, an acknowledge that needs /CE, a
# /WR that is not ignored during INTACK.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=z85c30_bus
MUT_TB=tb/tb_z85c30_bus.cpp
MUT_SRC="common/rc_sync.sv z85c30/z85c30_chan.sv z85c30/z85c30.sv z85c30/z85c30_bus.sv"
MUT_INC="common z85c30"
F=z85c30/z85c30_bus.sv
mut_init

mutate "/CE ignored on a read" $F '
s = s.replace("wire rd_now   = rd_s && (ce_s || !intack_l);", "wire rd_now   = rd_s;")'
mutate "/CE ignored on a write" $F '
s = s.replace("wire wr_now   = wr_s && ce_s && intack_l;", "wire wr_now   = wr_s && intack_l;")'
mutate "drivers held on the synchronised strobe only" $F '
s = s.replace("assign d_oe  = held_oe && rd_now && rd_pin;", "assign d_oe  = held_oe && rd_now;")'
mutate "read value not held (follows the core)" $F '
s = s.replace("assign d_out = held;", "assign d_out = core_dout;")'
mutate "write taken at the start of /WR" $F '
s = s.replace(".cs(rd_start || wr_end)", ".cs(rd_start || wr_start)")'
mutate "A//B for a write sampled at the end" $F '
s = s.replace(".ab(rd_start ? m2[9] : wr_sel[1])", ".ab(m2[9])")'
mutate "no reset from /RD and /WR together" $F '
s = s.replace("wire hw_rst = por || (rd_s && wr_s);", "wire hw_rst = por;")'
mutate "acknowledge needs /CE" $F '
s = s.replace("wire rd_now   = rd_s && (ce_s || !intack_l);", "wire rd_now   = rd_s && ce_s;")'
mutate "/INTACK never latched" $F '
s = s.replace("else if (pclk_en) intack_l <= intack_n;", "else if (pclk_en) intack_l <= 1\x27b1;")'
mutate "/WR taken during INTACK" $F '
s = s.replace("wire wr_now   = wr_s && ce_s && intack_l;", "wire wr_now   = wr_s && ce_s;")'

mut_done
