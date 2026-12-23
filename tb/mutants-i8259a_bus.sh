#!/usr/bin/env bash
# mutants-i8259a_bus.sh - pin-level defects; tb_i8259a_bus must fail.
#
# The defects a model of a clockless part's strobes grows: the data bus
# driven without /CS, a read or write taken without /CS, a write's data
# or A0 taken after /WR rose or at the wrong edge, the INTA pulse taken
# at its trailing edge or gated by /CS, the byte of a pulse or of a poll
# not held for the strobe, the CAS inputs ignored, and EN's sense.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8259a_bus
MUT_TB=tb/tb_i8259a_bus.cpp
MUT_SRC="common/rc_sync.sv i8259a/i8259a.sv i8259a/i8259a_bus.sv"
MUT_INC="common i8259a"
F=i8259a/i8259a_bus.sv
mut_init

mutate "D driven without /CS" $F '
s = s.replace("wire rd_now = !cs_n && !rd_n;", "wire rd_now = !rd_n;")'
mutate "a read with /CS high takes the poll" $F '
s = s.replace("wire rd_fall   = !m2[12] && prev[11] && !m2[11];", "wire rd_fall   = prev[11] && !m2[11];")'
mutate "a write with /CS high is taken" $F '
s = s.replace("wire wr_end    = !prev[12] && !prev[10] && m2[10];", "wire wr_end    = !prev[10] && m2[10];")'
mutate "write data taken after /WR rose" $F '
s = s.replace(".din(prev[7:0])", ".din(m2[7:0])")'
mutate "write A0 taken from the live pin" $F '
s = s.replace(".a0(wr_end ? prev[8] : rd_fall ? m2[8] : a0)", ".a0(a0)")'
mutate "write taken at the falling edge of /WR" $F '
s = s.replace("wire wr_end    = !prev[12] && !prev[10] && m2[10];", "wire wr_end    = !m2[12] && prev[10] && !m2[10];")'
mutate "INTA taken at its trailing edge" $F '
s = s.replace("wire inta_fall = prev[9] && !m2[9];", "wire inta_fall = !prev[9] && m2[9];")'
mutate "INTA gated by /CS" $F '
s = s.replace("wire inta_fall = prev[9] && !m2[9];", "wire inta_fall = !m2[12] && prev[9] && !m2[9];")'
mutate "the INTA byte not held: the live read mux instead" $F '
s = s.replace("assign d_out     = (ia_drv && !inta_n) ? ia_byte :", "assign d_out     =")'
mutate "the poll word not held for the read" $F '
s = s.replace("rd_held ? rd_byte : core_dout;", "core_dout;")'
mutate "the INTA byte driven only on the strobe clock" $F '
s = s.replace("assign d_oe      = rd_now || (ia_drv && !inta_n);", "assign d_oe      = rd_now || (inta_fall && core_oe);")'
mutate "CAS inputs ignored" $F '
s = s.replace(".cas_in(c2)", ".cas_in(3\x27d0)")'
mutate "EN high while driving" $F '
s = s.replace("assign sp_en_out = !d_oe;", "assign sp_en_out = d_oe;")'

mut_done
