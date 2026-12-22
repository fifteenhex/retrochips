#!/usr/bin/env bash
# mutants-ns16550_bus.sh - pin-level defects; tb_ns16550_bus must fail.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ns16550_bus
MUT_TB=tb/tb_ns16550_bus.cpp
MUT_SRC="common/rc_sync.sv ns16550/ns16550.sv ns16550/ns16550_bus.sv"
MUT_INC="common ns16550"
F=ns16550/ns16550_bus.sv
mut_init

mutate "/CS2 ignored" $F '
s = s.replace("wire       live_cs = m2[18] && m2[17] && !m2[16];", "wire       live_cs = m2[18] && m2[17];")'
mutate "CS0 ignored" $F '
s = s.replace("wire       live_cs = m2[18] && m2[17] && !m2[16];", "wire       live_cs = m2[17] && !m2[16];")'
mutate "CS1 ignored" $F '
s = s.replace("wire       live_cs = m2[18] && m2[17] && !m2[16];", "wire       live_cs = m2[18] && !m2[16];")'
mutate "/ADS latch always transparent" $F '
s = s.replace("        if (!ads_hi) begin\n            lat_a", "        if (1\x27b1) begin\n            lat_a")'
mutate "/RD ignored" $F '
s = s.replace("wire rd_act = sel && (m2[11] || !m2[10]);", "wire rd_act = sel && m2[11];")'
mutate "RD ignored" $F '
s = s.replace("wire rd_act = sel && (m2[11] || !m2[10]);", "wire rd_act = sel && !m2[10];")'
mutate "/WR ignored" $F '
s = s.replace("wire wr_act = sel && (m2[9]  || !m2[8]);", "wire wr_act = sel && m2[9];")'
mutate "WR ignored" $F '
s = s.replace("wire wr_act = sel && (m2[9]  || !m2[8]);", "wire wr_act = sel && !m2[8];")'
mutate "write at the leading edge of the strobe" $F '
s = s.replace("wire wr_go = wr_q && !wr_act;", "wire wr_go = wr_act && !wr_q;")'
mutate "a read on every clock of the strobe" $F '
s = s.replace("wire rd_go = rd_act && !rd_q;", "wire rd_go = rd_act;")'
mutate "D driven two clocks past the strobe" $F '
s = s.replace("assign d_oe  = rd_q && rd_act && (rd || !rd_n);", "assign d_oe  = rd_q && rd_act;")'
mutate "DDIS follows the select, not the read" $F '
s = s.replace("assign ddis  = !d_oe;", "assign ddis  = !sel;")'
mutate "baud generator on every core clock" $F '
s = s.replace("wire       xin_en  = m2[20] && !prev[1];", "wire       xin_en  = 1\x27b1;")'
mutate "receiver on the internal 16x clock, not the RCLK pin" $F '
s = s.replace(".rclk_baud(1\x27b0)", ".rclk_baud(1\x27b1)")'
mutate "XOUT follows XIN" $F '
s = s.replace("assign xout  = !xin;", "assign xout  = xin;")'
mutate "MR pin ignored" $F '
s = s.replace(".rst(rst_s2)", ".rst(1\x27b0)")'

mut_done
