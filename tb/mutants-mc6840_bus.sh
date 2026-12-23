#!/usr/bin/env bash
# mutants-mc6840_bus.sh - pin-level defects; tb_mc6840_bus must fail.
#
# A chip select ignored or of the wrong sense, the access taken as E
# rises instead of as it falls, D driven while E is low or on a write,
# /RESET ignored or active high, the clock or gate pins not connected or
# swapped, the register selects in reverse order. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc6840_bus
MUT_TB=tb/tb_mc6840_bus.cpp
MUT_SRC="mc6840/mc6840.sv mc6840/mc6840_bus.sv"
MUT_INC="mc6840"
F=mc6840/mc6840_bus.sv
mut_init

mutate "/CS0 ignored" $F '
s = s.replace("wire       a_cs = !prev[13] && prev[12];", "wire       a_cs = prev[12];")'
mutate "CS1 ignored" $F '
s = s.replace("wire       a_cs = !prev[13] && prev[12];", "wire       a_cs = !prev[13];")'
mutate "/CS0 active high" $F '
s = s.replace("wire       a_cs = !prev[13] && prev[12];", "wire       a_cs = prev[13] && prev[12];")'
mutate "access on the rising edge of E" $F '
s = s.replace("wire e_fall = prev[14] && !e_s;", "wire e_fall = !prev[14] && e_s;")'
mutate "D driven while E is low" $F '
s = s.replace("assign d_oe = e && e_s && core_oe;", "assign d_oe = core_oe;")'
mutate "D driven on any selected cycle" $F '
s = s.replace("assign d_oe = e && e_s && core_oe;", "assign d_oe = e && e_s && live_cs;")'
mutate "/RESET ignored" $F '
s = s.replace(".rst(!m2[6])", ".rst(1\x27b0)")'
mutate "/RESET active high" $F '
s = s.replace(".rst(!m2[6])", ".rst(m2[6])")'
mutate "/C pins not connected" $F '
s = s.replace(".c_n(m2[5:3])", ".c_n(3\x27b111)")'
mutate "/G pins not connected" $F '
s = s.replace(".g_n(m2[2:0])", ".g_n(3\x27b000)")'
mutate "/C and /G swapped" $F '
s = s.replace(".c_n(m2[5:3]), .g_n(m2[2:0])", ".c_n(m2[2:0]), .g_n(m2[5:3])")'
mutate "register selects reversed" $F '
s = s.replace("wire [2:0] a_rs = prev[10:8];", "wire [2:0] a_rs = {prev[8], prev[9], prev[10]};")'
mutate "write data captured as E rises" $F '
s = s.replace("wire [7:0] a_d  = prev[7:0];", "wire [7:0] a_d  = d_rise;")' \
    $F 's = s.replace("    wire e_s    = m2[21];", "    wire e_s    = m2[21];\n    logic [7:0] d_rise;\n    always_ff @(posedge clk) if (!prev[14] && m2[21]) d_rise <= m2[14:7];")'

mut_done
