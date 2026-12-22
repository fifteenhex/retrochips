#!/usr/bin/env bash
# mutants-ym2149_bus.sh - bus-cycle defects; tb_ym2149_bus must fail.
#
# One of Table 1's codes decoded wrongly, the address or data taken as
# the mode begins or after it ends, a transient code between two modes
# taken for a mode, the bus held after the pins leave read, CLOCK taken on
# both edges, /SEL or /RESET not connected, A8 and /A9 crossed.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ym2149_bus
MUT_TB=tb/tb_ym2149_bus.cpp
MUT_SRC="ym2149/ym2149.sv ym2149/ym2149_bus.sv"
MUT_INC="ym2149"
F=ym2149/ym2149_bus.sv
mut_init

mutate "001 not an address code" $F '
s = s.replace("3\x27b001, 3\x27b100, 3\x27b111: decode = M_ADDR;", "3\x27b100, 3\x27b111: decode = M_ADDR;")'
mutate "100 not an address code" $F '
s = s.replace("3\x27b001, 3\x27b100, 3\x27b111: decode = M_ADDR;", "3\x27b001, 3\x27b111: decode = M_ADDR;")'
mutate "111 not an address code" $F '
s = s.replace("3\x27b001, 3\x27b100, 3\x27b111: decode = M_ADDR;", "3\x27b001, 3\x27b100: decode = M_ADDR;")'
mutate "101 decoded as write" $F '
s = s.replace("3\x27b110:                 decode = M_WRITE;", "3\x27b110, 3\x27b101:        decode = M_WRITE;")'
mutate "010 decoded as read" $F '
s = s.replace("3\x27b011:                 decode = M_READ;", "3\x27b011, 3\x27b010:        decode = M_READ;")'
mutate "a mode counts after two stable clocks" $F '
s = s.replace("parameter int         SETTLE = 3", "parameter int         SETTLE = 2")'
mutate "snapshot follows the pins after the mode ends" $F '
s = s.replace("if (raw == mode || leaving) snap <= m2[9:0];", "snap <= m2[9:0];")'
mutate "snapshot not taken on the clock a mode settles" $F '
s = s.replace("if (raw == mode || leaving) snap <= m2[9:0];", "if (raw == mode) snap <= m2[9:0];")'
mutate "address latched as the mode begins" $F '
s = s.replace("wire lat = leaving && (mode == M_ADDR);", "wire lat = leaving && (cand == M_ADDR);")'
mutate "write taken as the mode begins" $F '
s = s.replace("wire wr  = leaving && (mode == M_WRITE);", "wire wr  = leaving && (cand == M_WRITE);")'
mutate "bus held until the mode settles (no pin term)" $F '
s = s.replace("assign da_oe  = core_oe && (decode(bdir, bc2, bc1) == M_READ);", "assign da_oe  = core_oe;")'
mutate "bus driven before the read settles (pin term only)" $F '
s = s.replace("assign da_oe  = core_oe && (decode(bdir, bc2, bc1) == M_READ);", "assign da_oe  = (decode(bdir, bc2, bc1) == M_READ);")'
mutate "CLOCK on both edges" $F '
s = s.replace(".clk_en(clk_s[1] && !clk_s[2])", ".clk_en(clk_s[1] != clk_s[2])")'
mutate "/SEL pin not connected" $F '
s = s.replace(".sel_n(sel_s[1])", ".sel_n(1\x27b1)")'
mutate "/RESET pin not connected" $F '
s = s.replace("wire rst = !res_s[1];", "wire rst = 1\x27b0;")'
mutate "A8 and /A9 crossed" $F '
s = s.replace(".a8(snap[9]), .a9_n(snap[8])", ".a8(snap[8]), .a9_n(snap[9])")'
mutate "ports crossed at the synchroniser" $F '
s = s.replace(".ioa_in(io_s2[7:0])", ".ioa_in(io_s2[15:8])")'

mut_done
