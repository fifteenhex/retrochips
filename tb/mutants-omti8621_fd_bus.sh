#!/usr/bin/env bash
# mutants-omti8621_fd_bus.sh - put floppy bus-cycle defects back;
# tb_omti8621_fd_bus must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=omti8621_fd_bus
MUT_TB=tb/tb_omti8621_fd_bus.cpp
MUT_SRC="omti8621/omti8621_fd.sv omti8621/omti8621_fd_bus.sv"
MUT_INC="omti8621"
F=omti8621/omti8621_fd_bus.sv
mut_init

mutate "base with W7 in is \$370" $F '
s = s.replace("w7 ? 7\x27h7e : 7\x27h6e", "w7 ? 7\x27h6e : 7\x27h7e")'
mutate "decode ignores AEN" $F '
s = s.replace("wire       hit_raw = !aen && (sa[9:3] == base);", "wire       hit_raw = (sa[9:3] == base);")'
mutate "decode ignores SA3" $F '
s = s.replace("(sa[9:3] == base)", "(sa[9:4] == base[6:1])")'
mutate "address from the first strobe clock for a write" $F '
s = s.replace("            wa <= s_a;\n", "")'
mutate "write data not held" $F '
s = s.replace("            wd <= s_d;\n", "")'
mutate "write performed at the start of the strobe" $F '
s = s.replace("wire c_wr_go = c_wr_q && !c_wr;", "wire c_wr_go = c_wr && !c_wr_q;")'
mutate "read performed on every clock of the strobe" $F '
s = s.replace("wire rd_go   = (c_rd && !c_rd_q) || (d_rd && !d_rd_q);", "wire rd_go   = c_rd || d_rd;")'
mutate "SD driven after the strobe" $F '
s = s.replace("wire c_drive = c_rd_q && c_rd && hit_raw && !ior_n;", "wire c_drive = c_rd_q && c_rd;")'
mutate "SD not driven for a DMA read" $F '
s = s.replace("wire d_drive = d_rd_q && d_rd && !dack_n && !ior_n;", "wire d_drive = 1\x27b0;")'
mutate "a DMA write not delivered" $F '
s = s.replace(".wr(c_wr_go || d_wr_go)", ".wr(c_wr_go)")'
mutate "T/C not taken from a DMA read" $F '
s = s.replace(".tc(rd_go ? s_tc : w_tc)", ".tc(rd_go ? 1\x27b0 : w_tc)")'
mutate "T/C not taken from a DMA write" $F '
s = s.replace(".tc(rd_go ? s_tc : w_tc)", ".tc(rd_go ? s_tc : 1\x27b0)")'
mutate "T/C sampled for the wrong cycle" $F '
s = s.replace("            w_tc <= s_tc;\n", "")'
mutate "RESET DRV not reaching the core" $F '
s = s.replace(".rst(rst_s2)", ".rst(1\x27b0)")'
mutate "-DACK2 ignored: a DMA cycle taken as a port cycle" $F '
s = s.replace(".dack(rd_go ? d_rd : d_wr_go)", ".dack(1\x27b0)")'

mut_done
