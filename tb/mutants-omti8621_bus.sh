#!/usr/bin/env bash
# mutants-omti8621_bus.sh - put AT-bus cycle defects back; tb_omti8621_bus
# must fail on each.
#
# The decode from the jumpers (the wrong base, W5 and W6 swapped, AEN
# ignored), a read performed on every clock of a long -IOR, a write taken
# at the start of its strobe, -SBHE ignored, SD driven after the strobe,
# -I/O CS16 for every port or during DMA, a -DACK cycle not driven or not
# delivered, and RESET DRV not reaching the core.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=omti8621_bus
MUT_TB=tb/tb_omti8621_bus.cpp
MUT_SRC="common/rc_sync.sv omti8621/omti8621.sv omti8621/omti8621_bus.sv"
MUT_INC="common omti8621"
F=omti8621/omti8621_bus.sv
mut_init

mutate "W22 base \$300, not \$320" $F '
s = s.replace("(w22 ? 8\x27hc8 : 8\x27h68)", "(w22 ? 8\x27hc0 : 8\x27h68)")'
mutate "W5 and W6 swapped" $F '
s = s.replace("{6\x27d0, w6, w5}", "{6\x27d0, w5, w6}")'
mutate "AEN ignored" $F '
s = s.replace("wire       hit_raw = !aen && (sa[9:2] == base);", "wire       hit_raw = (sa[9:2] == base);")'
mutate "a read on every clock of -IOR" $F '
s = s.replace("wire rd_go = (c_rd && !c_rd_q) || (d_rd && !d_rd_q);", "wire rd_go = c_rd || d_rd;")'
mutate "a write taken as its strobe starts" $F '
s = s.replace("wire c_wr_go = c_wr_q && !c_wr;", "wire c_wr_go = c_wr && !c_wr_q;")'
mutate "-SBHE ignored on a read" $F '
s = s.replace(".wide(rd_go ? (s_sbhe && !s_a[0]) : w_wide)", ".wide(rd_go ? !s_a[0] : w_wide)")'
mutate "-SBHE ignored on a write" $F '
s = s.replace("w_wide <= s_sbhe && !s_a[0];", "w_wide <= 1\x27b0;")'
mutate "SD driven after -IOR" $F '
s = s.replace("wire c_drive = c_rd_q && c_rd && hit_raw && !ior_n;", "wire c_drive = c_rd_q;")'
mutate "-DACK read not driven" $F '
s = s.replace("wire d_drive = d_rd_q && d_rd && !dack_n && !ior_n;", "wire d_drive = 1\x27b0;")'
mutate "-DACK write not delivered" $F '
s = s.replace(".wr(c_wr_go || d_wr_go)", ".wr(c_wr_go)")'
mutate "-I/O CS16 for every port" $F '
s = s.replace("assign iocs16_pull = hit_raw && (sa[1:0] == 2\x27d0);", "assign iocs16_pull = hit_raw;")'
mutate "-I/O CS16 with AEN high" $F '
s = s.replace("assign iocs16_pull = hit_raw && (sa[1:0] == 2\x27d0);", "assign iocs16_pull = (sa[9:2] == base) && (sa[1:0] == 2\x27d0);")'
mutate "RESET DRV not reaching the core" $F '
s = s.replace(".rst(rst_s2)", ".rst(1\x27b0)")'

mut_done
