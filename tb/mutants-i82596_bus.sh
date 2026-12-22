#!/usr/bin/env bash
# mutants-i82596_bus.sh - bus-cycle defects; tb_i82596_bus must fail on each.
#
# The 82596CA's own bus (pin descriptions, 1996 Networking databook pp.
# 1-66 to 1-69): ADS for one clock, BLAST, RDY and BRDY with wait
# states, BOFF and its restart, AHOLD, HOLD/HLDA, data parity and PCHK,
# LOCK over a counter's read and write, the data bus direction, PORT.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i82596_bus
MUT_TB=tb/tb_i82596_bus.cpp
MUT_SRC="common/rc_sync.sv i82596/i82596_pkg.sv i82596/i82596_fifo.sv i82596/i82596_tx.sv i82596/i82596_rx.sv i82596/i82596_cu.sv i82596/i82596_ru.sv i82596/i82596.sv i82596/i82596_bus.sv"
MUT_INC="common i82596"
mut_init

mutate "ADS held into T2" i82596/i82596_bus.sv '
s = s.replace("            B_T1, B_T2: begin\n                ads_n <= 1\x27b1;", "            B_T1, B_T2: begin\n                ads_n <= (s == B_T1) ? 1\x27b0 : 1\x27b1;")'
mutate "BLAST never asserted" i82596/i82596_bus.sv '
s = s.replace("                    blast_n <= 1\x27b0;", "                    blast_n <= 1\x27b1;")'
mutate "RDY ignored" i82596/i82596_bus.sv '
s = s.replace("end else if (s_rdy || s_brdy) begin", "end else if (s_brdy) begin")'
mutate "BRDY ignored" i82596/i82596_bus.sv '
s = s.replace("end else if (s_rdy || s_brdy) begin", "end else if (s_rdy) begin")'
mutate "no wait states" i82596/i82596_bus.sv '
s = s.replace("end else if (s_rdy || s_brdy) begin", "end else if (1\x27b1) begin")'
mutate "BOFF ignored" i82596/i82596_bus.sv '
s = s.replace("if (s_boff) begin", "if (1\x27b0) begin")'
mutate "BOFF: restart without ADS" i82596/i82596_bus.sv '
s = s.replace("                if (!s_boff) begin\n                    ads_n <= 1\x27b0;", "                if (!s_boff) begin\n                    ads_n <= 1\x27b1;")'
mutate "AHOLD does not float the address" i82596/i82596_bus.sv '
s = s.replace("assign a_oe    = own && s != B_BOFF && !s_ahold;", "assign a_oe    = own && s != B_BOFF;")'
mutate "a cycle starts under AHOLD" i82596/i82596_bus.sv '
s = s.replace("                if (s_hlda && !s_ahold) begin", "                if (s_hlda) begin")'
mutate "a cycle starts without HLDA" i82596/i82596_bus.sv '
s = s.replace("                if (s_hlda && !s_ahold) begin", "                if (!s_ahold) begin")'
mutate "back-to-back cycles without HLDA" i82596/i82596_bus.sv '
s = s.replace("if (mem_req && s_hlda && !s_ahold) begin", "if (mem_req && !s_ahold) begin")'
mutate "odd parity written" i82596/i82596_bus.sv '
s = s.replace("par = {^d[31:24], ^d[23:16], ^d[15:8], ^d[7:0]};", "par = ~{^d[31:24], ^d[23:16], ^d[15:8], ^d[7:0]};")'
mutate "PCHK never asserted" i82596/i82596_bus.sv '
s = s.replace("PCHK_n <= ((par(d_s) ^ dp_s) & ~be_n) == 4\x27d0;", "PCHK_n <= 1\x27b1;")'
mutate "LOCK never asserted" i82596/i82596_bus.sv '
s = s.replace("if (mem_lock) locked <= 1\x27b1;", "if (1\x27b0) locked <= 1\x27b1;")'
mutate "the bus released between locked cycles" i82596/i82596_bus.sv '
s = s.replace("                    if (!mem_lock) begin\n                        HOLD <= 1\x27b0;", "                    if (1\x27b1) begin\n                        HOLD <= 1\x27b0;")'
mutate "data driven on reads" i82596/i82596_bus.sv '
s = s.replace("d_oe <= mem_we;", "d_oe <= 1\x27b1;")'
mutate "PORT taken as a level" i82596/i82596_bus.sv '
s = s.replace(".port_wr(port_fall)", ".port_wr(s_port)")'

mut_done
