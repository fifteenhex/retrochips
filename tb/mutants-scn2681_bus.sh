#!/usr/bin/env bash
# mutants-scn2681_bus.sh - pin-level defects; tb_scn2681_bus must fail.
#
# The access taken as the cycle begins instead of as it ends, the
# direction or address taken live instead of as it stood, CEN ignored by
# the cycle or by the data drivers, D7..D0 driven on writes or after RDN
# rises, X1/CLK counted on both edges, the RESET pin ignored, and RxD/IP
# crossed. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=scn2681_bus
MUT_TB=tb/tb_scn2681_bus.cpp
MUT_SRC="common/rc_sync.sv scn2681/scn2681_clksel.sv scn2681/scn2681_ct.sv scn2681/scn2681_chan.sv scn2681/scn2681.sv scn2681/scn2681_bus.sv"
MUT_INC="common scn2681"
F=scn2681/scn2681_bus.sv
mut_init

mutate "access at the start of the cycle" $F '
s = s.replace("wire       stb    = on_was && !on_now;", "wire       stb    = !on_was && on_now;")'
mutate "CEN ignored by the cycle" $F '
s = s.replace("wire       on_now = !cen_s && (!rdn_s || !wrn_s);", "wire       on_now = !rdn_s || !wrn_s;")' \
    $F 's = s.replace("wire       on_was = !prev[15] && (!prev[14] || !prev[13]);", "wire       on_was = !prev[14] || !prev[13];")'
mutate "D driven without CEN" $F '
s = s.replace("assign d_oe = !cen_n && !rdn && core_oe && !cen_s && !rdn_s;", "assign d_oe = !rdn && !rdn_s;")'
mutate "D driven until the synchronised RDN rises" $F '
s = s.replace("assign d_oe = !cen_n && !rdn && core_oe && !cen_s && !rdn_s;", "assign d_oe = core_oe && !cen_s && !rdn_s;")'
mutate "D driven on writes" $F '
s = s.replace("assign d_oe = !cen_n && !rdn && core_oe && !cen_s && !rdn_s;", "assign d_oe = !cen_n && core_oe && !cen_s;")' \
    $F 's = s.replace(".cs(stb ? 1\x27b1 : on_now), .rw(stb ? a_rw : !rdn_s),", ".cs(stb ? 1\x27b1 : on_now), .rw(stb ? a_rw : 1\x27b1),")'
mutate "direction taken from WRN after the cycle" $F '
s = s.replace("wire       a_rw = !prev[14];", "wire       a_rw = wrn_s;")'
mutate "X1/CLK on both edges" $F '
s = s.replace("wire       x1_en  = x1_s && !prev[16];", "wire       x1_en  = x1_s != prev[16];")'
mutate "RESET pin ignored" $F '
s = s.replace(".clk, .rst(rst_s), .x1_en,", ".clk, .rst(1\x27b0), .x1_en,")'
mutate "IP pins taken from the wrong bits" $F '
s = s.replace(".ip(m2[6:0]),", ".ip(m2[7:1]),")'

mut_done
