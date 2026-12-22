#!/usr/bin/env bash
# mutants-via6522_bus.sh - bus-protocol defects; tb_via6522_bus must fail.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=via6522_bus
MUT_TB=tb/tb_via6522_bus.cpp
MUT_SRC="common/rc_sync.sv via6522/via6522.sv via6522/via6522_bus.sv"
MUT_INC="common via6522"
F=via6522/via6522_bus.sv
mut_init

mutate "/CS2 ignored" $F '
s = s.replace("wire       a_cs = prev[14] && !prev[13];", "wire       a_cs = prev[14];")'
mutate "D driven whenever selected, PHI2 low too" $F '
s = s.replace("assign d_oe  = phi2 && phi2_s && core_oe;", "assign d_oe  = core_oe;")'
mutate "D held on the synchronised PHI2 only" $F '
s = s.replace("assign d_oe  = phi2 && phi2_s && core_oe;", "assign d_oe  = phi2_s && core_oe;")'
mutate "access on the rising edge of PHI2" $F '
s = s.replace("wire phi2_fall = prev[15] && !phi2_s;", "wire phi2_fall = !prev[15] && phi2_s;")'
mutate "access uses the bus after PHI2 fell" $F '
s = s.replace("wire [7:0] a_d  = prev[7:0];", "wire [7:0] a_d  = m1[7:0];")'
mutate "timers count only selected cycles" $F '
s = s.replace(".phi2_en(phi2_fall)", ".phi2_en(phi2_fall && a_cs)")'

mut_done
