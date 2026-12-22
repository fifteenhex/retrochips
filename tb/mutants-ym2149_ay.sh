#!/usr/bin/env bash
# mutants-ym2149_ay.sh - AY-3-8910 build defects; tb_ym2149_ay must fail.
#
# The YM2149's features leaking into the AY build: a 32-step envelope,
# its step of 8 EP, 5-bit fixed levels, the /SEL divider.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ym2149
MUT_TOP_PARAMS="-GAY=1"
MUT_TB=tb/tb_ym2149_ay.cpp
MUT_SRC="ym2149/ym2149.sv"
MUT_INC="ym2149"
F=ym2149/ym2149.sv
mut_init

mutate "AY envelope of 32 levels" $F '
s = s.replace("EMAX = AY ? 5\x27d15 : 5\x27d31;", "EMAX = 5\x27d31;")'
mutate "AY envelope steps every 8 EP" $F '
s = s.replace("wire etick  = AY ? tick16 : tick8;", "wire etick  = tick8;")'
mutate "AY fixed level as 2L + 1" $F '
s = s.replace("wire [4:0] fixed = AY ? {amp[i][3:0], 1\x27b0}", "wire [4:0] fixed = AY ? {amp[i][3:0], 1\x27b1}")'
mutate "AY envelope level in bits 3..0" $F '
s = s.replace("wire [4:0] env_lvl = AY ? {env[3:0], 1\x27b0} : env;", "wire [4:0] env_lvl = env;")'
mutate "AY has the /SEL divider" $F '
s = s.replace("wire mtick  = clk_en && (AY || sel_n || half);", "wire mtick  = clk_en && (sel_n || half);")'

mut_done
