#!/usr/bin/env bash
# mutants-wd33c93_bus_ale.sh - ALE defects; tb_wd33c93_bus_ale must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd33c93_bus
MUT_TB=tb/tb_wd33c93_bus_ale.cpp
MUT_SRC="common/rc_sync.sv wd33c93/wd33c93.sv wd33c93/wd33c93_bus.sv"
MUT_INC="common wd33c93"
MUT_TOP_PARAMS="-GMUXBUS=1"
F=wd33c93/wd33c93_bus.sv
C=wd33c93/wd33c93.sv
mut_init

mutate "ALE address from the last write (the fault this bench found)" $F '
s = s.replace(".din(ale_f ? s_d : wd)", ".din(wd)")'
mutate "address latched on ALE rising" $F '
s = s.replace("wire       ale_f  = prev_ale && !m2[10];", "wire       ale_f  = !prev_ale && m2[10];")'
mutate "ALE ignored: A0 addressing" $C '
s = s.replace("if (ale && MUXBUS)\n                addr <= din;", "if (1\x27b0)\n                addr <= din;")'
mutate "A0 still matters with ALE" $C '
s = s.replace("wire [7:0] ra       = (MUXBUS || a0) ? addr : 8\x27h1F;", "wire [7:0] ra       = a0 ? addr : 8\x27h1F;")'

mut_done
