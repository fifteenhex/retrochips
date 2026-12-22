#!/usr/bin/env bash
# mutants-wd33c93b.sh - defects in what the B adds and in direct (ALE)
# addressing; tb_wd33c93b (the B build on a multiplexed bus) must fail on
# each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd33c93
MUT_TB=tb/tb_wd33c93b.cpp
MUT_SRC="common/rc_sync.sv wd33c93/wd33c93.sv"
MUT_INC="common wd33c93"
MUT_TOP_PARAMS="-GWD33C93B=1 -GMUXBUS=1 -GMICROCODE=90"
F=wd33c93/wd33c93.sv
mut_init

mutate "no FFE" $F '
s = s.replace("wire       ffe      = WD33C93B && xact &&", "wire       ffe      = 1\x27b0 && xact &&")'
mutate "FFE at bit 3 (application note E062-B)" $F '
s = s.replace("{int_r, lci, busy_l2, cip || st == S_RST, 1\x27b0, ffe, pe, dbr}", "{int_r, lci, busy_l2, cip || st == S_RST, ffe, 1\x27b0, pe, dbr}")'
mutate "FFE is FIFO empty both ways" $F '
s = s.replace("(xin ? fcnt == 4\x27d12 : fcnt == 4\x27d0)", "(fcnt == 4\x27d0)")'
mutate "Queue Tag not stored" $F '
s = s.replace("8\x27h1A: if (WD33C93B) qtag <= din;", "8\x27h1A: ;")'
mutate "RAF does not load the revision" $F '
s = s.replace("cdb[0] <= 8\x27(MICROCODE);       // B chapter p.24", "cdb[0] <= 8\x27h00;")'
mutate "the revision loaded without RAF" $F '
s = s.replace("if (WD33C93B && own_id[5])\n                            cdb[0] <= 8\x27(MICROCODE);", "if (WD33C93B)\n                            cdb[0] <= 8\x27(MICROCODE);")'
mutate "DF ignored" $F '
s = s.replace("wire       df       = WD33C93B && dest[5];", "wire       df       = 1\x27b0;")'
mutate "ALE ignored" $F '
s = s.replace("if (ale && MUXBUS)\n                addr <= din;", "if (1\x27b0)\n                addr <= din;")'
mutate "Auxiliary Status not at 1F with ALE" $F '
s = s.replace("8\x27h1F: dout = aux;", "8\x27h1F: dout = 8\x27hFF;")'
mutate "A0 still selects with ALE" $F '
s = s.replace("wire [7:0] ra       = (MUXBUS || a0) ? addr : 8\x27h1F;", "wire [7:0] ra       = a0 ? addr : 8\x27h1F;")'

mut_done
