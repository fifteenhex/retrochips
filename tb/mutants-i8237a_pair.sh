#!/usr/bin/env bash
# mutants-i8237a_pair.sh - put back the defects that break a cascade;
# tb_i8237a_pair (two cores wired as a PC/AT's) must fail on each.
#
# The list: a cascade service that never ends or ends without letting
# DACK go, a cascade channel that makes transfers of its own or drives
# AEN, no DACK to the second-level chip, HRQ dropped during a cascade,
# fixed priority reversed, and the controller disable ignored.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8237a_pair_tb_top
MUT_TB=tb/tb_i8237a_pair.cpp
MUT_SRC="i8237a/i8237a.sv $PWD/tb/i8237a_pair_tb_top.sv"
MUT_INC="i8237a"
F=i8237a/i8237a.sv
mut_init

mutate "a cascade service never ends" $F '
s = s.replace("SC:  if (!req[ch]) nxt = SI;", "SC:  if (1\x27b0) nxt = SI;")'
mutate "DACK kept after a cascade ends" $F '
s = s.replace("                if (st == SC && nxt == SI) dack_act <= 1\x27b0;\n", "")'
mutate "cascade mode makes transfers" $F '
s = s.replace("if (mode[pick][5:4] == 2\x27b11)    nxt = SC;", "if (1\x27b0)    nxt = SC;")'
mutate "AEN in a cascade service" $F '
s = s.replace("assign aen     = in_xfer;", "assign aen     = in_xfer || st == SC;")'
mutate "no DACK for a cascade" $F '
s = s.replace("                    if (nxt == SC) dack_act <= 1\x27b1;\n", "")'
mutate "HRQ dropped during a cascade" $F '
s = s.replace("assign hrq = st != SI;", "assign hrq = st != SI && st != SC;")'
mutate "a cascade ends as soon as it starts" $F '
s = s.replace("SC:  if (!req[ch]) nxt = SI;", "SC:  nxt = SI;")'
mutate "fixed priority reversed (3 highest)" $F '
s = s.replace("c = c_rot ? 2\x27(prio + 2\x27(k)) : 2\x27(k);", "c = c_rot ? 2\x27(prio + 2\x27(k)) : 2\x27(3 - k);")'
mutate "controller disable ignored" $F '
s = s.replace("SI:  if (!c_dis && pick_any) nxt = S0;", "SI:  if (pick_any) nxt = S0;")'
mutate "a channel served while another holds the bus" $F '
s = s.replace("            SC:  if (!req[ch]) nxt = SI;", "            SC:  if (!req[ch] || (pick_any && pick != ch)) nxt = SI;")'

mut_done
