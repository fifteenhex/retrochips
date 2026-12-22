#!/usr/bin/env bash
# mutants-wd1770.sh - the WD1770's stepping rates; tb_wd1770 must fail.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd1772
MUT_TOP_PARAMS="-GWD1770=1"
MUT_TB=tb/tb_wd1770.cpp
MUT_SRC="common/rc_sync.sv wd1772/wd1772.sv"
MUT_INC="wd1772 common"
F=wd1772/wd1772.sv
mut_init

r() { mutate "$1" $F "s = s.replace($2, $3, 1)"; }

r "WD1770 rate 00 = 2 ms" '"(cmd[1:0] == 2\x27d0) ? 18\x27d48000"' '"(cmd[1:0] == 2\x27d0) ? 18\x27d16000"'
r "WD1770 rate 01 = 6 ms" '"(cmd[1:0] == 2\x27d1) ? 18\x27d96000"' '"(cmd[1:0] == 2\x27d1) ? 18\x27d48000"'
r "WD1770 rate 10 = 30 ms" '"(cmd[1:0] == 2\x27d2) ? 18\x27d160000 : 18\x27d240000"' '"(cmd[1:0] == 2\x27d2) ? 18\x27d240000 : 18\x27d240000"'
r "WD1770 rate 11 = 20 ms" '"(cmd[1:0] == 2\x27d2) ? 18\x27d160000 : 18\x27d240000"' '"(cmd[1:0] == 2\x27d2) ? 18\x27d160000 : 18\x27d160000"'
r "WD1770 settling 15 ms" '"SETTLE = WD1770 ? 18\x27d240000"' '"SETTLE = WD1770 ? 18\x27d120000"'
r "parameter ignored" '"wire [17:0] rate = WD1770 ?"' '"wire [17:0] rate = 1\x27b0 ?"'

mut_done
