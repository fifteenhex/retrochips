#!/usr/bin/env bash
# mutants-esp53c96_seqlive.sh - the live sequence step undone or wrong;
# tb_esp53c96_seqlive must fail on each.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp53c96_tb_top
MUT_TB=tb/tb_esp53c96_seqlive.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c96_pdma.sv $PWD/tb/esp53c96_tb_top.sv"
MUT_INC="common esp53c96 scsi"
MUT_TOP_PARAMS="-GSEQ_LIVE=1"
F=esp53c96/esp53c96.sv
mut_init

mutate "step 2 not set once selected" $F '
s = s.replace("if (SEQ_LIVE && sel_msgs == 2\x27d0 && !sel_stop) seq_n = 3\x27d2;", "")'
mutate "step 3 not set in the command transfer" $F '
s = s.replace("if (SEQ_LIVE) seq_n = 3\x27d3;", "")'
mutate "step 4 in the command transfer" $F '
s = s.replace("if (SEQ_LIVE) seq_n = 3\x27d3;", "if (SEQ_LIVE) seq_n = 3\x27d4;")'

mut_done
