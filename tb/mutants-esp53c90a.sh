#!/usr/bin/env bash
# mutants-esp53c90a.sh - the 53C90A/B built as its neighbours: each defect
# below makes the REGSET = 1 build behave as the 53C90 or as the 53C96
# in one respect, and tb_esp53c90a must fail on each. They change neither
# the 53C90 build nor the 53C96's.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp53c90_tb_top
MUT_TOP_PARAMS=-GREGSET=1
MUT_TB=tb/tb_esp53c90a.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c90_bus.sv scsi/scsi_target.sv $PWD/tb/esp53c90_tb_top.sv"
MUT_INC="common esp53c96 scsi"
F=esp53c96/esp53c96.sv
mut_init

mutate "53C90A config 2 with all eight bits (the 53C96)" $F '
s = s.replace("(REGSET == 1) ? 8\x27h1F : 8\x27h00;", "(REGSET == 1) ? 8\x27hFF : 8\x27h00;")'
mutate "53C90A config 2 absent (the 53C90)" $F '
s = s.replace("(REGSET == 1) ? 8\x27h1F : 8\x27h00;", "(REGSET == 1) ? 8\x27h00 : 8\x27h00;")'
mutate "53C90A keeps the bus ID over reset chip" $F '
s = s.replace("            if (REGSET == 1)\n                cfg1_n[2:0] = 3\x27d0;", "")'
mutate "53C90A without select with ATN3" $F '
s = s.replace("((q0[6:0] == 7\x27h46) && REGSET < 1)", "((q0[6:0] == 7\x27h46) && REGSET < 2)")'
mutate "53C90A with reset ATN" $F '
s = s.replace("((q0[6:0] == 7\x27h1B) && REGSET < 2)", "((q0[6:0] == 7\x27h1B) && REGSET < 1)")'
mutate "53C90A status without INT" $F '
s = s.replace("if (REGSET == 0 && rs == 4\x27h4)", "if (REGSET <= 1 && rs == 4\x27h4)")'
mutate "53C90A FIFO flags without the step" $F '
s = s.replace("if (REGSET == 0 && rs == 4\x27h7)", "if (REGSET <= 1 && rs == 4\x27h7)")'
mutate "53C90A without the RESETO watchdog" $F '
s = s.replace("wire        wd_run = (REGSET < 2) && irq_r && intr[7];", "wire        wd_run = (REGSET < 1) && irq_r && intr[7];")'
mutate "53C90A holds the registers after reset chip" $F '
s = s.replace("rc_lock_n = (REGSET == 0);", "rc_lock_n = (REGSET <= 1);")'
mutate "53C90A has config 3" $F '
s = s.replace("CFG3_BITS = (REGSET >= 2) ? 8\x27hFF : 8\x27h00;", "CFG3_BITS = (REGSET >= 1) ? 8\x27hFF : 8\x27h00;")'

mut_done
