#!/usr/bin/env bash
# mutants-ncr53c710_bus.sh - put Bus Mode 1 defects back; tb_ncr53c710_bus
# must fail on each: the slave wait states and release, the byte lanes,
# EA, arbitration (BGACK/, the grant), DS/, retry against bus fault, the
# fairness delay, FETCH/.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# this Verilator's precompiled headers exceed mutlib's default 20 MB cap
MUT_FSIZE=${MUT_FSIZE:-262144}
. tb/mutlib.sh

MUT_TOP=ncr53c710_bus
MUT_TB=tb/tb_ncr53c710_bus.cpp
MUT_SRC="common/rc_sync.sv ncr53c710/ncr53c710.sv ncr53c710/ncr53c710_bus.sv"
MUT_INC="common ncr53c710"
MUT_TOP_PARAMS="-GSTO_TICKS=4000"
F=ncr53c710/ncr53c710_bus.sv
mut_init

mutate "two wait states, not three" $F '
s = s.replace("SL_W1: if (bclk_rise) sl <= SL_W2;", "SL_W1: if (bclk_rise) sl <= SL_W3;")'
mutate "SLACK/ not released with AS/" $F '
s = s.replace("if (as_n) sl <= SL_END;", "if (1\x27b0) sl <= SL_END;")'
mutate "byte lanes ignore BIG_LIT/" $F '
s = s.replace("b0 = big ? ~ad : ad;", "b0 = ad;")'
mutate "EA ignored" $F '
s = s.replace("assign sterm_oe    = out_ok && ea && slave_ack;", "assign sterm_oe    = 1\x27b0;")'
mutate "BGACK/ not driven while master" $F '
s = s.replace("assign bgack_oe    = out_ok && own;", "assign bgack_oe    = 1\x27b0;")'
mutate "bus taken without BG/" $F '
s = s.replace("MS_REQ: if (bclk_rise && !bg_s_n && bgack_s_n && as_n && sterm_s_n) begin", "MS_REQ: if (bclk_rise && as_n && sterm_s_n) begin")'
mutate "DS/ never asserted" $F '
s = s.replace("assign ds_n_out    = !m_ds;", "assign ds_n_out    = 1\x27b1;")'
mutate "BERR/ with HALT/ a bus fault, not a retry" $F '
s = s.replace("if (!berr_s_n && !halt_s_n) begin", "if (1\x27b0) begin")'
mutate "BERR/ alone retried" $F '
s = s.replace("            end else if (!berr_s_n) begin\n                c_merr <= 1\x27b1;", "            end else if (!berr_s_n) begin\n                ms <= MS_OWN;")'
mutate "no fairness delay" $F '
s = s.replace("if (gap == 3\x27d4) ms <= MS_IDLE;", "if (1\x27b1) ms <= MS_IDLE;")'
mutate "FETCH/ never asserted" $F '
s = s.replace("assign fetch_n     = !(out_ok && m_req && m_fetch);", "assign fetch_n     = 1\x27b1;")'
mutate "write data not driven" $F '
s = s.replace("assign d_oe        = out_ok && ((own && m_wr && m_as) || slave_rd);", "assign d_oe        = out_ok && slave_rd;")'

mut_done
