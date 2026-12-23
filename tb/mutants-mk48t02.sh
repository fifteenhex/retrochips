#!/usr/bin/env bash
# mutants-mk48t02.sh - put MK48T02 defects back; tb_mk48t02 must fail on each.
#
# The defects a timekeeper RAM model is known to grow: a second one
# period long or short, the divider not restarted as W is released, the
# registers dumped while halted or the clock halted with them, W release
# not loading (or loading on any write), fields loaded into the wrong
# counter, ST/KS/FT not latched, FT at the wrong rate or with R set,
# calibration with the wrong sign, minutes or second, or loaded without
# W, BCD carrying in binary, month lengths and leap years, rollovers to
# zero, the clock decode missing an address line, writes landing below
# VPFD, the outputs driven against G, W or Vcc, and the BOK flag.
#
# Not here: W stopping the counters as well as the dump. While W is set
# the counters cannot be seen, and releasing W reloads them from the
# registers and restarts the divider, so no documented behaviour tells
# that defect from the model (only the phase of the 64-minute
# calibration cycle, itself unverified). Tried, and not caught, for that
# reason; see doc/mk48t02.md, "Testing".
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mk48t02
MUT_TB=tb/tb_mk48t02.cpp
MUT_SRC="mk48t02/mk48t02.sv"
MUT_INC="mk48t02"
F=mk48t02/mk48t02.sv
mut_init

# ---- the second and the divider ----
mutate "a second of 32767 periods" $F '
s = s.replace("SEC_LAST = 16\x27d32767;", "SEC_LAST = 16\x27d32766;")'
mutate "a second of 32769 periods" $F '
s = s.replace("SEC_LAST = 16\x27d32767;", "SEC_LAST = 16\x27d32768;")'
mutate "divider not restarted as W is released" $F '
s = s.replace("                year <= treg[7];\n                div <= \x270;", "                year <= treg[7];")'

# ---- R and W ----
mutate "registers dumped while R is set" $F '
s = s.replace("if (!ctrl[7] && !ctrl[6]) begin", "if (!ctrl[7]) begin")'
mutate "registers dumped while W is set" $F '
s = s.replace("if (!ctrl[7] && !ctrl[6]) begin", "if (!ctrl[6]) begin")'
mutate "R stops the clock as well as the dump" $F '
s = s.replace("wire        run     = osc_en && !st_l;", "wire        run     = osc_en && !st_l && !ctrl[6];")'
mutate "any control write without W loads the counters" $F '
s = s.replace("&& ctrl[7] && !din[7];", "&& !din[7];")'
mutate "W release does not load the counters" $F '
s = s.replace("&& ctrl[7] && !din[7];", "&& ctrl[7] && !din[7] && 1\x27b0;")'
mutate "W release loads minutes from the seconds register" $F '
s = s.replace("min <= treg[2][6:0];", "min <= treg[1][6:0];")'
mutate "W release loads the date from the day register" $F '
s = s.replace("date <= treg[5][5:0];", "date <= treg[4][5:0];")'
mutate "W release loads the month from the date register" $F '
s = s.replace("month <= treg[6][4:0];", "month <= treg[5][4:0];")'
mutate "dump puts the month in the date register" $F '
s = s.replace("treg[5] <= {2\x27b00, n_date};", "treg[5] <= {3\x27b000, n_month};")'
mutate "dump of the year lost" $F '
s = s.replace("treg[7] <= n_year;", "")'
mutate "a processor write to a clock register ignored" $F '
s = s.replace("                end else\n                    treg[idx_w] <= din;", "                end")'

# ---- ST, KS, FT ----
mutate "ST ignored" $F '
s = s.replace("wire        run     = osc_en && !st_l;", "wire        run     = osc_en;")'
mutate "ST not latched as W is released" $F '
s = s.replace("st_l <= treg[1][7];", "st_l <= 1\x27b0;")'
mutate "KS not latched" $F '
s = s.replace("ks_l <= treg[3][7];", "ks_l <= 1\x27b0;")'
mutate "FT not latched" $F '
s = s.replace("ft_l <= treg[4][6];", "ft_l <= 1\x27b0;")'
mutate "FT not dumped into day bit 6" $F '
s = s.replace("treg[4] <= {1\x27b0, ft_l, 3\x27b000, n_day};", "treg[4] <= {5\x27b00000, n_day};")'
mutate "FT at 1024 Hz" $F '
s = s.replace("dout = {treg[1][7:1], div[5]};", "dout = {treg[1][7:1], div[4]};")'
mutate "FT output with R set too" $F '
s = s.replace("idx_r == 3\x27d1 && ft_l && !ctrl[6])", "idx_r == 3\x27d1 && ft_l)")'

# ---- calibration ----
mutate "calibration sign inverted" $F '
s = s.replace("cal_l[5] ? SEC_LAST - CAL : SEC_LAST + CAL", "cal_l[5] ? SEC_LAST + CAL : SEC_LAST - CAL")'
mutate "calibration n minutes, not 2n" $F '
s = s.replace("(calmin < {cal_l[4:0], 1\x27b0})", "(calmin < {1\x27b0, cal_l[4:0]})")'
mutate "every second of a calibrated minute altered" $F '
s = s.replace("(calmin < {cal_l[4:0], 1\x27b0}) &&\n                          (sec == 7\x27h00);", "(calmin < {cal_l[4:0], 1\x27b0});")'
mutate "calibration loaded by any control write" $F '
s = s.replace("if (din[7]) cal_l <= din[5:0];", "cal_l <= din[5:0];")'
mutate "calibration never loaded" $F '
s = s.replace("if (din[7]) cal_l <= din[5:0];", "")'
mutate "64-minute cycle counts seconds" $F '
s = s.replace("if (c_min) calmin <= calmin + 6\x27d1;", "calmin <= calmin + 6\x27d1;")'
mutate "64-minute cycle never advances" $F '
s = s.replace("if (c_min) calmin <= calmin + 6\x27d1;", "")'
mutate "calibration by 64 periods, not CAL_CYCLES" $F '
s = s.replace("CAL      = 16\x27(CAL_CYCLES);", "CAL      = 16\x27(CAL_CYCLES / 2);")'

# ---- calendar ----
mutate "BCD carries at A, not after 9" $F '
s = s.replace("(v[3:0] >= 4\x27d9)", "(v[3:0] >= 4\x27d10)")'
mutate "seconds wrap at 60" $F '
s = s.replace("if (sec >= 7\x27h59) begin", "if (sec >= 7\x27h60) begin")'
mutate "minutes wrap at 58" $F '
s = s.replace("if (min >= 7\x27h59) begin", "if (min >= 7\x27h58) begin")'
mutate "hours wrap at 24" $F '
s = s.replace("if (hour >= 6\x27h23) begin", "if (hour >= 6\x27h24) begin")'
mutate "day 7 -> 0" $F '
s = s.replace("(day >= 3\x27d7) ? 3\x27d1", "(day >= 3\x27d7) ? 3\x27d0")'
mutate "day wraps after 6" $F '
s = s.replace("(day >= 3\x27d7) ? 3\x27d1", "(day >= 3\x27d6) ? 3\x27d1")'
mutate "day does not advance" $F '
s = s.replace("n_day  = (day >= 3\x27d7) ? 3\x27d1 : day + 3\x27d1;", "")'
mutate "date wraps to 0" $F '
s = s.replace("n_date = 6\x27h01;", "n_date = 6\x27h00;")'
mutate "month wraps to 0" $F '
s = s.replace("n_month = 5\x27h01;", "n_month = 5\x27h00;")'
mutate "thirteen months" $F '
s = s.replace("if (month >= 5\x27h12) begin", "if (month >= 5\x27h13) begin")'
mutate "year 99 -> A0" $F '
s = s.replace("(year >= 8\x27h99) ? 8\x27h00 : bcd_inc(year)", "bcd_inc(year)")'
mutate "year does not advance" $F '
s = s.replace("n_year  = (year >= 8\x27h99) ? 8\x27h00 : bcd_inc(year);", "")'
mutate "November has 31 days (binary 11)" $F '
s = s.replace("5\x27h04, 5\x27h06, 5\x27h09, 5\x27h11:", "5\x27h04, 5\x27h06, 5\x27h09, 5\x27d11:")'
mutate "April has 31 days" $F '
s = s.replace("5\x27h04, 5\x27h06, 5\x27h09, 5\x27h11:", "5\x27h06, 5\x27h09, 5\x27h11:")'
mutate "February always 28" $F '
s = s.replace("mlen = leap ? 6\x27h29 : 6\x27h28;", "mlen = 6\x27h28;")'
mutate "February always 29" $F '
s = s.replace("mlen = leap ? 6\x27h29 : 6\x27h28;", "mlen = 6\x27h29;")'
mutate "00 is not a leap year (a century rule)" $F '
s = s.replace("(year[3:0] == 4\x27d0 || year[3:0] == 4\x27d4", "((year[3:0] == 4\x27d0 && year[7:4] != 4\x27d0) || year[3:0] == 4\x27d4")'
mutate "leap year from the units digit alone (binary)" $F '
s = s.replace("wire leap = year[4] ?", "wire leap = 1\x27b0 ?")'
mutate "leap years 2 and 6 in an even decade" $F '
s = s.replace("wire leap = year[4] ?", "wire leap = !year[4] ?")'

# ---- decode, power ----
mutate "clock decode ignores the top address line" $F '
s = s.replace("wire        top_w = &addr[ABITS-1:3];", "wire        top_w = &addr[ABITS-2:3];")'
mutate "writes land below VPFD" $F '
s = s.replace("wire        wr_ok = wr && vcc_ok;", "wire        wr_ok = wr;")'
mutate "outputs driven below VPFD" $F '
s = s.replace("assign dout_oe = cs && oe && !we && vcc_ok;", "assign dout_oe = cs && oe && !we;")'
mutate "outputs driven with G high" $F '
s = s.replace("assign dout_oe = cs && oe && !we && vcc_ok;", "assign dout_oe = cs && !we && vcc_ok;")'
mutate "outputs driven during a write" $F '
s = s.replace("assign dout_oe = cs && oe && !we && vcc_ok;", "assign dout_oe = cs && oe && vcc_ok;")'
mutate "BOK never set" $F '
s = s.replace("if (vcc_ok && !vcc_q) bok <= !bat_ok;", "if (vcc_ok && !vcc_q) bok <= 1\x27b0;")'
mutate "BOK set by a good battery" $F '
s = s.replace("if (vcc_ok && !vcc_q) bok <= !bat_ok;", "if (vcc_ok && !vcc_q) bok <= bat_ok;")'
mutate "BOK never cleared by the blocked write" $F '
s = s.replace("else if (wr_ok && bok) bok <= 1\x27b0;", "")'

mutate "a dump the Read bit held off is never made up" $F '
s = s.replace("if (ctrl[6] && !ctrl[7]) pend <= 1\x27b1;", "if (1\x27b0) pend <= 1\x27b1;")'
mut_done
