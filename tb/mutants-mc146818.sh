#!/usr/bin/env bash
# mutants-mc146818.sh - put MC146818 defects back; tb_mc146818 must fail on each.
#
# The defects an RTC model is known to grow: an update cycle a tick early
# or late, UIP without its 244 us warning, the first update a whole second
# after a divider reset instead of half, a divider ratio or bypass wrong,
# periodic rates off by one tap, the 32.768 kHz RS = 1/2 remapping missed,
# BCD arithmetic carrying in binary, month lengths and leap years,
# 12-hour mode flipping AM/PM at the wrong hour, the alarm's don't-care
# code taken from one bit, register C losing a flag that arrives during
# its read, RESET clearing too much or too little, VRT set by a write.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc146818
MUT_TB=tb/tb_mc146818.cpp
MUT_SRC="mc146818/mc146818.sv"
MUT_INC="mc146818"
F=mc146818/mc146818.sv
mut_init

# ---- divider and update timing ----
mutate "1.048576 MHz bypasses one stage, not two" $F '
s = s.replace("(dv == 3\x27b001) ? 22\x27d4", "(dv == 3\x27b001) ? 22\x27d2")'
mutate "32.768 kHz bypasses six stages, not seven" $F '
s = s.replace(": 22\x27d128;", ": 22\x27d64;")'
mutate "divider reset only on DV = 110, not 111" $F '
s = s.replace("wire        dv_rst = (dv[2:1] == 2\x27b11);", "wire        dv_rst = (dv == 3\x27b110);")'
mutate "divider reset not held (counts on)" $F '
s = s.replace("if (dv_rst) div <= \x270;\n            else if (adv)", "if (adv)")'
mutate "first update a whole second after the reset (falling edge)" $F '
s = s.replace("wire sec_edge = adv && !div[21] && div_n[21];", "wire sec_edge = adv && div[21] && !div_n[21];")'
mutate "UIP 122 us early instead of 244 us" $F '
s = s.replace("(div[21:10] == 12\x27h7FE) && (div_n[21:10] == 12\x27h7FF)", "(div[21:9] == 13\x27h1FFE) && (div_n[21:9] == 13\x27h1FFF)")'
mutate "no UIP warning before the update" $F '
s = s.replace("if (pre_edge) uip_pre <= 1\x27b1;", "")'
mutate "update cycle 64 clocks, not 65" $F '
s = s.replace("UC_LAST = 7\x27d64;", "UC_LAST = 7\x27d63;")'
mutate "update clock is OSC1 on every time base" $F '
s = s.replace("wire uclk     = adv && (div_n[21:4] != div[21:4]);", "wire uclk     = adv;")'
mutate "UIP drops when the update begins" $F '
s = s.replace("wire        uip     = uip_pre || upd;", "wire        uip     = uip_pre;")'
mutate "time bytes readable during the update" $F '
s = s.replace("dout = upd ? 8\x27hFF : tm[addr[3:0]];", "dout = tm[addr[3:0]];")'

# ---- periodic interrupt and SQW ----
mutate "PF on the falling edge of the tap" $F '
s = s.replace("!div[tap] && div_n[tap]", "div[tap] && !div_n[tap]")'
mutate "tap one stage too fast" $F '
s = s.replace("tap = {1\x27b0, rsel} + 5\x27d5;", "tap = {1\x27b0, rsel} + 5\x27d4;")'
mutate "32.768 kHz RS = 1, 2 not remapped" $F '
s = s.replace("if (dv == 3\x27b010 && (rsel == 4\x27d1 || rsel == 4\x27d2))", "if (1\x27b0)")'
mutate "RS = 0 still gives a periodic flag" $F '
s = s.replace("wire tap_rise = adv && (rsel != 4\x27d0) &&", "wire tap_rise = adv &&")'
mutate "SQWE ignored" $F '
s = s.replace("assign sqw      = sqwe && (rsel != 4\x27d0) && tap_now;", "assign sqw      = (rsel != 4\x27d0) && tap_now;")'
mutate "SQW runs with RS = 0" $F '
s = s.replace("assign sqw      = sqwe && (rsel != 4\x27d0) && tap_now;", "assign sqw      = sqwe && tap_now;")'

# ---- interrupts and register C ----
mutate "PIE does not gate IRQF" $F '
s = s.replace("|(flags & {pie, aie, uie})", "|(flags & {1\x27b1, aie, uie})")'
mutate "AIE does not gate IRQF" $F '
s = s.replace("|(flags & {pie, aie, uie})", "|(flags & {pie, 1\x27b1, uie})")'
mutate "UIE does not gate IRQF" $F '
s = s.replace("|(flags & {pie, aie, uie})", "|(flags & {pie, aie, 1\x27b1})")'
mutate "reading C does not clear it" $F '
s = s.replace("flags <= pend | ev; pend <= \x270;", "flags <= flags | pend | ev; pend <= \x270;")'
mutate "a flag arriving during a C read is lost" $F '
s = s.replace("pend <= pend | ev;\n", "pend <= pend;\n")'
mutate "C shows a flag arriving during its read" $F '
s = s.replace("end else if (rd_c) begin\n                pend <= pend | ev;", "end else if (rd_c) begin\n                flags <= flags | ev;")'
mutate "IRQF bit not in register C" $F '
s = s.replace("R_C:     dout = {irqf, flags, 4\x27b0000};", "R_C:     dout = {1\x27b0, flags, 4\x27b0000};")'
mutate "UF and AF swapped in register C" $F '
s = s.replace("wire [2:0] ev    = {ev_pf, ev_af, ev_uf};", "wire [2:0] ev    = {ev_pf, ev_uf, ev_af};")'
mutate "UF set even when SET aborts the update" $F '
s = s.replace("wire       ev_uf = upd_end && !set && !set_now;", "wire       ev_uf = upd_end;")'

# ---- SET ----
mutate "SET does not inhibit the update" $F '
s = s.replace("if (set || set_now || !dv_run) begin", "if (!dv_run) begin")'
mutate "SET acts a clock late (UIP not cleared at once)" $F '
s = s.replace("if (set || set_now || !dv_run) begin", "if (set || !dv_run) begin")'
mutate "SET going high leaves UIE" $F '
s = s.replace("if (din[7] && !set) reg_b[4] <= 1\x27b0;", "")'

# ---- RESET pin ----
mutate "RESET leaves PIE" $F '
s = s.replace("reg_b[6] <= 1\x27b0; reg_b[5] <= 1\x27b0;", "reg_b[5] <= 1\x27b0;")'
mutate "RESET leaves SQWE" $F '
s = s.replace("                reg_b[3] <= 1\x27b0;\n", "")'
mutate "RESET clears SET too" $F '
s = s.replace("reg_b[6] <= 1\x27b0; reg_b[5] <= 1\x27b0;", "reg_b[7] <= 1\x27b0; reg_b[6] <= 1\x27b0; reg_b[5] <= 1\x27b0;")'
mutate "RESET clears DM 24/12 DSE" $F '
s = s.replace("reg_b[6] <= 1\x27b0; reg_b[5] <= 1\x27b0;", "reg_b[2:0] <= 3\x27b0; reg_b[6] <= 1\x27b0; reg_b[5] <= 1\x27b0;")'
mutate "RESET leaves the flags" $F '
s = s.replace("if (!reset_n) begin\n                flags <= \x270; pend <= \x270;\n            end else if", "if (rd_c && acc && !reset_n) begin\n            end else if")'
mutate "part accessible while RESET is low" $F '
s = s.replace("wire live  = reset_n;", "wire live  = 1\x27b1;")'
mutate "RESET stops the clock" $F '
s = s.replace("else if (adv) div <= div_n;", "else if (adv && reset_n) div <= div_n;")'

# ---- register map ----
mutate "seconds bit 7 writable" $F '
s = s.replace("(addr == R_SEC) ? {1\x27b0, din[6:0]} : din", "din")'
mutate "register D bit 7 writable (VRT set by a write)" $F '
s = s.replace("end else if (addr == R_A) begin\n                    reg_a <= din[6:0];", "end else if (addr == R_D) begin\n                    vrt <= din[7];\n                end else if (addr == R_A) begin\n                    reg_a <= din[6:0];")'
mutate "VRT not set by a read of D" $F '
s = s.replace("else if (rd && addr == R_D) vrt <= 1\x27b1;", "")'
mutate "PS low does not clear VRT" $F '
s = s.replace("if (!ps) vrt <= 1\x27b0;\n            else if", "if")'
mutate "RAM off by one" $F '
s = s.replace("ram[addr - 6\x27h0E] <= din;", "ram[addr - 6\x27h0D] <= din;")'
mutate "UIP missing from register A" $F '
s = s.replace("R_A:     dout = {uip, reg_a};", "R_A:     dout = {1\x27b0, reg_a};")'

# ---- calendar ----
mutate "BCD increments in binary" $F '
s = s.replace("else if (v[3:0] == 4\x27d9) incv = {v[7:4] + 4\x27d1, 4\x27d0};", "")'
mutate "binary mode increments in BCD" $F '
s = s.replace("if (b) incv = v + 8\x27d1;\n        else if", "if")'
mutate "seconds wrap at 60" $F '
s = s.replace("wire s_wrap = (sec == k(8\x27d59, 8\x27h59, bin));", "wire s_wrap = (sec == k(8\x27d60, 8\x27h60, bin));")'
mutate "minutes carry without the seconds wrap" $F '
s = s.replace("wire [7:0] min_n  = !s_wrap ? min :", "wire [7:0] min_n  =")'
mutate "24 hour mode wraps at 24" $F '
s = s.replace("if (hr == k(8\x27d23, 8\x27h23, bin)) begin", "if (hr == k(8\x27d24, 8\x27h24, bin)) begin")'
mutate "24/12 bit ignored (always 24 hour)" $F '
s = s.replace("if (h24) begin\n            if (hr", "if (1\x27b1) begin\n            if (hr")'
mutate "12 hour: AM/PM flips at 12 instead of 11 -> 12" $F '
s = s.replace("hr_n = {!hr[7], h12};", "hr_n = {hr[7], h12};")'
mutate "12 hour: 12 -> 1 flips AM/PM" $F '
s = s.replace("if (hr[6:0] == h12) hr_n = {hr[7], 7\x27d1};", "if (hr[6:0] == h12) hr_n = {!hr[7], 7\x27d1};")'
mutate "12 hour: the day advances at noon" $F '
s = s.replace("d_c  = h_c && hr[7];", "d_c  = h_c;")'
mutate "day of week wraps at 8" $F '
s = s.replace("(dow == 8\x27d7) ? 8\x27d1", "(dow == 8\x27d8) ? 8\x27d1")'
mutate "April has 31 days" $F '
s = s.replace("7\x27d4, 7\x27d6, 7\x27d9, 7\x27d11:", "7\x27d6, 7\x27d9, 7\x27d11:")'
mutate "November has 31 days" $F '
s = s.replace("7\x27d4, 7\x27d6, 7\x27d9, 7\x27d11:", "7\x27d4, 7\x27d6, 7\x27d9:")'
mutate "no leap years" $F '
s = s.replace("dim = leap ? k(8\x27d29, 8\x27h29, bin) : k(8\x27d28, 8\x27h28, bin);", "dim = k(8\x27d28, 8\x27h28, bin);")'
mutate "BCD leap year from the low digit only" $F '
s = s.replace("yr[1:0] + {yr[4], 1\x27b0}", "yr[1:0]")'
mutate "BCD month 10..12 decoded as binary" $F '
s = s.replace("wire [6:0] mon_b = bin ? mon[6:0] : bcd2bin(mon);", "wire [6:0] mon_b = mon[6:0];")'
mutate "December does not wrap" $F '
s = s.replace("wire       mo_wrap = (mon == k(8\x27d12, 8\x27h12, bin));", "wire       mo_wrap = (mon == k(8\x27d13, 8\x27h13, bin));")'
mutate "year 99 does not wrap to 00" $F '
s = s.replace("(yr == k(8\x27d99, 8\x27h99, bin)) ? 8\x27d0", "1\x27b0 ? 8\x27d0")'

# ---- daylight saving ----
mutate "DSE ignored" $F '
s = s.replace("wire dst_fwd = dse && h_c", "wire dst_fwd = h_c")'
mutate "spring forward any Sunday in April" $F '
s = s.replace("(date >= k(8\x27d24, 8\x27h24, bin));", "1\x27b1;")'
mutate "spring forward from the 23rd" $F '
s = s.replace("(date >= k(8\x27d24, 8\x27h24, bin));", "(date >= k(8\x27d23, 8\x27h23, bin));")'
mutate "spring forward on any day" $F '
s = s.replace("wire dst_fwd = dse && h_c && one_am && sunday &&", "wire dst_fwd = dse && h_c && one_am &&")'
mutate "fall back from the 24th" $F '
s = s.replace("(date >= k(8\x27d25, 8\x27h25, bin));", "(date >= k(8\x27d24, 8\x27h24, bin));")'
mutate "fall back every time 1:59:59 is reached" $F '
s = s.replace("if (dst_back && !dst_done) hr_n = 8\x27h01;", "if (dst_back) hr_n = 8\x27h01;")'
mutate "no fall back" $F '
s = s.replace("if (dst_back && !dst_done) hr_n = 8\x27h01;", "")'
mutate "spring forward in 12 hour PM too" $F '
s = s.replace("wire one_am = (hr == 8\x27h01);", "wire one_am = (hr[6:0] == 7\x27h01);")'

# ---- alarm ----
mutate "don't care from bit 7 alone" $F '
s = s.replace("amatch = (a[7:6] == 2\x27b11) || (a == t);", "amatch = a[7] || (a == t);")'
mutate "don't care from bit 6 alone" $F '
s = s.replace("amatch = (a[7:6] == 2\x27b11) || (a == t);", "amatch = a[6] || (a == t);")'
mutate "no don't care code" $F '
s = s.replace("amatch = (a[7:6] == 2\x27b11) || (a == t);", "amatch = (a == t);")'
mutate "alarm compared with the time before the update" $F '
s = s.replace("wire alarm = amatch(tm[1], sec_n)", "wire alarm = amatch(tm[1], sec)")'
mutate "hours alarm ignores the PM bit" $F '
s = s.replace("amatch(tm[5], hr_n);", "amatch({1\x27b0, tm[5][6:0]}, {1\x27b0, hr_n[6:0]});")'
mutate "minutes alarm not compared" $F '
s = s.replace("amatch(tm[3], min_n) &&", "")'

# ---- CKOUT ----
mutate "CKOUT divides by 2" $F '
s = s.replace("assign ckout = ckfs ? osc1 : ckq[1];", "assign ckout = ckfs ? osc1 : ckq[0];")'
mutate "CKFS inverted" $F '
s = s.replace("assign ckout = ckfs ? osc1 : ckq[1];", "assign ckout = !ckfs ? osc1 : ckq[1];")'

mut_done
