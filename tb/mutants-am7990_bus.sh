#!/usr/bin/env bash
# mutants-am7990_bus.sh - put bus-cycle defects back; tb_am7990_bus must
# fail on each.
#
# The defects a LANCE bus layer grows: /READY stuck or never given, DAL
# driven outside a slave read, the address not held past the strobe, ALE
# polarity ignoring ACON, /DALI and /DALO on the wrong cycles, READ
# inverted, A23..16 not driven, no wait states, the 25.6 us time-out
# wrong, the byte pins swapped or inverted, /BUSAKO and /BUSRQ ignoring
# BCON's rules, bursts not ended after eight, single transfers chained,
# outputs driven during /RESET. Each is one edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=am7990_bus
MUT_TB=tb/tb_am7990_bus.cpp
MUT_SRC="common/rc_sync.sv am7990/am7990_tx.sv am7990/am7990_rx.sv am7990/am7990.sv am7990/am7990_bus.sv"
MUT_INC="common am7990"
B=am7990/am7990_bus.sv
C=am7990/am7990.sv
mut_init

# ---- slave cycle ----
mutate "/READY never released" $B '
s = s.replace("if (!das_s) begin sl_act <= 1\x27b0; sl_ready <= 1\x27b0; end", "if (!das_s) begin sl_act <= 1\x27b0; end")'
mutate "access on /DAS rising" $B '
s = s.replace("assign reg_stb    = !rst && das_s && !das_q", "assign reg_stb    = !rst && !das_s && das_q")'
mutate "slave read drives DAL after /DAS" $B '
s = s.replace("das_s && !cs_n && !das_n_in;", "das_s && !cs_n;")'
mutate "slave write drives DAL (dout_oe without READ)" $C '
s = s.replace("assign reg_dout_oe = reg_cs && reg_read;", "assign reg_dout_oe = reg_cs;")'

# ---- master cycle ----
mutate "address not held into T2" $B '
s = s.replace("wire addr_ph = (mst == M_T1) || (mst == M_T2);", "wire addr_ph = (mst == M_T1);")'
mutate "ALE ignores ACON" $B '
s = s.replace("assign ale_out = acon ? !in_t1 : in_t1;", "assign ale_out = in_t1;")'
mutate "/DALO low through a read" $B '
s = s.replace("assign dalo_n_out = !(addr_ph || (c_wr && master));", "assign dalo_n_out = !(addr_ph || master);")'
mutate "/DALI low on writes" $B '
s = s.replace("assign dali_n_out = !(!c_wr && data_ph);", "assign dali_n_out = !data_ph;")'
mutate "READ inverted" $B '
s = s.replace("assign read_out = !c_wr;", "assign read_out = c_wr;")'
mutate "A23..16 not driven" $B '
s = s.replace("assign a_out   = c_addr[23:16];", "assign a_out   = 8\x27d0;")'
mutate "no wait states" $B '
s = s.replace("M_T4: if (ready_s) mst <= M_T5;", "M_T4: mst <= M_T5;")'
mutate "time-out at 12.8 us" $B '
s = s.replace("if (tmo == 9\x27d255) begin", "if (tmo == 9\x27d127) begin")'
mutate "read data never latched" $B '
s = s.replace("                if (!c_wr) mem_rdata <= dal_s;\n", "\n")'

# ---- byte pins and arbitration ----
mutate "/BM0 and /BM1 swapped" $B '
s = s.replace("assign pin15_out = bcon ? (c_be != 2\x27b11) : !c_be[0];", "assign pin15_out = bcon ? (c_be != 2\x27b11) : !c_be[1];")'
mutate "BYTE inverted" $B '
s = s.replace("bcon ? (c_be != 2\x27b11)", "bcon ? (c_be == 2\x27b11)")'
mutate "/BUSAKO never low" $B '
s = s.replace("assign pin16_out = bcon ? !(hlda_s && mst == M_IDLE)", "assign pin16_out = bcon ? 1\x27b1")'
mutate "/BUSRQ ignores the pin" $B '
s = s.replace("(!bcon || hold_hi)", "(1\x27b1)")'
mutate "bursts not ended after eight" $B '
s = s.replace("M_T6: if (mem_hold && !hold_gap && mem_req)", "M_T6: if (mem_hold && mem_req)")'
mutate "single transfers chained under one /HOLD" $B '
s = s.replace("M_T6: if (mem_hold && !hold_gap && mem_req)", "M_T6: if (mem_req)")'
mutate "outputs driven during /RESET" $B '
s = s.replace("assign pin16_oe  = bcon ? !rst : owned;", "assign pin16_oe  = 1\x27b1;")'
mutate "/HOLD pulled during /RESET" $B '
s = s.replace("assign hold_pull = (mst != M_IDLE) && !rst;", "assign hold_pull = (mst != M_IDLE) || rst;")'

mut_done
