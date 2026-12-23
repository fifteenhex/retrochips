#!/usr/bin/env bash
# mutants-cd2401_bus.sh - defects of the CD2401 slave bus cycle; each must
# fail tb_cd2401_bus.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=cd2401_bus
MUT_TB=tb/tb_cd2401_bus.cpp
MUT_SRC="common/rc_sync.sv cd2401/cd2401_chan.sv cd2401/cd2401.sv cd2401/cd2401_bus.sv"
MUT_INC="common cd2401"
B=cd2401/cd2401_bus.sv
mut_init

mutate "byte lanes swapped (Intel order)" $B '
s = s.replace("""{8\x27h00, a_s[0] ? ad_s[7:0] : ad_s[15:8]};""", """{8\x27h00, a_s[0] ? ad_s[15:8] : ad_s[7:0]};""", 1)'
mutate "a byte read on one half only" $B '
s = s.replace("""dout <= wide ? rdata : {rdata[7:0], rdata[7:0]};""", """dout <= wide ? rdata : {8\x27h00, rdata[7:0]};""", 1)'
mutate "16-bit write taken as a byte" $B '
s = s.replace("""wide  <= siz_s == 2\x27b10;""", """wide  <= 1\x27b0;""", 1)'
mutate "DTACK* released before DS* rises: the cycle ends at once" $B '
s = s.replace("""default: if (!ds_s) st <= IDLE;""", """default: st <= IDLE;""", 1)'
mutate "an unanswered acknowledge gets DTACK*" $B '
s = s.replace("""st   <= iack_hit ? DONE : PASS;""", """st   <= DONE;""", 1)'
mutate "IACKOUT* never asserted" $B '
s = s.replace("""assign iackout_n  = !(st == PASS && ds_s && iack_s);""", """assign iackout_n  = 1\x27b1;""", 1)'
mutate "SIZ 00 makes an access" $B '
s = s.replace("""if (siz_s == 2\x27b01 || siz_s == 2\x27b10) begin""", """if (siz_s != 2\x27b11) begin""", 1)'
mutate "DATDIR* polarity inverted" $B '
s = s.replace("""assign datdir_n   = !(iack_cyc || rw_s);""", """assign datdir_n   = iack_cyc || rw_s;""", 1)'
mutate "DS* alone starts a host cycle" $B '
s = s.replace("""IDLE: if (cs_s && ds_s) begin""", """IDLE: if (ds_s && !iack_s) begin""", 1)'
mutate "BUSCLK runs during RESET*" $B '
s = s.replace("""if (rst) busclk <= 1\x27b0;""", """if (por) busclk <= 1\x27b0;""", 1)'
mutate "data driven after the cycle" $B '
s = s.replace("""assign ad_oe      = st == DONE && ds_s && rd_cyc;""", """assign ad_oe      = (st == DONE && ds_s && rd_cyc) || st == IDLE;""", 1)'
mutate "the vector on A/D[15:8] only" $B '
s = s.replace("""dout <= {iack_vec, iack_vec};""", """dout <= {iack_vec, 8\x27h00};""", 1)'

mut_done
