#!/usr/bin/env bash
# mutants-mc146818_bus.sh - bus-cycle defects; tb_mc146818_bus must fail.
#
# MOTEL decoded the wrong way round, the address taken after AS fell,
# write data taken as the strobe begins rather than as it ends, /CE
# ignored, the bus driven outside the read strobe, a read's side effects
# at its start, all six address bits not latched.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc146818_bus
MUT_TB=tb/tb_mc146818_bus.cpp
MUT_SRC="mc146818/mc146818.sv mc146818/mc146818_bus.sv"
MUT_INC="mc146818"
F=mc146818/mc146818_bus.sv
mut_init

mutate "MOTEL inverted (DS high during AS = Motorola)" $F '
s = s.replace("mot   <= !ds_s;", "mot   <= ds_s;")'
mutate "MOTEL fixed to Motorola" $F '
s = s.replace("mot   <= !ds_s;", "mot   <= 1\x27b1;")'
mutate "address latch not transparent while AS is high (stale address)" $F '
s = s.replace("a_lat <= ad_s;", "a_lat <= a_lat;")'
mutate "address latched from AD1..AD6" $F '
s = s.replace("wire [5:0] ad_s = m2[5:0];", "wire [5:0] ad_s = m2[6:1];")'
mutate "Motorola write data taken as DS rises" $F '
s = s.replace("wire wr_end  = wr_prev && !wr_now && !ce_p;", "wire wr_end  = !wr_prev && wr_now && !ce_s;")'
mutate "write data from the clock after the strobe ended" $F '
s = s.replace(".addr(a_lat), .din(ad_p),", ".addr(a_lat), .din(m2[7:0]),")'
mutate "read side effects at the start of the read" $F '
s = s.replace("wire rd_end  = rd_prev && !rd_now && !ce_p;", "wire rd_end  = !rd_prev && rd_now && !ce_s;")'
mutate "/CE ignored for a write" $F '
s = s.replace("wire wr_end  = wr_prev && !wr_now && !ce_p;", "wire wr_end  = wr_prev && !wr_now;")'
mutate "/CE ignored for driving the bus" $F '
s = s.replace("assign ad_oe  = rd_pin && rd_now && !ce_n && !ce_s && core_oe;", "assign ad_oe  = rd_pin && rd_now && core_oe;")'
mutate "Motorola read driven with DS low" $F '
s = s.replace("wire rd_pin = mot_now ? (ds && rw) : !ds;", "wire rd_pin = mot_now ? rw : !ds;")'
mutate "bus held two clocks after the strobe ends (no pin term)" $F '
s = s.replace("assign ad_oe  = rd_pin && rd_now", "assign ad_oe  = rd_now")'
mutate "Intel read on /RD high" $F '
s = s.replace("wire rd_now = mot_now ? (ds_s && rw_s)  : !ds_s;", "wire rd_now = mot_now ? (ds_s && rw_s)  : ds_s;")'
mutate "Intel write on /WR high" $F '
s = s.replace("wire wr_now = mot_now ? (ds_s && !rw_s) : !rw_s;", "wire wr_now = mot_now ? (ds_s && !rw_s) : rw_s;")'
mutate "MOTEL latch not transparent (mode from the last AS)" $F '
s = s.replace("wire mot_now = (as_s && !ce_s) ? !ds_s : mot;", "wire mot_now = mot;")'
mutate "time base on both OSC1 edges" $F '
s = s.replace("wire        osc_en = osc_s[1] && !osc_s[2];", "wire        osc_en = osc_s[1] != osc_s[2];")'
mutate "RESET pin not connected" $F '
s = s.replace(".reset_n(res_s[1])", ".reset_n(1\x27b1)")'

mut_done
