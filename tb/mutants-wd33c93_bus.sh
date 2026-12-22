#!/usr/bin/env bash
# mutants-wd33c93_bus.sh - bus-cycle defects; tb_wd33c93_bus must fail on each.
#
# What a bus layer in front of an asynchronous /CS /RE /WE chip gets
# wrong: a write taken as the strobe begins, a read acted on every clock
# of its strobe, the data bus left driven after /RE, CLK counted on both
# edges, a DMA cycle taken as a register cycle, /MR the wrong way up.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd33c93_bus
MUT_TB=tb/tb_wd33c93_bus.cpp
MUT_SRC="common/rc_sync.sv wd33c93/wd33c93.sv wd33c93/wd33c93_bus.sv"
MUT_INC="common wd33c93"
F=wd33c93/wd33c93_bus.sv
mut_init

mutate "write taken as /WE begins" $F '
s = s.replace("wire wr_go = wr_q && !wr_act;", "wire wr_go = wr_act && !wr_q;")'
mutate "read acted on every clock of the strobe" $F '
s = s.replace("wire rd_go = rd_act && !rd_q;", "wire rd_go = rd_act;")'
mutate "data bus driven until the next clock" $F '
s = s.replace("assign d_oe     = rd_q && rd_act && !re_n;", "assign d_oe     = rd_q && rd_act;")'
mutate "data bus driven by a write strobe" $F '
s = s.replace("wire rd_act = (sel_cs || sel_dk) && re;", "wire rd_act = (sel_cs || sel_dk) && (re || we);")'
mutate "CLK counted on both edges" $F '
s = s.replace("wire       clk_en = m2[16] && !prev_clk;", "wire       clk_en = m2[16] != prev_clk;")'
mutate "MR the wrong way up" $F '
s = s.replace("wire       mr     = !m2[15];", "wire       mr     = m2[15] && 1\x27b0;")'
mutate "DMA cycles taken as register cycles" $F '
s = s.replace("wire        cyc_cs = (rd_go && sel_cs) || (wr_go && !wr_dk);", "wire        cyc_cs = rd_go || wr_go;")'
mutate "DMA cycles never reach the DMA port" $F '
s = s.replace("wire        cyc_dk = (rd_go && sel_dk) || (wr_go && wr_dk);", "wire        cyc_dk = 1\x27b0;")'
mutate "a DMA read returns the register value" $F '
s = s.replace("hold    <= sel_cs ? c_dout : c_dack_dout;", "hold    <= c_dout;")'
mutate "/DRQ never pulled" $F '
s = s.replace("assign drq_pull = c_drq;", "assign drq_pull = 1\x27b0;")'
mutate "A0 of the write taken at the wrong time" $F '
s = s.replace(".a0(rd_go ? s_a0 : wa0)", ".a0(s_a0)")'
mutate "write data from the pins, not held" $F '
s = s.replace(".din(ale_f ? s_d : wd)", ".din(s_d)")'

mut_done
