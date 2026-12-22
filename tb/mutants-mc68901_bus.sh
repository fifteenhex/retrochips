#!/usr/bin/env bash
# mutants-mc68901_bus.sh - put MC68901 bus-cycle defects back;
# tb_mc68901_bus must fail on each.
#
# The defects a model of an asynchronous 68000 peripheral bus grows:
# /DTACK a clock early or late, a write latched as the cycle starts
# instead of as /DS rises, outputs that let go a synchroniser late,
# /DTACK released without being driven high, no hold-off between
# cycles, an acknowledge resolved before the third falling edge or
# answered without waiting for IEI, IEO driven by an MFP that answers
# or never driven, and the timer capture taken on the wrong /DS edge.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc68901_bus
MUT_TB=tb/tb_mc68901_bus.cpp
MUT_SRC="common/rc_sync.sv mc68901/mc68901_timer.sv mc68901/mc68901_usart.sv mc68901/mc68901.sv mc68901/mc68901_bus.sv"
MUT_INC="common mc68901"
B=mc68901/mc68901_bus.sv
mut_init

mutate "/DTACK on the recognising falling edge" $B '
s = s.replace("if (fnext >= 3\x27d2)\n                        dtk <= 1\x27b1;", "dtk <= 1\x27b1;").replace("fcnt   <= 3\x27d1;\n                rs_lat <= rs_s;", "fcnt   <= 3\x27d1;\n                dtk    <= 1\x27b1;\n                rs_lat <= rs_s;")'
mutate "/DTACK a falling edge late" $B '
s = s.replace("if (fnext >= 3\x27d2)\n                        dtk <= 1\x27b1;", "if (fnext >= 3\x27d3)\n                        dtk <= 1\x27b1;")'
mutate "a write latched as the cycle starts" $B '
s = s.replace(".din(d_p),", ".din(wd),").replace("logic [7:0] hold, vhold;", "logic [7:0] hold, vhold, wd;").replace("hold   <= core_dout;", "hold   <= core_dout;\n                wd     <= m2[7:0];")'
mutate "the data bus held until the synchronised strobe ends" $B '
s = s.replace("wire rd_drive = active && rw_lat && !cs_n && !ds_n && rw && sel;", "wire rd_drive = active && rw_lat && sel;")'
mutate "/DTACK released without being driven high" $B '
s = s.replace("assign dtack_oe  = dtk;", "assign dtack_oe  = dtk_low;")'
mutate "/DTACK held a clock longer" $B '
s = s.replace("assign dtack_oe  = dtk;", "logic dtk_q;\n    always_ff @(posedge clk) dtk_q <= dtk;\n    assign dtack_oe  = dtk || dtk_q;")'
mutate "no hold-off between cycles" $B '
s = s.replace("wire       start   = clkf && sel && !holdoff &&", "wire       start   = clkf && sel &&")'
mutate "a strobe recognised without a falling CLK edge" $B '
s = s.replace("wire       start   = clkf && sel &&", "wire       start   = sel &&")'
mutate "the acknowledge resolved on the second falling edge" $B '
s = s.replace("fnext >= 3\x27d3 && !iei_s;", "fnext >= 3\x27d2 && !iei_s;")'
mutate "the acknowledge ignores IEI" $B '
s = s.replace("fnext >= 3\x27d3 && !iei_s;", "fnext >= 3\x27d3;")'
mutate "/DTACK for a vector on the third falling edge" $B '
s = s.replace("if (ifall && !iei_s && fnext >= 3\x27d4 &&", "if (ifall && !iei_s && fnext >= 3\x27d3 &&")'
mutate "/DTACK for a vector on a falling edge" $B '
s = s.replace("if (clkr && arm)\n                        dtk <= 1\x27b1;", "if (arm)\n                        dtk <= 1\x27b1;")'
mutate "IEI low late: /DTACK a clock after point A" $B '
s = s.replace("((resolved && has) || pass))", "(resolved && has))")'
mutate "IEO low though this MFP answers" $B '
s = s.replace("assign ieo_n     = !(iactive && resolved && !has && !iei_s && !iack_n);", "assign ieo_n     = !(iactive && resolved && !iei_s && !iack_n);")'
mutate "IEO never driven" $B '
s = s.replace("assign ieo_n     = !(iactive && resolved && !has && !iei_s && !iack_n);", "assign ieo_n     = 1\x27b1;")'
mutate "IEO driven while IEI is high" $B '
s = s.replace("assign ieo_n     = !(iactive && resolved && !has && !iei_s && !iack_n);", "assign ieo_n     = !(iactive && !has && !iack_n);")'
mutate "a vector driven with nothing to acknowledge" $B '
s = s.replace("wire iv_drive = iactive && resolved && has &&", "wire iv_drive = iactive && resolved &&")'
mutate "the timer capture on the falling edge of /DS" $B '
s = s.replace("wire ds_rise = !ds_p && ds_s;", "wire ds_rise = ds_p && !ds_s;")'
mutate "the timer clock is CLK, not XTAL1" $B '
s = s.replace("wire xtal_en = !xtal_p && xtal_s;", "wire xtal_en = clkr;")'
mutate "RESET ignored" $B '
s = s.replace(".res(res_s[1])", ".res(1\x27b0)")'
mutate "/IRQ inverted" $B '
s = s.replace("assign irq_pull = core_irq;", "assign irq_pull = !core_irq;")'

mut_done
