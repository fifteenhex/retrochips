#!/usr/bin/env bash
# mutants-mk48t02_bus.sh - SRAM bus defects; tb_mk48t02_bus must fail.
#
# A write taken as it begins rather than as it ends, the data or the
# address sampled after the end (tDH = 0), a write needing only one of
# E and W, G not a don't-care in a write, the outputs held on after G,
# W, E or Vcc has let go on the pin, the time base not reaching the core.
#
# Not here: the core told G is always low. The pins gate DQ on G
# themselves (so the drivers let go at once), which makes the core's
# copy of G redundant at the package: the only difference is that DQ
# would start to be driven two clocks sooner after G falls, which the
# data sheet does not forbid (the outputs are "indeterminate" until the
# access time). Tried, and not caught, for that reason.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mk48t02_bus
MUT_TB=tb/tb_mk48t02_bus.cpp
MUT_SRC="mk48t02/mk48t02.sv mk48t02/mk48t02_bus.sv"
MUT_INC="mk48t02"
F=mk48t02/mk48t02_bus.sv
mut_init

mutate "write taken as the strobe begins" $F '
s = s.replace("wire  wr_end = wr_prev && !wr_now;", "wire  wr_end = !wr_prev && wr_now;")'
mutate "write data from the clock after the end" $F '
s = s.replace(".din(d_p),", ".din(m2[7:0]),")'
mutate "write address from the clock after the end" $F '
s = s.replace(".addr(wr_end ? a_p : a_s)", ".addr(a_s)")'
mutate "a write is E low alone" $F '
s = s.replace("wire  wr_now = !e_s && !w_s;", "wire  wr_now = !e_s;")'
mutate "a write is W low alone" $F '
s = s.replace("wire  wr_now = !e_s && !w_s;", "wire  wr_now = !w_s;")'
mutate "G must be high for a write" $F '
s = s.replace("wire  wr_now = !e_s && !w_s;", "wire  wr_now = !e_s && !w_s && g_s;")'
mutate "outputs held after G rises (no pin term)" $F '
s = s.replace("assign dq_oe  = !e_n && !g_n && w_n", "assign dq_oe  = !e_n && w_n")'
mutate "outputs held after W falls (no tWEZ)" $F '
s = s.replace("assign dq_oe  = !e_n && !g_n && w_n", "assign dq_oe  = !e_n && !g_n")'
mutate "outputs held after E rises" $F '
s = s.replace("assign dq_oe  = !e_n && !g_n && w_n", "assign dq_oe  = !g_n && w_n")'
mutate "outputs held as Vcc falls (no pin term)" $F '
s = s.replace("&& w_n && vcc_ok && core_oe;", "&& w_n && core_oe;")'
mutate "Vcc monitor not passed to the core" $F '
s = s.replace(".vcc_ok(vcc_s[1])", ".vcc_ok(1\x27b1)")'
mutate "oscillator not passed to the core" $F '
s = s.replace(".clk, .rst(por), .osc_en,", ".clk, .rst(por), .osc_en(1\x27b0),")'
mutate "address bus shifted by one" $F '
s = s.replace("wire [ABITS-1:0] a_s = m2[ABITS+7:8];", "wire [ABITS-1:0] a_s = m2[ABITS+8:9];")'

mut_done
