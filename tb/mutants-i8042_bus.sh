#!/usr/bin/env bash
# mutants-i8042_bus.sh - pin-level defects; tb_i8042_bus must fail.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8042_bus
MUT_TB=tb/tb_i8042_bus.cpp
MUT_SRC="common/rc_sync.sv i8042/i8042_xlat.sv i8042/i8042_ps2.sv i8042/i8042.sv i8042/i8042_bus.sv"
MUT_INC="common i8042"
F=i8042/i8042_bus.sv
mut_init

mutate "crystal divided by 14" $F '
s = s.replace("if (xdiv == 4\x27d14) begin", "if (xdiv == 4\x27d13) begin")'
mutate "D driven without /CS" $F '
s = s.replace("assign d_oe  = !cs_n && !rd_n;", "assign d_oe  = !rd_n;")'
mutate "a read with /CS high still clears OBF" $F '
s = s.replace("wire rd_end = p_cs && !prev[10] && m2[10];", "wire rd_end = !prev[10] && m2[10];")'
mutate "write data taken after /WR rose" $F '
s = s.replace(".din(prev[7:0])", ".din(m2[7:0])")'
mutate "write A0 taken from the live pin" $F '
s = s.replace(".a0(acc ? prev[8] : a0)", ".a0(a0)")'
mutate "access on the falling edge of /WR" $F '
s = s.replace("wire wr_end = p_cs && !prev[9]  && m2[9];", "wire wr_end = p_cs && prev[9]  && !m2[9];")'
mutate "T0 and T1 swapped" $F '
s = s.replace(".kbd_clk_in(t0)", ".kbd_clk_in(t1)").replace(".aux_clk_in(t1)", ".aux_clk_in(t0)")'
mutate "P24 and P25 swapped" $F '
s = s.replace("!kclk_pull, irq12, irq1,", "!kclk_pull, irq1, irq12,")'
mutate "P22 and P23 swapped" $F '
s = s.replace("!aclk_pull, !adat_pull, a20, rc_n};", "!adat_pull, !aclk_pull, a20, rc_n};")'
mutate "/RESET ignored" $F '
s = s.replace(".clk, .rst(rst_s2), .tick,", ".clk, .rst(1\x27b0), .tick,")'

mut_done
