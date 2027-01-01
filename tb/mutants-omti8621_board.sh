#!/usr/bin/env bash
# mutants-omti8621_board.sh - put board-level defects back (the two
# sections sharing one connector); tb_omti8621_board must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=omti8621_board
MUT_TB=tb/tb_omti8621_board.cpp
MUT_SRC="common/rc_sync.sv omti8621/omti8621.sv omti8621/omti8621_bus.sv omti8621/omti8621_fd.sv omti8621/omti8621_fd_bus.sv omti8621/omti8621_board.sv"
MUT_INC="common omti8621"
F=omti8621/omti8621_board.sv
mut_init

mutate "floppy data never reaches SD" $F '
s = s.replace("f_oe ? f_out : w_out[7:0]", "w_out[7:0]")'
mutate "floppy drives SD without its output enable" $F '
s = s.replace("{w_oe[1], w_oe[0] | f_oe}", "{w_oe[1], w_oe[0]}")'
mutate "the floppy is given the Winchester -DACK" $F '
s = s.replace(".dack_n(dack2_n), .tc", ".dack_n(dack_n), .tc")'
mutate "the Winchester is given the floppy -DACK" $F '
s = s.replace(".sbhe_n, .dack_n,\n        .sd_in, .sd_out(w_out)", ".sbhe_n, .dack_n(dack2_n),\n        .sd_in, .sd_out(w_out)")'
mutate "IRQ6 and IRQ14 swapped" $F '
s = s.replace(".iocs16_pull, .irq14, .drq,", ".iocs16_pull, .irq14(irq6), .drq,")
s = s.replace(".irq6, .drq2, .w7,", ".irq6(irq14), .drq2, .w7,")'
mutate "the floppy on the Winchester base" $F '
s = s.replace(".irq6, .drq2, .w7,", ".irq6, .drq2, .w7(1\x27b0),")'
mutate "RESET DRV does not reach the floppy" $F '
s = s.replace("        .clk, .tick, .reset_drv, .sa, .aen, .ior_n, .iow_n,\n        .dack_n(dack2_n)", "        .clk, .tick, .reset_drv(1\x27b0), .sa, .aen, .ior_n, .iow_n,\n        .dack_n(dack2_n)")'

mut_done
