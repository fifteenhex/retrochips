#!/usr/bin/env bash
# mutants-i82072_bus.sh - put defects back in the 82072 pin cycles;
# tb_i82072_bus must fail on each: strobes acted on at the wrong edge, the
# data bus held or driven when it should not be, /DACK and TC lost, X1
# counted twice. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i82072_bus
MUT_TB=tb/tb_i82072_bus.cpp
MUT_SRC="common/rc_sync.sv i82072/i82072_mfm.sv i82072/i82072.sv i82072/i82072_bus.sv"
MUT_INC="common i82072"
mut_init

mutate "a read performed as its strobe ends" i82072/i82072_bus.sv '
s = s.replace("wire rd_go  = rd_act && !rd_q;", "wire rd_go  = rd_q && !rd_act;")'
mutate "a write performed as its strobe begins" i82072/i82072_bus.sv '
s = s.replace("wire wr_go  = wr_q && !wr_act;", "wire wr_go  = wr_act && !wr_q;")'
mutate "D7..D0 released a clock after /RD rises" i82072/i82072_bus.sv '
s = s.replace("assign d_oe  = rd_q && rd_act && !rd_n && (!cs_n || !dack_n);", "assign d_oe  = rd_q && rd_act;")'
mutate "/RD alone selects the chip" i82072/i82072_bus.sv '
s = s.replace("wire rd_act = (sel || dma) && !m2[11];", "wire rd_act = !m2[11];")'
mutate "/DACK not given to the core" i82072/i82072_bus.sv '
s = s.replace(".dack(dma), .dma_rd", ".dack(1\x27b0), .dma_rd")'
mutate "a /DACK read returns the register, not the FIFO" i82072/i82072_bus.sv '
s = s.replace("hold <= dma ? core_dma_dout : core_dout;", "hold <= core_dout;")'
mutate "both edges of X1 clock the core" i82072/i82072_bus.sv '
s = s.replace("wire       osc_en = m2[13] && !x1_q;", "wire       osc_en = m2[13] != x1_q;")'
mutate "RESET not connected" i82072/i82072_bus.sv '
s = s.replace(".clk, .rst(rst_s2), .osc_en,", ".clk, .rst(1\x27b0), .osc_en,")'
mutate "TC not connected" i82072/i82072_bus.sv '
s = s.replace(".tc, .drq, .intr,", ".tc(1\x27b0), .drq, .intr,")'

mut_done
