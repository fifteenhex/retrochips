#!/usr/bin/env bash
# mutants-esp_scsi_bus_dack.sh - defects of the 53C96's own DMA port that
# only a DMA controller driving it directly can show; tb_esp_scsi_bus_dack
# (the bus with PDMA = 0) must fail on each.
#
# A transfer must be refused on a CLK clock and on a CPU access clock,
# where the FIFO is already being moved, and in the wrong direction.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp53c96_scsi_bus
MUT_TOP_PARAMS=-GPDMA=0
MUT_TB=tb/tb_esp_scsi_bus_dack.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c96_pdma.sv scsi/scsi_target.sv esp53c96/esp53c96_scsi_bus.sv"
MUT_INC="common esp53c96 scsi"
F=esp53c96/esp53c96.sv
mut_init

mutate "DMA taken on a CLK clock" $F '
s = s.replace("assign dack_ok    = dack_ready && !cs && !clk_en;", "assign dack_ok    = dack_ready && !cs;")'
mutate "DMA taken in either direction" $F '
s = s.replace("assign dack_ready = dack_rw ? drq_in : drq_out;", "assign dack_ready = drq_in || drq_out;")'
mutate "bus ignores PDMA = 0" esp53c96/esp53c96_scsi_bus.sv '
s = s.replace(".dack(PDMA ? w_dack : dack)", ".dack(w_dack)")'

mut_done
