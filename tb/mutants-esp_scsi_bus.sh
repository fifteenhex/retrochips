#!/usr/bin/env bash
# mutants-esp_scsi_bus.sh - 53C96 defects only the chip-and-target bench
# sees (the ROM's blind write); tb_esp_scsi_bus must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp_scsi_bus
MUT_TB=tb/tb_esp_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c96_pdma.sv scsi/scsi_target.sv esp53c96/esp53c96_scsi_bus.sv esp53c96/esp_scsi_bus.sv"
MUT_INC="common esp53c96 scsi"
F=esp53c96/esp53c96.sv
mut_init

mutate "save residual byte holds back the last byte going out (the ROM's blind write)" $F '
s = s.replace("wire        drq_out = dma_out && !tc_zero && (room >= need_out);", "wire        drq_out = dma_out && !tc_zero && (room >= need_out) && !(data_ph && srb && remain == 17\x27d1);")'

mut_done
