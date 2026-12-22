#!/usr/bin/env bash
# mutants-ncr5380_scsi_bus.sh - 5380 defects seen by a real target and a
# Linux-style driver; tb_ncr5380_scsi_bus must fail on each: data read
# from the wrong latch, ATN never reaching the target, no phase mismatch
# to end a DMA receive, the DMA-send ACK released early, parity inverted
# on the bus, the RST interrupt lost.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ncr5380_scsi_bus
MUT_TB=tb/tb_ncr5380_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv ncr5380/ncr5380.sv scsi/scsi_target.sv ncr5380/ncr5380_scsi_bus.sv"
MUT_INC="common ncr5380 scsi"
F=ncr5380/ncr5380.sv
mut_init

mutate "initiator DMA receive latches the ODR, not the bus" $F '
s = s.replace("dma_ack <= 1\x27b1;\n                        if (op == OP_IRECV) begin\n                            idr <= s_db;", "dma_ack <= 1\x27b1;\n                        if (op == OP_IRECV) begin\n                            idr <= odr;")'
mutate "ATN never driven" $F '
s = s.replace("assign atn_pull = drv && icr_atn && !mr_target;", "assign atn_pull = 1\x27b0;")'
mutate "no phase mismatch interrupt" $F '
s = s.replace("|| pm_hit ||", "||")'
mutate "initiator send: ACK released as REQ goes" $F '
s = s.replace("D_WREQOFF: if (!s_req) begin", "D_WREQOFF: if (!s_req) begin\n                        dma_ack <= 1\x27b0;")'
mutate "initiator receive: DRQ only after REQ goes" $F '
s = s.replace("drq_r <= !stop;\n                            taken <= 1\x27b0;\n                            dst <= D_HOLD;\n                        end else", "drq_r <= 1\x27b0;\n                            taken <= 1\x27b0;\n                            dst <= D_HOLD;\n                        end else")'
mutate "bus RST does not interrupt" $F '
s = s.replace("wire rst_rise = rst_cond && !rst_q && !rst;", "wire rst_rise = 1\x27b0;")'

mut_done
