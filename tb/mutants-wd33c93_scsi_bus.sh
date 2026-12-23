#!/usr/bin/env bash
# mutants-wd33c93_scsi_bus.sh - wiring defects of the chip and target on
# one cable, and chip defects only a whole command sequence against the
# RTL target shows; tb_wd33c93_scsi_bus must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd33c93_scsi_bus
MUT_TB=tb/tb_wd33c93_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv wd33c93/wd33c93.sv scsi/scsi_target.sv wd33c93/wd33c93_scsi_bus.sv"
MUT_INC="common wd33c93 scsi"
F=wd33c93/wd33c93_scsi_bus.sv
C=wd33c93/wd33c93.sv
mut_init

mutate "the target's data bus not on the cable" $F '
s = s.replace("wire [17:0] t_all = {t_db,", "wire [17:0] t_all = {8\x27h00,")'
mutate "the chip's ACK not on the cable" $F '
s = s.replace("w_atn, w_req, w_ack, w_cd, w_io, w_msg, 1\x27b0}", "w_atn, w_req, 1\x27b0, w_cd, w_io, w_msg, 1\x27b0}")'
mutate "the chip's ATN not on the cable" $F '
s = s.replace("w_sel, w_atn, w_req, w_ack, w_cd, w_io, w_msg, 1\x27b0}", "w_sel, 1\x27b0, w_req, w_ack, w_cd, w_io, w_msg, 1\x27b0}")'
mutate "the board's pulls ignored (no RST)" $F '
s = s.replace("assign line_n = ~(w_all | t_all | ext_pull);", "assign line_n = ~(w_all | t_all);")'
mutate "C/D and I/O swapped at the chip" $F '
s = s.replace(".cd_n, .io_n, .msg_n,\n        .db_pull(w_db)", ".cd_n(io_n), .io_n(cd_n), .msg_n,\n        .db_pull(w_db)")'
mutate "a time-out count carried from an answered selection (found by this bench)" $C '
s = s.replace("            if (clk_en && tmo_cnt != 25\x27d0)\n                tmo_cnt <= tmo_cnt - 25\x27d1;\n\n            // ==== the sequencer", "            // ==== the sequencer")
s = s.replace("            default: st <= S_IDLE;\n                endcase\n            end\n", "            default: st <= S_IDLE;\n                endcase\n            end\n            if (clk_en && tmo_cnt != 25\x27d0)\n                tmo_cnt <= tmo_cnt - 25\x27d1;\n")'
mutate "a message out byte that is not an IDENTIFY" $C '
s = s.replace("o_db <= {1\x27b1, er, 3\x27b000, tlun[2:0]};", "o_db <= 8\x27h07;")'
mutate "burst out drops DRQ after every byte" $C '
s = s.replace("drq_gap <= !burst;", "drq_gap <= 1\x27b1;")'

mutate "a byte taken for the bus not owed against the count (found by smol68k's A3000)" $C '
s = s.replace("wire       owed     = (st == S_TX);", "wire       owed     = 1\x27b0;")'

mut_done
