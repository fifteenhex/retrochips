#!/usr/bin/env bash
# mutants-scsi_target.sh - put SCSI target defects back; tb_esp_scsi_bus
# (the 53C96 and the target on one bus, with a disk behind the target)
# must fail on each.
#
# The defects are the ones a target model grows: the CDB length taken
# from the wrong group, the LUN from the CDB instead of IDENTIFY, an
# extended message swallowed instead of rejected, ATN ignored, an ID it
# should not answer, bus free before the initiator has let go of ACK,
# no flow control on DATA OUT, one byte short in DATA IN.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp_scsi_bus
MUT_TB=tb/tb_esp_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c96_pdma.sv scsi/scsi_target.sv esp53c96/esp53c96_scsi_bus.sv esp53c96/esp_scsi_bus.sv"
MUT_INC="common esp53c96 scsi"
F=scsi/scsi_target.sv
mut_init

mutate "group 1 CDB taken as six bytes" $F '
s = s.replace("3\x27d1, 3\x27d2, 3\x27d7: group_len = 5\x27d10;", "3\x27d2, 3\x27d7: group_len = 5\x27d10;")'
mutate "group 0 CDB taken as ten bytes" $F '
s = s.replace("default:          group_len = 5\x27d6;", "default:          group_len = 5\x27d10;")'
mutate "LUN from the CDB even after IDENTIFY" $F '
s = s.replace("assign cmd_lun   = ident ? lun : cmd_cdb[119:117];", "assign cmd_lun   = cmd_cdb[119:117];")'
mutate "IDENTIFY LUN bits misread" $F '
s = s.replace("lun <= rx_b[2:0];", "lun <= rx_b[5:3];")'
mutate "extended message not rejected" $F '
s = s.replace("        ext_rem <= rx_b;\n                        mst <= (rx_b == 8\x27d1) ? M_TWO : M_EXTBODY;\n                        rj = 1\x27b1;", "        ext_rem <= rx_b;\n                        mst <= (rx_b == 8\x27d1) ? M_TWO : M_EXTBODY;")'
mutate "MESSAGE REJECT sent as NOP" $F '
s = s.replace("tx_b <= 8\x27h07;           // MESSAGE REJECT", "tx_b <= 8\x27h08;")'
mutate "ATN after a message byte ignored" $F '
s = s.replace("                    if (s_atn)\n                        go_job(J_MOUT);\n                    else if (ab)", "                    if (1\x27b0)\n                        go_job(J_MOUT);\n                    else if (ab)")'
mutate "answers every ID" $F '
s = s.replace("wire [7:0] mine = s_db & id_mask;", "wire [7:0] mine = s_db;")'
mutate "ATN at selection ignored" $F '
s = s.replace("                if (s_atn) begin\n                    after <= J_CMD;", "                if (1\x27b0) begin\n                    after <= J_CMD;")'
mutate "status byte always GOOD" $F '
s = s.replace("                    tx_b <= rsp_status;\n", "                    tx_b <= 8\x27h00;\n").replace("tx_b <= status;", "tx_b <= 8\x27h00;")'
mutate "final message DISCONNECT, not COMMAND COMPLETE" $F '
s = s.replace("tx_b <= 8\x27h00;               // COMMAND COMPLETE", "tx_b <= 8\x27h04;")'
mutate "bus free without waiting for ACK to go" $F '
s = s.replace("            T_TX_END: if (!s_ack)", "            T_TX_END: if (1\x27b1)")'
mutate "DATA OUT not held for the host" $F '
s = s.replace("            T_RX_HOST: if (do_ready) begin", "            T_RX_HOST: if (1\x27b1) begin")'
mutate "DATA IN one byte short" $F '
s = s.replace("                    if (rem == 32\x27d1) begin", "                    if (rem == 32\x27d2) begin")'
mutate "STATUS sent in the DATA IN phase" $F '
s = s.replace("default:             job_ph = PH_STAT;", "default:             job_ph = PH_DIN;")'
mutate "parity generated even" $F '
s = s.replace("assign dbp_pull  = o_den && ~^o_db;", "assign dbp_pull  = o_den && ^o_db;")'
mutate "CDB bytes stored in reverse" $F '
s = s.replace("cmd_cdb[127 - 8 * idx -: 8] <= rx_b;", "cmd_cdb[8 * idx +: 8] <= rx_b;")'
mutate "SCSI reset leaves the target connected" $F '
s = s.replace("if (rst || s_rst) begin", "if (rst) begin")'
mutate "no bus settle before REQ" $F '
s = s.replace("        dly <= 6\x27(SETTLE);\n            st <= T_SETTLE;", "        dly <= 6\x27d0;\n            st <= T_SETTLE;")'
mutate "bus settle before every data byte, not only the first" $F '
s = s.replace("                        rem <= rem - 32\x27d1;\n                        next_byte(job);", "                        rem <= rem - 32\x27d1;\n                        go_job(job);")'
mutate "no data set-up before REQ" $F '
s = s.replace("                    o_den <= 1\x27b1;\n                    dly <= 6\x27(DESKEW);\n                    st <= T_TXB;", "                    o_den <= 1\x27b1;\n                    dly <= 6\x27d0;\n                    st <= T_TXB;")'

mut_done
