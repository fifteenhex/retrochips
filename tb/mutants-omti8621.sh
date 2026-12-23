#!/usr/bin/env bash
# mutants-omti8621.sh - put OMTI 8621 defects back; tb_omti8621 must fail on each.
#
# The defects a model of this board is known to grow, most of them seen in
# emulators of it: the status register's unused bits read as zero, its
# bits in the wrong order, BSY or C/D or I/O in the wrong state, REQ
# without its handshake, DREQ and IREQ not gated by the mask (or the mask's
# bits the other way round), the interrupt not cleared by the status byte,
# a software reset that leaves the mask, the command or the 100 us window,
# SELECT answered outside the idle state, the CDB length from the class
# rather than COPY alone, the LUN bit of the status byte left to the
# controller side, the data word's byte order, odd lengths, a data phase
# for a response of no bytes, the CONFIGURATION port inverted (as MAME
# reads its jumpers), and the controller-side handshakes.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=omti8621
MUT_TB=tb/tb_omti8621.cpp
MUT_SRC="common/rc_sync.sv omti8621/omti8621.sv"
MUT_INC="common omti8621"
F=omti8621/omti8621.sv
mut_init

# ---- the status register ----
mutate "STATUS bits 7,6 read as zero" $F '
s = s.replace("{2\x27b11, ireq, dreq,", "{2\x27b00, ireq, dreq,")'
mutate "STATUS: IREQ and DREQ swapped" $F '
s = s.replace("{2\x27b11, ireq, dreq,", "{2\x27b11, dreq, ireq,")'
mutate "STATUS: C/D and I/O swapped" $F '
s = s.replace("bsy, cd, io, req};", "bsy, io, cd, req};")'
mutate "BSY during the software reset" $F '
s = s.replace("wire bsy = (st != S_IDLE) && (st != S_RESET);", "wire bsy = (st != S_IDLE);")'
mutate "C/D held while the controller works" $F '
s = s.replace("wire cd  = (st == S_CMD) || (st == S_STAT);", "wire cd  = (st == S_CMD) || (st == S_STAT) || (st == S_HOST);")'
mutate "I/O set for DATA OUT" $F '
s = s.replace("wire io  = (st == S_DIN) || (st == S_STAT);", "wire io  = (st == S_DIN) || (st == S_DOUT) || (st == S_STAT);")'

# ---- REQ ----
mutate "command phase: REQ never drops" $F '
s = s.replace("S_CMD, S_STAT: req = dly_done;", "S_CMD, S_STAT: req = 1\x27b1;")'
mutate "command phase: REQ not re-armed after a byte" $F '
s = s.replace("                end else\n                    dly <= 16\x27(REQ_TICKS);\n            end\n\n            S_HOST", "                end\n            end\n\n            S_HOST")'
mutate "a command byte taken with REQ off" $F '
s = s.replace("wire cmd_wr  = (st == S_CMD) && req &&", "wire cmd_wr  = (st == S_CMD) &&")'
mutate "DATA IN: REQ with one byte of a word" $F '
s = s.replace("req = dly_done && ((wn == 2\x27d2) ||", "req = dly_done && ((wn != 2\x27d0) ||")'
mutate "DATA OUT: REQ before the word has gone" $F '
s = s.replace("S_DOUT: req = dly_done && (wn == 2\x27d0) && (rem != 32\x27d0);", "S_DOUT: req = dly_done && (rem != 32\x27d0);")'
mutate "selection: C/D with BSY at once" $F '
s = s.replace("                dly <= 16\x27(SEL_TICKS);\n                st <= S_SEL;", "                dly <= 16\x27(REQ_TICKS);\n                st <= S_CMD;")'
mutate "selection: REQ with C/D" $F '
s = s.replace("                cmd_cdb <= 128\x27d0;\n                dly <= 16\x27(REQ_TICKS);\n", "                cmd_cdb <= 128\x27d0;\n")'

# ---- the mask, DREQ and IREQ ----
mutate "MASK bits swapped (INTE bit 0, DMAE bit 1)" $F '
s = s.replace("inte <= din[1];\n                dmae <= din[0];", "inte <= din[0];\n                dmae <= din[1];")'
mutate "DREQ without DMA ENABLE" $F '
s = s.replace("wire dreq = dmae && data_ph && req;", "wire dreq = data_ph && req;")'
mutate "DREQ in the status phase" $F '
s = s.replace("wire dreq = dmae && data_ph && req;", "wire dreq = dmae && req;")'
mutate "a -DACK cycle taken without DREQ" $F '
s = s.replace("((p_rd && addr == 2\x27d0) || (d_rd && dreq))", "((p_rd && addr == 2\x27d0) || d_rd)")'
mutate "IREQ without INTE" $F '
s = s.replace("        ireq <= inte;\n", "        ireq <= 1\x27b1;\n")'
mutate "IREQ for INTE set after the status phase began" $F '
s = s.replace("                inte <= din[1];\n", "                inte <= din[1];\n                if (din[1] && st == S_STAT) ireq <= 1\x27b1;\n")'
mutate "the status byte does not clear IREQ" $F '
s = s.replace("            S_STAT: if (stat_rd) begin\n                ireq <= 1\x27b0;\n", "            S_STAT: if (stat_rd) begin\n")'
mutate "clearing INTE leaves IREQ" $F '
s = s.replace("                if (!din[1])\n                    ireq <= 1\x27b0;\n", "")'

# ---- software reset ----
mutate "software reset leaves the mask" $F '
s = s.replace("            dly <= 16\x27(RESET_TICKS);\n            inte <= 1\x27b0; dmae <= 1\x27b0; ireq <= 1\x27b0;", "            dly <= 16\x27(RESET_TICKS);\n            ireq <= 1\x27b0;")'
mutate "software reset not told to the controller side" $F '
s = s.replace("bus_reset <= 1\x27b1;", "bus_reset <= 1\x27b0;")'
mutate "software reset leaves cmd_valid" $F '
s = s.replace("            cmd_valid <= 1\x27b0;\n            bus_reset <= 1\x27b1;", "            bus_reset <= 1\x27b1;")'
mutate "software reset: SELECT answered at once" $F '
s = s.replace("S_RESET: if (dly_done) st <= S_IDLE;", "S_RESET: st <= S_IDLE;")'
mutate "SELECT answered in the data phase" $F '
s = s.replace("            S_DIN: begin\n", "            S_DIN: if (p_wr && addr == 2\x27d2) begin dly <= 16\x27(SEL_TICKS); st <= S_SEL; end else begin\n")'

# ---- the command ----
mutate "COPY taken as six bytes" $F '
s = s.replace("8\x27h20) ? 5\x27d10", "8\x27h20) ? 5\x27d6")'
mutate "CDB length from the class (as SCSI)" $F '
s = s.replace("(din[7:0] == 8\x27h20)", "(din[7:5] == 3\x27d1)")'
mutate "command byte from SD15..8" $F '
s = s.replace("cmd_cdb[127 - 8 * idx -: 8] <= din[7:0];", "cmd_cdb[127 - 8 * idx -: 8] <= din[15:8];")'
mutate "cmd_lun from CDB byte 1 bit 6" $F '
s = s.replace("assign cmd_lun   = {2\x27b00, cmd_cdb[117]};", "assign cmd_lun   = {2\x27b00, cmd_cdb[118]};")'
mutate "status byte: the LUN bit left to the controller side" $F '
s = s.replace("stat_b <= {rsp_status[7:6], cmd_cdb[117], rsp_status[4:0]};", "stat_b <= rsp_status;")'
mutate "the status byte read from the STATUS port" $F '
s = s.replace("wire stat_rd = (st == S_STAT) && req && p_rd && (addr == 2\x27d0);", "wire stat_rd = (st == S_STAT) && req && p_rd && (addr == 2\x27d1);")'

# ---- the controller side ----
mutate "cmd_valid dropped without cmd_ack" $F '
s = s.replace("S_HOST: if (cmd_ack) begin", "S_HOST: begin")'
mutate "rsp_ready before the command is taken" $F '
s = s.replace("assign rsp_ready = (st == S_RSP);", "assign rsp_ready = (st == S_RSP) || (st == S_HOST);")'
mutate "di_ready with the word full" $F '
s = s.replace("assign di_ready  = (st == S_DIN) && (wn != 2\x27d2) &&", "assign di_ready  = (st == S_DIN) &&")'
mutate "do_valid with nothing to give" $F '
s = s.replace("assign do_valid  = (st == S_DOUT) && (wn != 2\x27d0);", "assign do_valid  = (st == S_DOUT);")'
mutate "a data phase for a response of no bytes" $F '
s = s.replace("if (rsp_len != 32\x27d0 && rsp_dir == 2\x27d1)", "if (rsp_dir == 2\x27d1)")'

# ---- the data ----
mutate "data word: byte 0 in SD15..8" $F '
s = s.replace("dout = (wn == 2\x27d1 && w0) ? {8\x27h00, wbuf[7:0]} : wbuf;", "dout = (wn == 2\x27d1 && w0) ? {8\x27h00, wbuf[7:0]} : {wbuf[7:0], wbuf[15:8]};")'
mutate "DATA IN: bytes filled the other way" $F '
s = s.replace("if (nn == 2\x27d0) nb[7:0] = di_byte;\n                    else            nb[15:8] = di_byte;", "if (nn == 2\x27d0) nb[15:8] = di_byte;\n                    else            nb[7:0] = di_byte;")'
mutate "DATA OUT: a word given byte-swapped" $F '
s = s.replace("                    wbuf <= din;\n", "                    wbuf <= {din[7:0], din[15:8]};\n")'
mutate "a byte read takes the whole word" $F '
s = s.replace("nb = {8\x27h00, wbuf[15:8]};\n                    nn = wn - 2\x27d1;", "nn = 2\x27d0;")'
mutate "odd last byte: SD15..8 not zero" $F '
s = s.replace("dout = (wn == 2\x27d1 && w0) ? {8\x27h00, wbuf[7:0]} : wbuf;", "dout = wbuf;")'
mutate "odd length out: a word counted as two bytes" $F '
s = s.replace("if (give_w && rem != 32\x27d1) begin", "if (give_w) begin")'
mutate "DATA OUT: status before the last byte has gone" $F '
s = s.replace("if (wn == 2\x27d1 && rem == 32\x27d0)", "if (rem == 32\x27d0)")'

# ---- the other ports ----
mutate "-I/O CS16 for every port" $F '
s = s.replace("assign iocs16    = cs && (addr == 2\x27d0);", "assign iocs16    = cs;")'
mutate "port 3 read answered" $F '
s = s.replace("default: ;                          // N/A", "default: dout_oe = 2\x27b01;          // N/A")'
mutate "CONFIGURATION inverted" $F '
s = s.replace("dout = {8\x27hff, jumpers};", "dout = {8\x27hff, ~jumpers};")'

mut_done
