#!/usr/bin/env bash
# mutants-sc499.sh - put SC-499 board defects back; tb_sc499 must fail on each.
#
# The defects a model of this board grows: the active-low status bits
# read active high, the interrupt flag built from the wrong terms or
# driven with IEN clear, the control bits swapped, the DMA reset or the
# power-on reset leaving the control register or DONE alone, DMA go not
# clearing DONE, the delays counted in clocks or skipped (the command
# acknowledge, READY after REQUEST drops, the status bytes, the POC), the
# POC ending without EXCEPTION or POR, REQUEST not taking READY or
# EXCEPTION, the status bytes in the wrong order or bit 7 constant,
# their events not cleared once reported, five or seven bytes, the
# board's own refusals (reserved command, write protect, no cartridge)
# missing or applied to SELECT, the drive's outcomes mapped to the wrong
# status bits, DRQ without DMA go or without a byte to move, a block of
# the wrong length, T/C ignored, a cut-short block not completed, a
# command accepted during DMA or refused while a block waits, the
# direction bit wrong, the port decode, and a file mark met in a
# transfer (its one byte, the byte's value, the exception after it).
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=sc499
MUT_TB=tb/tb_sc499.cpp
MUT_SRC="sc499/sc499.sv"
MUT_INC="sc499"
F=sc499/sc499.sv
mut_init

# ---- the status register and the interrupt ----
mutate "irq flag read active high" $F '
s = s.replace("dout = {!irqf, !rdy, !exc,", "dout = {irqf, !rdy, !exc,")'
mutate "rdy read active high" $F '
s = s.replace("dout = {!irqf, !rdy, !exc,", "dout = {!irqf, rdy, !exc,")'
mutate "exc read active high" $F '
s = s.replace("dout = {!irqf, !rdy, !exc,", "dout = {!irqf, !rdy, exc,")'
mutate "done and dir swapped" $F '
s = s.replace("!exc, done, dir, 3\x27b111}", "!exc, dir, done, 3\x27b111}")'
mutate "status bits 2..0 read 0" $F '
s = s.replace("!exc, done, dir, 3\x27b111}", "!exc, done, dir, 3\x27b000}")'
mutate "DONE interrupts without DNI" $F '
s = s.replace("wire irqf = rdy || exc || (done && c_dni);", "wire irqf = rdy || exc || done;")'
mutate "EXCEPTION not in the interrupt flag" $F '
s = s.replace("wire irqf = rdy || exc || (done && c_dni);", "wire irqf = rdy || (done && c_dni);")'
mutate "IRQ driven with IEN clear" $F '
s = s.replace("assign irq_oe = c_ien;", "assign irq_oe = 1\x27b1;")'
mutate "IEN and DNI swapped" $F '
s = s.replace("c_ien <= din[5]; c_dni <= din[4];", "c_ien <= din[4]; c_dni <= din[5];")'

mutate "the flush drains a whole block\x27s neighbour" $F '
s = s.replace("is_read && di_valid && cnt != 9\x27d0;", "is_read && di_valid;")'
mutate "DONE at the end of every block, T/C or not" $F '
s = s.replace("                            if (tc) begin\n", "                            if (tc || last) begin\n")'

# ---- resets ----
mutate "DMA reset leaves the control register" $F '
s = s.replace("            if (w_rstdma) begin\n                c_rst <= 1\x27b0; c_req <= 1\x27b0; c_ien <= 1\x27b0; c_dni <= 1\x27b0;", "            if (w_rstdma) begin")'
mutate "DMA reset does not set DONE" $F '
s = s.replace("                done  <= 1\x27b1;\n                go    <= 1\x27b0;", "                go    <= 1\x27b0;")'
mutate "DMA go does not clear DONE" $F '
s = s.replace("                go   <= 1\x27b1;\n                done <= 1\x27b0;", "                go   <= 1\x27b1;")'
mutate "power-on reset clears DONE" $F '
s = s.replace("rdy <= 1\x27b0; exc <= 1\x27b0; done <= 1\x27b1; dir <= 1\x27b0;", "rdy <= 1\x27b0; exc <= 1\x27b0; done <= 1\x27b0; dir <= 1\x27b0;")'
mutate "RSTSAC does not reset the drive" $F '
s = s.replace("assign drv_reset = (st == S_HELD);", "assign drv_reset = 1\x27b0;")'
mutate "RESET DRV does not reset the drive" $F '
s = s.replace("            st <= S_HELD; tmr <= 24\x27d0;\n            cmd_r", "            st <= S_POC; tmr <= 24\x27d0;\n            cmd_r")'
mutate "POC ends without EXCEPTION" $F '
s = s.replace("                            s_por <= 1\x27b1;\n                            to_exc();", "                            s_por <= 1\x27b1;\n                            st <= S_IDLE; rdy <= 1\x27b1;")'
mutate "POC ends without POR" $F '
s = s.replace("                            s_por <= 1\x27b1;\n", "")'

# ---- delays ----
mutate "delays counted in clocks, not ticks" $F '
s = s.replace("if (tick && tmr != 24\x27hffffff)", "if (tmr != 24\x27hffffff)")'
mutate "POC with no delay" $F '
s = s.replace("if (tick && tmr + 24\x27d1 >= 24\x27(T_POC))", "if (tick)")'
mutate "command byte acknowledged at once" $F '
s = s.replace("end else if (tick && tmr + 24\x27d1 >= 24\x27(T_ACK)) begin", "end else if (1\x27b1) begin")'
mutate "READY dropped as REQUEST drops" $F '
s = s.replace("if (tick && tmr + 24\x27d1 >= 24\x27(T_RDYOFF)) begin", "if (1\x27b1) begin")'
mutate "status byte READY without the 20 us" $F '
s = s.replace("if (tick && tmr + 24\x27d1 >= 24\x27(T_STAT)) begin", "if (1\x27b1) begin")'

# ---- the command handshake ----
mutate "REQUEST does not take READY" $F '
s = s.replace("        cur <= cmd_r;\n        rdy <= 1\x27b0;\n", "        cur <= cmd_r;\n")'
mutate "REQUEST does not take EXCEPTION" $F '
s = s.replace("        rdy <= 1\x27b0;\n        exc <= 1\x27b0;\n        dir <= 1\x27b0;\n", "        rdy <= 1\x27b0;\n        dir <= 1\x27b0;\n")'
mutate "REQUEST does not take the direction" $F '
s = s.replace("        exc <= 1\x27b0;\n        dir <= 1\x27b0;\n        go  <= 1\x27b0;\n", "        exc <= 1\x27b0;\n        go  <= 1\x27b0;\n")'
mutate "command type from bits 6..4" $F '
s = s.replace("wire [2:0] ctype   = cur[7:5];", "wire [2:0] ctype   = cur[6:4];")'
mutate "data register reads the command register" $F '
s = s.replace("            dout = data_r;", "            dout = cmd_r;")'
mutate "DMA go and DMA reset swapped" $F '
s = s.replace("wire w_go     = reg_wr && (a == 2\x27d2);\n    wire w_rstdma = reg_wr && (a == 2\x27d3);", "wire w_go     = reg_wr && (a == 2\x27d3);\n    wire w_rstdma = reg_wr && (a == 2\x27d2);")'
mutate "ports 2 and 3 drive the bus on a read" $F '
s = s.replace("assign dout_oe = (reg_rd && !a[1]) || dma_rd;", "assign dout_oe = reg_rd || dma_rd;")'

# ---- READ STATUS ----
mutate "status bytes 0 and 1 swapped" $F '
s = s.replace("            3\x27d0:    sbyte = st0;\n            3\x27d1:    sbyte = st1;", "            3\x27d0:    sbyte = st1;\n            3\x27d1:    sbyte = st0;").replace("data_r <= st0;", "data_r <= st1;")'
mutate "byte 0 bit 7 always set" $F '
s = s.replace("wire [7:0] st0    = {|st0_lo, st0_lo};", "wire [7:0] st0    = {1\x27b1, st0_lo};")'
mutate "byte 1 bit 7 always clear" $F '
s = s.replace("wire [7:0] st1    = {|st1_lo, st1_lo};", "wire [7:0] st1    = {1\x27b0, st1_lo};")'
mutate "counter bytes repeat byte 0" $F '
s = s.replace("            default: sbyte = 8\x27h00;", "            default: sbyte = st0;")'
mutate "events not cleared once reported" $F '
s = s.replace("                                clear_sticky();\n                                dir <= 1\x27b0;", "                                dir <= 1\x27b0;")'
mutate "five status bytes" $F '
s = s.replace("if (sidx == 3\x27d5) begin", "if (sidx == 3\x27d4) begin")'
mutate "seven status bytes" $F '
s = s.replace("if (sidx == 3\x27d5) begin", "if (sidx == 3\x27d6) begin")'
mutate "status byte READY not taken by REQUEST" $F '
s = s.replace("                    S_SRDY:\n                        if (req_rise) begin\n                            rdy <= 1\x27b0;", "                    S_SRDY:\n                        if (req_rise) begin")'
mutate "next status byte on REQUEST, not its release" $F '
s = s.replace("                    S_SREQ:\n                        if (req_fall) begin", "                    S_SREQ:\n                        if (1\x27b1) begin")'
mutate "no direction during READ STATUS" $F '
s = s.replace("                dir    <= 1\x27b1;\n                sidx   <= 3\x27d0;", "                sidx   <= 3\x27d0;")'

# ---- the status bits ----
mutate "no cartridge read inverted" $F '
s = s.replace("{!cart_in, 1\x27b0, wprot,", "{cart_in, 1\x27b0, wprot,")'
mutate "BOM not reported" $F '
s = s.replace("s_nod, 1\x27b0, at_bot, 1\x27b0", "s_nod, 1\x27b0, 1\x27b0, 1\x27b0")'
mutate "file mark reported as end of media" $F '
s = s.replace("                                    else begin\n                                        s_fm <= 1\x27b1; to_exc();", "                                    else begin\n                                        s_eom <= 1\x27b1; to_exc();")'
mutate "file mark answered as a completion" $F '
s = s.replace("                                    else begin\n                                        s_fm <= 1\x27b1; to_exc();", "                                    else begin\n                                        st <= S_IDLE; rdy <= 1\x27b1; dir <= 1\x27b0;")'
mutate "no data without ude and bnl" $F '
s = s.replace("s_ude <= 1\x27b1; s_bnl <= 1\x27b1; s_nod <= 1\x27b1;", "s_nod <= 1\x27b1;")'
mutate "unrecoverable error also sets bnl" $F '
s = s.replace("R_UDE: begin s_ude <= 1\x27b1; to_exc(); end", "R_UDE: begin s_ude <= 1\x27b1; s_bnl <= 1\x27b1; to_exc(); end")'
mutate "drive refusal not illegal" $F '
s = s.replace("R_ILL, 3\x27d7: begin s_ill <= 1\x27b1; to_exc(); end", "R_ILL, 3\x27d7: begin to_exc(); end")'

# ---- the board refuses on its own ----
mutate "reserved command not illegal" $F '
s = s.replace("            C_RSVD: begin\n                s_ill <= 1\x27b1;\n", "            C_RSVD: begin\n")'
mutate "WRITE on a protected cartridge" $F '
s = s.replace("(ctype == C_WRITE || ctype == C_WFM) && wprot", "(ctype == C_WFM) && wprot")'
mutate "WRITE FILE MARK on a protected cartridge" $F '
s = s.replace("(ctype == C_WRITE || ctype == C_WFM) && wprot", "(ctype == C_WRITE) && wprot")'
mutate "no cartridge not checked" $F '
s = s.replace("if (ctype != C_SELECT && !cart_in)", "if (1\x27b0)")'
mutate "SELECT refused without a cartridge" $F '
s = s.replace("if (ctype != C_SELECT && !cart_in)", "if (!cart_in)")'

# ---- DMA ----
mutate "DRQ without DMA go" $F '
s = s.replace("assign drq    = go && ((in_blk && byte_avl) || in_fmb);", "assign drq    = (in_blk && byte_avl) || in_fmb;")'
mutate "DRQ for a read byte the drive has not given" $F '
s = s.replace("wire byte_avl = is_read ? di_valid : !ob_full;", "wire byte_avl = is_read ? 1\x27b1 : !ob_full;")'
mutate "DRQ for a write byte with the last one not taken" $F '
s = s.replace("wire byte_avl = is_read ? di_valid : !ob_full;", "wire byte_avl = is_read ? di_valid : 1\x27b1;")'
mutate "a DMA byte without DACK" $F '
s = s.replace("wire dma_rd   = dack && rd && drq && is_read;", "wire dma_rd   = rd && drq && is_read;")'
mutate "blocks of 256 bytes" $F '
s = s.replace("wire last     = (cnt == 9\x27d511);", "wire last     = (cnt == 9\x27d255);")'
mutate "T/C ignored" $F '
s = s.replace("                            if (tc) begin\n", "                            if (1\x27b0) begin\n")'
mutate "DMA go does not take READY" $F '
s = s.replace("                        if (go || w_go)\n                            rdy <= 1\x27b0;\n", "")'
mutate "no DONE at T/C" $F '
s = s.replace("                                go   <= 1\x27b0;\n                                done <= 1\x27b1;\n                                st   <= S_FLUSH;\n                            end else if (last)", "                                go   <= 1\x27b0;\n                                st   <= S_FLUSH;\n                            end else if (last)")'
mutate "DMA go dropped at the end of a block" $F '
s = s.replace("                            end else if (last)\n", "                            end else if (last) begin\n                                go <= 1\x27b0;\n                                st <= S_FLUSH;\n                            end else if (1\x27b0)\n")'
mutate "DMA reset leaves a part-moved block" $F '
s = s.replace("                            if (cnt != 9\x27d0)\n                                st <= S_FLUSH;", "                            if (1\x27b0)\n                                st <= S_FLUSH;")'
mutate "a cut-short WRITE block not completed" $F '
s = s.replace("wire flush_wr = (st == S_FLUSH) && !is_read && !ob_full;", "wire flush_wr = 1\x27b0;")'
mutate "write byte not taken from the bus" $F '
s = s.replace("                                ob      <= din;", "                                ob      <= 8\x27h00;")'
mutate "DMA read does not drive the bus" $F '
s = s.replace("assign dout_oe = (reg_rd && !a[1]) || dma_rd;", "assign dout_oe = (reg_rd && !a[1]);")'
mutate "a command accepted during DMA" $F '
s = s.replace("end else if (req_rise && rdy && !go)", "end else if (req_rise)")'
mutate "no command while a block waits" $F '
s = s.replace("end else if (req_rise && rdy && !go)", "end else if (1\x27b0)")'
mutate "no direction for READ" $F '
s = s.replace("                    dir <= is_read;", "                    dir <= 1\x27b0;")'
mutate "direction set for WRITE" $F '
s = s.replace("                    dir <= is_read;", "                    dir <= 1\x27b1;")'

# ---- a file mark met in a transfer (AEGIS kernel 0x3c4a5664) ----
mutate "a file mark mid-transfer moves no byte" $F '
s = s.replace("                                    if (is_read \x26\x26 go)\n                                        st <= S_FMB;", "                                    if (1\x27b0)\n                                        st <= S_FMB;")'
mutate "a file mark mid-transfer DMAs a drive byte" $F '
s = s.replace("dout = in_fmb ? FM_BYTE : di_byte;", "dout = di_byte;")'
mutate "a file mark byte with no EXCEPTION after it" $F '
s = s.replace("                        if (dma_byte || !go) begin\n                            s_fm <= 1\x27b1;", "                        if (!go) begin\n                            s_fm <= 1\x27b1;")'
mutate "a file mark byte waits forever after DMA reset" $F '
s = s.replace("                        if (dma_byte || !go) begin\n                            s_fm <= 1\x27b1;", "                        if (dma_byte) begin\n                            s_fm <= 1\x27b1;")'
mutate "a file mark byte without the file mark status" $F '
s = s.replace("                        if (dma_byte || !go) begin\n                            s_fm <= 1\x27b1;", "                        if (dma_byte || !go) begin\n                            s_fm <= 1\x27b0;")'

mut_done
