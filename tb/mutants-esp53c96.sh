#!/usr/bin/env bash
# mutants-esp53c96.sh - put 53C96 defects back; tb_esp53c96 must fail on each.
#
# The list is what ESP models are known to get wrong or what the data
# sheet's small print decides: the sequence step missing from the FIFO
# flags (QEMU and MAME both drop it), the time-out not scaled by the
# clock conversion factor, the transfer counter counting the DMA side in
# asynchronous DATA IN, ATN left up over the last message byte, ACK
# released after a message in, the residual-byte rule, the pseudo-DMA
# byte lanes, and the command register's second slot.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp53c96_tb_top
MUT_TB=tb/tb_esp53c96.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c96_pdma.sv $PWD/tb/esp53c96_tb_top.sv"
MUT_INC="common esp53c96 scsi"
F=esp53c96/esp53c96.sv
mut_init

# ---- registers ----
mutate "FIFO flags without the sequence step (QEMU, MAME)" $F '
s = s.replace("4\x27h7: dout = {seq, cnt};", "4\x27h7: dout = {3\x27d0, cnt};")'
mutate "interrupt read leaves the sequence step" $F '
s = s.replace("            pe_n = 1\x27b0;\n            seq_n = 3\x27d0;", "            pe_n = 1\x27b0;")'
mutate "interrupt read leaves gross error" $F '
s = s.replace("            ge_n = 1\x27b0;\n            pe_n = 1\x27b0;", "            pe_n = 1\x27b0;")'
mutate "non-DMA NOP loads the counter" $F '
s = s.replace("                    if (q0[7]) begin\n                        tcnt_n = tc_reg;", "                    if (1\x27b1) begin\n                        tcnt_n = tc_reg;")'
mutate "reset chip clears the bus ID" $F '
s = s.replace("cfg1_n = {5\x27d0, cfg1[2:0]};", "cfg1_n = 8\x27h00;")'
mutate "reset chip clears the transfer count register" $F '
s = s.replace("            tc_zero_n = 1\x27b0;\n            q1_v_n = 1\x27b0;", "            tc_zero_n = 1\x27b0; tc_reg_n = 16\x27d0;\n            q1_v_n = 1\x27b0;")'
mutate "FIFO overflow not reported" $F '
s = s.replace("                    ge_n = 1\x27b1;    // top of the FIFO overwritten", "                    ;")'
mutate "flush leaves the bottom byte" $F '
s = s.replace("if (flush || soft_reset)\n                fifo[0] <= 8\x27h00;", "if (soft_reset)\n                fifo[0] <= 8\x27h00;")'
mutate "phase latch ignored" $F '
s = s.replace("wire [2:0] ph_rep = (cfg2[6] && !ph_open) ? ph_lat : ph;", "wire [2:0] ph_rep = ph;")'

# ---- command register ----
mutate "stacked command starts before the interrupt is read" $F '
s = s.replace("end else if (fin && q1_v && !hold) begin", "end else if (q1_v && !q0_start && !cur_act_n) begin")'
mutate "third command does not set gross error" $F '
s = s.replace("                    ge_n = 1\x27b1;    // top of the command register overwritten", "                    ;")'
mutate "initiator commands accepted while disconnected" $F '
s = s.replace("                    7\x27h10, 7\x27h18:                                  // TI, pad\n                        if (mode_i) begin", "                    7\x27h10, 7\x27h18:                                  // TI, pad\n                        if (1\x27b1) begin")'
mutate "disable selection does not interrupt" $F '
s = s.replace("en_sel_n = 1\x27b0; fin = 1\x27b1; fin_int = I_FC; end", "en_sel_n = 1\x27b0; fin = 1\x27b1; end")'

# ---- timing ----
mutate "time-out not scaled by the clock conversion factor" $F '
s = s.replace("wire        unit    = clk_en && ({1\x27b0, udiv} == ccf_eff - 4\x27d1);", "wire        unit    = clk_en;")'
mutate "time-out in units of 4096" $F '
s = s.replace("{1\x27b0, tmo, 13\x27d0}", "{2\x27b0, tmo, 12\x27d0}")'
mutate "bus reset half as long" $F '
s = s.replace("tmr_n = 22\x27d130;", "tmr_n = 22\x27d65;")'
mutate "bus reset reported with config 1 bit 6 set" $F '
s = s.replace("            if (!cfg1[6])\n                fin_int = fin_int | I_RST;", "            fin_int = fin_int | I_RST;")'
mutate "arbitration delay of 2 units" $F '
s = s.replace("                            st_n = S_ARB_WIN;\n                            tmr_n = 22\x27d12;", "                            st_n = S_ARB_WIN;\n                            tmr_n = 22\x27d2;")'
mutate "arbitration never lost" $F '
s = s.replace("if ((s_db & ~((8\x27d2 << my_id) - 8\x27d1)) != 8\x27h00 || s_sel) begin", "if (1\x27b0) begin")'
mutate "selection starts on a busy bus" $F '
s = s.replace("                    if (s_bsy || s_sel)\n                        tmr_n = 22\x27d4;", "                    if (1\x27b0)\n                        tmr_n = 22\x27d4;")'
mutate "slow cable mode adds nothing" $F '
s = s.replace("txcnt_n = cfg1[7] ? 2\x27d1 : 2\x27d0;", "txcnt_n = 2\x27d0;")'

# ---- selection sequences ----
mutate "select without ATN asserts ATN" $F '
s = s.replace("o_atn_n = (c != 7\x27h41);", "o_atn_n = 1\x27b1;")'
mutate "select with ATN and stop drops ATN" $F '
s = s.replace("if (sel_msgs == 2\x27d1 && !sel_stop)\n                                    o_atn_n = 1\x27b0;", "if (sel_msgs == 2\x27d1)\n                                    o_atn_n = 1\x27b0;")'
mutate "step 3 reported as complete" $F '
s = s.replace("(cnt == 5\x27d0 && (!cdma || tc_zero)) ? 3\x27d4 : 3\x27d3;", "3\x27d4;")'
mutate "no step 2 for a target that skips COMMAND" $F '
s = s.replace("seq_n = !sel_incmd ? 3\x27d2 :", "seq_n = !sel_incmd ? 3\x27d0 :")'
mutate "select with ATN3 sends one message byte" $F '
s = s.replace("(c == 7\x27h46) ? 2\x27d3 : 2\x27d1;", "2\x27d1;")'

# ---- information transfer ----
mutate "ATN not released before the last message out byte" $F '
s = s.replace("                                if (xph == PH_MOUT && cnt == 5\x27d1 && (!cdma || tc_zero))\n                                    o_atn_n = 1\x27b0;\n", "")'
mutate "command complete sequence releases ACK" $F '
s = s.replace("do_rx = 1\x27b1; rx_keep = 1\x27b1; rx_holdack = 1\x27b1;", "do_rx = 1\x27b1; rx_keep = 1\x27b1;")'
mutate "message accepted keeps ACK" $F '
s = s.replace("                            ctx_n = C_MACC;\n                            o_ack_n = 1\x27b0;", "                            ctx_n = C_MACC;")'
mutate "async DATA IN counted on the DMA side" $F '
s = s.replace("wire        dec_on_rx = (ctx == C_TI) && (xph == PH_DIN) && (soff == 4\x27d0);", "wire        dec_on_rx = 1\x27b0;")'
mutate "save residual byte ignored" $F '
s = s.replace("((cnt == 5\x27d1) && in_end && !(data_ph && srb)));", "((cnt == 5\x27d1) && in_end));")'
mutate "no DRQ for a residual byte" $F '
s = s.replace("((cnt == 5\x27d1) && in_end && !(data_ph && srb)));", "1\x27b0);")'
mutate "DMA out ignores terminal count" $F '
s = s.replace("wire        drq_out = dma_out && !tc_zero && (room >= need_out);", "wire        drq_out = dma_out && (room >= need_out);")'
mutate "transfer pad sends the FIFO" $F '
s = s.replace("start_tx = 1\x27b1; tx_byte = 8\x27h00;", "start_tx = 1\x27b1; tx_pop = 1\x27b1;")'
mutate "parity generated even" $F '
s = s.replace("return test ? b[7] : ~^b;", "return test ? b[7] : ^b;") if "return test" in s else s.replace("par_of = test ? b[7] : ~^b;", "par_of = test ? b[7] : ^b;")'
mutate "parity error does not raise ATN" $F '
s = s.replace("                    pe_n = 1\x27b1;\n                    o_atn_n = 1\x27b1;", "                    pe_n = 1\x27b1;")'
mutate "parity checked with checking disabled" $F '
s = s.replace("if (cfg1[4] && (^{s_db, s_dbp} == 1\x27b0)) begin", "if (^{s_db, s_dbp} == 1\x27b0) begin")'
mutate "target disconnect not noticed" $F '
s = s.replace("if (mode_i && !s_bsy && connected) begin", "if (1\x27b0) begin")'

# ---- the DMA port ----
mutate "DMA out of the chip: bytes in swapped lanes" $F '
s = s.replace("assign dack_dout  = {fifo[head], (dack_k == 2\x27d2) ? fifo[head + 4\x27d1] : 8\x27hFF};", "assign dack_dout  = {(dack_k == 2\x27d2) ? fifo[head + 4\x27d1] : 8\x27hFF, fifo[head]};")'
mutate "DMA into the chip: bytes in swapped lanes" $F '
s = s.replace("pb0 = dack_din[15:8];\n                pb1 = dack_din[7:0];", "pb0 = dack_din[7:0];\n                pb1 = dack_din[15:8];")'
mutate "DMA residual not filled with ones" $F '
s = s.replace("fifo[head + 4\x27d1] : 8\x27hFF};", "fifo[head + 4\x27d1] : 8\x27h00};")'
mutate "DMA taken without DREQ" $F '
s = s.replace("assign dack_ok    = dack_ready && !cs && !clk_en;", "assign dack_ok    = !cs && !clk_en;")'
mutate "DMA out moves two bytes with one in the FIFO" $F '
s = s.replace("((cnt == 5\x27d1 || dack_n == 2\x27d1) ? 2\x27d1 : 2\x27d2)", "((dack_n == 2\x27d1) ? 2\x27d1 : 2\x27d2)")'
mutate "DMA in moves two bytes with one left to count" $F '
s = s.replace("((dack_n == 2\x27d1 || remain == 17\x27d1) ? 2\x27d1 : 2\x27d2)", "((dack_n == 2\x27d1) ? 2\x27d1 : 2\x27d2)")'

# ---- the held-access window (esp53c96_pdma.sv) ----
P=esp53c96/esp53c96_pdma.sv
mutate "window: longword moves one half" $P '
s = s.replace("wire       p_last = (psiz != 2\x27b00 && psiz != 2\x27b11) || p_half;", "wire       p_last = 1\x27b1;")'
mutate "window: read halves in the wrong order" $P '
s = s.replace("pdout[31:16] <= dack_dout;", "pdout[15:0] <= dack_dout;")'
mutate "window: write takes the low half first" $P '
s = s.replace("assign dack_din = p_half ? pdin[15:0] : pdin[31:16];", "assign dack_din = p_half ? pdin[31:16] : pdin[15:0];")'
mutate "window: never ends in a bus error" $P '
s = s.replace("                        perr   <= 1\x27b1;\n", "")'
mutate "window: bus error as soon as DREQ is down, chip not stopped" $P '
s = s.replace("if ((irq && !drq) ||", "if ((!drq) ||")'

mutate "save residual byte holds back the last byte going out" $F '
s = s.replace("wire        drq_out = dma_out && !tc_zero && (room >= need_out);", "wire        drq_out = dma_out && !tc_zero && (room >= need_out) && !(data_ph && srb && remain == 17\x27d1);")'

mut_done
