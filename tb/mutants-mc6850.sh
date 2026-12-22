#!/usr/bin/env bash
# mutants-mc6850.sh - put MC6850 defects back; tb_mc6850 must fail on each.
#
# The defects a 6850 model is known to grow: the power-on reset released
# by any control write or showing RTS during the first master reset;
# master reset not held, or clearing the control bits; the divide ratios
# or the 8/32-sample start validation one out, or a false start not
# restarting the count; word select decoded wrong (stop bits, parity
# sense, seven-bit D7 not stripped); the transmitter starting a
# character late or without waiting for its stop bits; TDRE not masked
# by /CTS; the transmit interrupt on the wrong CR6..5 code; break and
# RTS swapped; the overrun shown at once instead of after the valid
# character is read; RDRF cleared by that read; FE/PE not travelling with
# the character; the DCD latch cleared by a data read alone, by a status
# read taken before the transition, or not latched at all; DCD not
# inhibiting the receiver or not masking RDRF; IRQ not held off during
# master reset. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc6850
MUT_TB=tb/tb_mc6850.cpp
MUT_SRC="common/rc_sync.sv mc6850/mc6850.sv"
MUT_INC="common mc6850"
F=mc6850/mc6850.sv
mut_init

# ---- reset states ----
mutate "power-on reset released by any control write" $F '
s = s.replace("            else if (por_mr)\n", "            else\n")'
mutate "power-on reset released by the master reset itself" $F '
s = s.replace("                por_mr <= 1\x27b1;", "                por <= 1\x27b0;")'
mutate "no power-on reset" $F '
s = s.replace("            por    <= 1\x27b1;", "            por    <= 1\x27b0;")'
mutate "RTS not held during the first master reset" $F '
s = s.replace("assign rts_n    = por || cr[6:5] == 2\x27b10;", "assign rts_n    = cr[6:5] == 2\x27b10;")'
mutate "master reset is a pulse, not held" $F '
s = s.replace("wire in_reset = por || cr[1:0] == 2\x27b11;", "wire in_reset = por || wr_cr && din[1:0] == 2\x27b11;")'
mutate "master reset clears the control bits" $F '
s = s.replace("            cr <= din;", "            cr <= din[1:0] == 2\x27b11 ? 8\x27h03 : din;")'
mutate "IRQ not held off in reset" $F '
s = s.replace("wire irq    = !in_reset && (tx_irq || rx_irq);", "wire irq    = tx_irq || rx_irq;")'
mutate "master reset leaves TDR full" $F '
s = s.replace("            tdr_full <= 1\x27b0;\n            tx_bit", "            tx_bit")'
mutate "master reset does not stop the transmitter" $F '
s = s.replace("        if (rst || in_reset) begin\n            tst      <= T_IDLE;", "        if (rst) begin\n            tst      <= T_IDLE;")'
mutate "master reset leaves the receiver status" $F '
s = s.replace("        if (rst || in_reset) begin\n            rdrf     <= 1\x27b0;", "        if (rst) begin\n            rdrf     <= 1\x27b0;")'
mutate "TDRE not inhibited during reset" $F '
s = s.replace("wire tdre_s = !tdr_full && !cts_s && !in_reset;", "wire tdre_s = !tdr_full && !cts_s;")'
mutate "a TDR write during reset is kept" $F '
s = s.replace("            tdr_full <= 1\x27b0;\n            tx_bit", "            tdr_full <= wr_tdr || (tdr_full && !(wr_cr && din[1:0] == 2\x27b11));\n            tx_bit")' \
    $F 's = s.replace("        if (wr_tdr && !in_reset)", "        if (wr_tdr)")'

# ---- word select and divide ----
mutate "divide by 16 is 17" $F '
s = s.replace("wire [5:0] div_top = cr[1:0] == 2\x27b01 ? 6\x27d15", "wire [5:0] div_top = cr[1:0] == 2\x27b01 ? 6\x27d16")'
mutate "divide by 64 is 63" $F '
s = s.replace(": 6\x27d63;   // N - 1", ": 6\x27d62;   // N - 1")'
mutate "/16 start validated after 7 samples" $F '
s = s.replace("wire [5:0] div_mid = cr[1:0] == 2\x27b01 ? 6\x27d7 ", "wire [5:0] div_mid = cr[1:0] == 2\x27b01 ? 6\x27d6 ")'
mutate "/16 start validated after 9 samples" $F '
s = s.replace("wire [5:0] div_mid = cr[1:0] == 2\x27b01 ? 6\x27d7 ", "wire [5:0] div_mid = cr[1:0] == 2\x27b01 ? 6\x27d8 ")'
mutate "/64 start validated after 31 samples" $F '
s = s.replace(": 6\x27d31;   // N/2 - 1", ": 6\x27d30;   // N/2 - 1")'
mutate "false start does not restart the count" $F '
s = s.replace("                    if (rxd_s) begin\n                        rx_cnt <= 6\x27d0;", "                    if (rxd_s) begin\n                        rx_cnt <= rx_cnt;")'
mutate "no false-start deletion: one low sample starts" $F '
s = s.replace("end else if (div1 || rx_cnt == div_mid) begin", "end else if (1\x27b1) begin")'
mutate "divide by 1 treated as 16" $F '
s = s.replace("wire       div1    = cr[1:0] == 2\x27b00;", "wire       div1    = 1\x27b0;")'
mutate "two stop bits never" $F '
s = s.replace("wire       stop2   = !cr[3] && !(cr[4] && cr[2]);", "wire       stop2   = 1\x27b0;")'
mutate "8N1 sends two stop bits" $F '
s = s.replace("wire       stop2   = !cr[3] && !(cr[4] && cr[2]);", "wire       stop2   = !cr[3];")'
mutate "7-bit 1-stop modes send two" $F '
s = s.replace("wire       stop2   = !cr[3] && !(cr[4] && cr[2]);", "wire       stop2   = !(cr[4] && cr[2]);")'
mutate "8-bit modes never carry parity" $F '
s = s.replace("wire       par_en  = !cr[4] || cr[3];", "wire       par_en  = !cr[4];")'
mutate "8N modes carry parity" $F '
s = s.replace("wire       par_en  = !cr[4] || cr[3];", "wire       par_en  = 1\x27b1;")'
mutate "parity sense from CR3" $F '
s = s.replace("wire       par_odd = cr[2];", "wire       par_odd = cr[3];")'
mutate "transmit parity sense inverted" $F '
s = s.replace("wire tx_par = par_odd ? ~^tx_sr_m : ^tx_sr_m;", "wire tx_par = par_odd ? ^tx_sr_m : ~^tx_sr_m;")'
mutate "receive parity sense inverted" $F '
s = s.replace("(par_odd ? ~^rx_data : ^rx_data)", "(par_odd ? ^rx_data : ~^rx_data)")'
mutate "transmit parity over D7 in 7-bit modes" $F '
s = s.replace("wire [7:0] tx_sr_m = w8 ? tx_sr : {1\x27b0, tx_sr[6:0]};", "wire [7:0] tx_sr_m = tx_sr;")'
mutate "receiver does not strip D7 in 7-bit modes" $F '
s = s.replace("wire [7:0] rx_data = w8 ? rx_sr : {1\x27b0, rx_sr[6:0]};", "wire [7:0] rx_data = rx_sr;")'
mutate "seven-bit words have eight bits" $F '
s = s.replace("wire [2:0] last_bit = w8 ? 3\x27d7 : 3\x27d6;", "wire [2:0] last_bit = 3\x27d7;")'

# ---- transmitter ----
mutate "transmitter sends MSB first" $F '
s = s.replace("tx_line <= tx_sr[tx_bit + 3\x27d1];", "tx_line <= tx_sr[3\x27d6 - tx_bit];")' \
    $F 's = s.replace("tx_line <= tx_sr[0];", "tx_line <= tx_sr[7];")'
mutate "idle transmitter waits a bit time before the start bit" $F '
s = s.replace("                    default: begin    // T_IDLE\n                        if (tx_load) begin\n                            tst     <= T_START;\n                            tx_line <= 1\x27b0;", "                    default: begin    // T_IDLE\n                        if (tx_load) begin\n                            tst     <= T_START;\n                            tx_line <= 1\x27b1;")'
mutate "TDRE set at the end of the character, not its start" $F '
s = s.replace("            if (tx_load) begin\n                tx_sr    <= tdr;\n                tdr_full <= 1\x27b0;", "            if (tx_load) begin\n                tx_sr    <= tdr;\n            end\n            if (tx_bit_en && tst == T_STOP) begin\n                tdr_full <= 1\x27b0;")'
mutate "second character does not wait for the second stop bit" $F '
s = s.replace("(tst == T_STOP && (tx_stop || !stop2))", "(tst == T_STOP)")'
mutate "TDRE not inhibited by CTS" $F '
s = s.replace("wire tdre_s = !tdr_full && !cts_s && !in_reset;", "wire tdre_s = !tdr_full && !in_reset;")'
mutate "CTS status bit inverted" $F '
s = s.replace("wire [7:0] sr = {irq, pe, ovr, fe, cts_s,", "wire [7:0] sr = {irq, pe, ovr, fe, !cts_s,")'
mutate "transmit interrupt on CR6..5 = 10" $F '
s = s.replace("wire tx_irq = cr[6:5] == 2\x27b01 && tdre_s;", "wire tx_irq = cr[6:5] == 2\x27b10 && tdre_s;")'
mutate "transmit interrupt on CR5 alone" $F '
s = s.replace("wire tx_irq = cr[6:5] == 2\x27b01 && tdre_s;", "wire tx_irq = cr[5] && tdre_s;")'
mutate "RTS high on break" $F '
s = s.replace("assign rts_n    = por || cr[6:5] == 2\x27b10;", "assign rts_n    = por || cr[6];")'
mutate "no break" $F '
s = s.replace("assign txd      = tx_line && !(!por && cr[6:5] == 2\x27b11);", "assign txd      = tx_line;")'
mutate "break on CR6 alone" $F '
s = s.replace("assign txd      = tx_line && !(!por && cr[6:5] == 2\x27b11);", "assign txd      = tx_line && !(!por && cr[6]);")'
mutate "word select latched per character" $F '
s = s.replace("wire [2:0] last_bit = w8 ? 3\x27d7 : 3\x27d6;", "logic w8_q; always_ff @(posedge clk) if (tx_load) w8_q <= w8;\n    wire [2:0] last_bit = w8_q ? 3\x27d7 : 3\x27d6;")'

# ---- receiver ----
mutate "receiver samples a clock early" $F '
s = s.replace("wire rx_samp = rxc_en && (div1 || rx_cnt == div_top);", "wire rx_samp = rxc_en && (div1 || rx_cnt == div_top - 6\x27d1);")'
mutate "no framing check in two-stop modes" $F '
s = s.replace("wire rx_fe = !rxd_s;", "wire rx_fe = !rxd_s && !stop2;")'
mutate "framing error inverted" $F '
s = s.replace("wire rx_fe = !rxd_s;", "wire rx_fe = rxd_s;")'
mutate "parity never checked" $F '
s = s.replace("wire rx_pe = par_en && (", "wire rx_pe = 1\x27b0 && (")'
mutate "FE and PE cleared by a read of data" $F '
s = s.replace("                end else begin\n                    rdrf <= 1\x27b0;\n                end", "                end else begin\n                    rdrf <= 1\x27b0;\n                    fe   <= 1\x27b0;\n                    pe   <= 1\x27b0;\n                end")'
mutate "read of data does not clear RDRF" $F '
s = s.replace("                end else begin\n                    rdrf <= 1\x27b0;\n                end", "                end else begin\n                end")'
mutate "a read of status clears RDRF" $F '
s = s.replace("            if (rd_rdr) begin\n                if (ovr) begin", "            if (rd_sr) rdrf <= 1\x27b0;\n            if (rd_rdr) begin\n                if (ovr) begin")'
mutate "a new character overwrites a full RDR" $F '
s = s.replace("                if (rdrf_after) begin\n                    ovr_pend <= 1\x27b1;\n                end else begin", "                if (rdrf_after) ovr_pend <= 1\x27b1;\n                begin")'
mutate "overrun shown at once" $F '
s = s.replace("wire [7:0] sr = {irq, pe, ovr, fe,", "wire [7:0] sr = {irq, pe, ovr || ovr_pend, fe,")'
mutate "overrun read clears RDRF at the first read" $F '
s = s.replace("                    ovr      <= 1\x27b1;\n                    ovr_pend <= 1\x27b0;", "                    ovr      <= 1\x27b1;\n                    ovr_pend <= 1\x27b0;\n                    rdrf     <= 1\x27b0;")'
mutate "overrun never cleared by a read" $F '
s = s.replace("                if (ovr) begin\n                    ovr  <= 1\x27b0;", "                if (ovr) begin\n                    ovr  <= 1\x27b1;")'
mutate "receive interrupt ignores RIE" $F '
s = s.replace("wire rx_irq = cr[7] && (", "wire rx_irq = (")'
mutate "receive interrupt enabled by CR6" $F '
s = s.replace("wire rx_irq = cr[7] && (", "wire rx_irq = cr[6] && (")'

# ---- DCD ----
mutate "DCD not latched" $F '
s = s.replace("            if (dcd_rise)\n                dcd_lat <= 1\x27b1;", "")'
mutate "DCD latch cleared by a data read alone" $F '
s = s.replace("            if (rd_rdr && dcd_arm) begin", "            if (rd_rdr) begin")'
mutate "DCD armed by any status read" $F '
s = s.replace("            end else if (rd_sr && dcd_lat) begin", "            end else if (rd_sr) begin")'
mutate "DCD latch cleared by a status read alone" $F '
s = s.replace("            if (rd_rdr && dcd_arm) begin", "            if (rd_sr && dcd_lat) begin")'
mutate "DCD sampled without RX CLK" $F '
s = s.replace("        else if (rxc_en)\n            dcd_q <= dcd_s;", "        else\n            dcd_q <= dcd_s;")'
mutate "DCD status bit does not follow the input" $F '
s = s.replace("cts_s, dcd_lat || dcd_q, tdre_s", "cts_s, dcd_lat, tdre_s")'
mutate "DCD latch survives master reset" $F '
s = s.replace("        if (rst || in_reset) begin\n            dcd_lat <= 1\x27b0;", "        if (rst) begin\n            dcd_lat <= 1\x27b0;")'
mutate "DCD does not inhibit the receiver" $F '
s = s.replace("        if (rst || in_reset || dcd_q) begin", "        if (rst || in_reset) begin")'
mutate "DCD does not mask RDRF" $F '
s = s.replace("wire rdrf_s = rdrf && !dcd_q;", "wire rdrf_s = rdrf;")'
mutate "DCD interrupt ignores RIE" $F '
s = s.replace("wire rx_irq = cr[7] && (rdrf_s || ovr || dcd_lat);", "wire rx_irq = cr[7] && (rdrf_s || ovr) || dcd_lat;")'

# ---- bus ----
mutate "status and data swapped on RS" $F '
s = s.replace("assign dout    = rs ? rdr : sr;", "assign dout    = rs ? sr : rdr;")'
mutate "dout_oe on writes too" $F '
s = s.replace("assign dout_oe = cs && rw;", "assign dout_oe = cs;")'
mutate "access without E" $F '
s = s.replace("wire rd_rdr = e_en && cs &&  rw &&  rs;", "wire rd_rdr = cs &&  rw &&  rs;")'
mutate "TDR write decoded as control" $F '
s = s.replace("wire wr_cr  = e_en && cs && !rw && !rs;", "wire wr_cr  = e_en && cs && !rw;")'
mutate "IRQ status bit not the output" $F '
s = s.replace("wire [7:0] sr = {irq,", "wire [7:0] sr = {rx_irq,")'

mut_done
