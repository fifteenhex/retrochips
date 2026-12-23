#!/usr/bin/env bash
# mutants-scn2681.sh - put SCN2681 defects back; tb_scn2681 must fail on each.
#
# The defects a 2681 model is known to grow: a BRG divisor off by one or
# the two ACR[7] sets confused; external clocks on the wrong edge or the
# 1X/16X choice inverted; the MR pointer not moved by a read, or not
# reset; a command decoded as its neighbour; start-bit validation one
# clock short or long, or a high sample not abandoning it; sampling off
# the bit centre; parity sense, force parity or the A/D bit wrong; the
# stop-bit table or the five-bit half bit wrong; the FIFO one deep too
# many or too few, FFULL cleared under a waiting character, overrun on
# the wrong event; block mode not accumulating; break as a framing error
# or its end not waiting for mark; TxRDY/TxEMT on the wrong events; the
# disable command dropping the characters it must finish; break not
# deferred; CTS ignored; the counter/timer reloading at the wrong count,
# its ISR bit on the wrong edge, stop stopping the timer, or a counter
# that stops at terminal count; IP change detection on one sample; ISR
# bits in the wrong places, IMR not masking; OPR set/reset swapped, OP
# pins not inverted, OPCR functions crossed; the channel modes. Each is a
# one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=scn2681
MUT_TB=tb/tb_scn2681.cpp
MUT_SRC="common/rc_sync.sv scn2681/scn2681_clksel.sv scn2681/scn2681_ct.sv scn2681/scn2681_chan.sv scn2681/scn2681.sv"
MUT_INC="common scn2681"
C=scn2681/scn2681_chan.sv
T=scn2681/scn2681.sv
K=scn2681/scn2681_ct.sv
S=scn2681/scn2681_clksel.sv
mut_init

# ---- baud rate generator and clock selection ----
mutate "9600 divisor 25 instead of 24" $S '
s = s.replace("5\x27b0_1011, 5\x27b1_1011: div = 13\x27d24;", "5\x27b0_1011, 5\x27b1_1011: div = 13\x27d25;")'
mutate "BRG divider wraps one late" $S '
s = s.replace("wire         wrap = cnt >= div - 13\x27d1;", "wire         wrap = cnt >= div;")'
mutate "ACR[7] sets swapped" $S '
s = s.replace("unique case ({acr7, code})", "unique case ({!acr7, code})")'
mutate "1050 baud is 2000 in set 1" $S '
s = s.replace("5\x27b0_0111: div = 13\x27d220;", "5\x27b0_0111: div = 13\x27d115;")'
mutate "1X and 16X external swapped" $S '
s = s.replace("            is1x = code[0];", "            is1x = !code[0];")'
mutate "transmitter external clock on the rising edge" $T '
s = s.replace(".ext_en(ip_fall[3])", ".ext_en(ip_rise[3])")'
mutate "receiver external clock on the falling edge" $T '
s = s.replace(".ext_en(ip_rise[4])", ".ext_en(ip_fall[4])")'
mutate "channel B transmitter clock on IP6" $T '
s = s.replace(".ext_en(ip_fall[5])", ".ext_en(ip_fall[6])")'
mutate "timer clock code ignored" $S '
s = s.replace("end else if (code == 4\x27b1101) begin", "end else if (code == 4\x27b1111) begin")'

# ---- MR pointer and commands ----
mutate "MR read does not move the pointer" $C '
s = s.replace("            if (wr_mr || rd_mr)", "            if (wr_mr)")'
mutate "reset pointer command ignored" $C '
s = s.replace("            if (c_ptr)\n                mr_ptr <= 1\x27b0;", "")'
mutate "reset receiver decoded as reset transmitter" $C '
s = s.replace("wire       c_rx_rst = wr_cr && misc == 3\x27b010;", "wire       c_rx_rst = wr_cr && misc == 3\x27b011;")'
mutate "reset error decoded as 101" $C '
s = s.replace("wire       c_err    = wr_cr && misc == 3\x27b100;", "wire       c_err    = wr_cr && misc == 3\x27b101;")'
mutate "start and stop break swapped" $C '
s = s.replace("wire       c_sbrk   = wr_cr && misc == 3\x27b110;", "wire       c_sbrk   = wr_cr && misc == 3\x27b111;")' \
    $C 's = s.replace("wire       c_ebrk   = wr_cr && misc == 3\x27b111;", "wire       c_ebrk   = wr_cr && misc == 3\x27b110;")'
mutate "reset break change command ignored" $C '
s = s.replace("        else if (c_dbrk)\n            dbrk <= 1\x27b0;", "")'
mutate "start break accepted while disabled" $C '
s = s.replace("            if (c_sbrk && tx_en_n)", "            if (c_sbrk)")'

# ---- transmitter ----
mutate "THR writable while disabled" $C '
s = s.replace("            if (wr_thr && tx_en) begin", "            if (wr_thr) begin")'
mutate "disable drops the character in THR" $C '
s = s.replace("    wire tx_go    = thr_full && cts_ok;", "    wire tx_go    = thr_full && cts_ok && tx_en;")'
mutate "TxRDY not reset by disable" $C '
s = s.replace("    assign txrdy    = tx_en && !thr_full && !echo;", "    assign txrdy    = !thr_full && !echo;")'
mutate "TxEMT set while a character is in THR" $C '
s = s.replace("    wire tx_empty = !thr_full && (", "    wire tx_empty = (")'
mutate "even and odd parity swapped" $C '
s = s.replace("    wire tpar = pmode == 2\x27b00 ? (^(tsr & tmask)) ^ mr1[2] : mr1[2];", "    wire tpar = pmode == 2\x27b00 ? (^(tsr & tmask)) ^ !mr1[2] : mr1[2];")'
mutate "force parity sends the computed parity" $C '
s = s.replace("    wire tpar = pmode == 2\x27b00 ?", "    wire tpar = pmode != 2\x27b11 ?")'
mutate "stop length table one sixteenth long" $C '
s = s.replace(": 6\x27d9 + {2\x27b00, mr2[3:0]}", ": 6\x27d10 + {2\x27b00, mr2[3:0]}")'
mutate "five-bit half bit missing" $C '
s = s.replace("(mr1[1:0] == 2\x27b00 ? 6\x27d8 : 6\x27d0)", "6\x27d0")'
mutate "1X two stop bits ignored" $C '
s = s.replace("    wire stop_end = tx_1x ? tcnt[0] == mr2[3] :", "    wire stop_end = tx_1x ? 1\x27b1 :")'
mutate "CTS ignored" $C '
s = s.replace("    wire cts_ok   = !mr2[4] || !cts_n;", "    wire cts_ok   = 1\x27b1;")'
mutate "break not deferred behind THR" $C '
s = s.replace("                        if (tx_go) begin\n                            tst      <= T_START;\n                            tsr      <= thr;\n                            thr_full <= 1\x27b0;\n                            rts_arm  <= 1\x27b1;", "                        if (tx_go && !brk_req) begin\n                            tst      <= T_START;\n                            tsr      <= thr;\n                            thr_full <= 1\x27b0;\n                            rts_arm  <= 1\x27b1;")'
mutate "stop break ignored" $C '
s = s.replace("            if (c_ebrk || c_tx_dis)", "            if (c_tx_dis)")'
mutate "auto RTS while enabled" $C '
s = s.replace("rts_arm && !tx_en && mr2[5] && !rst", "rts_arm && mr2[5] && !rst")'
mutate "reset transmitter leaves THR" $C '
s = s.replace("            thr_full <= 1\x27b0;\n            brk_req  <= 1\x27b0;", "            brk_req  <= 1\x27b0;")'

# ---- receiver ----
mutate "start validated after 6 clocks" $C '
s = s.replace("                    end else if (rcnt == 4\x27d7) begin\n                        rs   <= R_DATA;", "                    end else if (rcnt == 4\x27d6) begin\n                        rs   <= R_DATA;")' \
    $C 's = s.replace("if (rs == R_START && !r_in && rcnt == 4\x27d7) start_ok", "if (rs == R_START && !r_in && rcnt == 4\x27d6) start_ok")'
mutate "start validated after 8 clocks" $C '
s = s.replace("                    end else if (rcnt == 4\x27d7) begin\n                        rs   <= R_DATA;", "                    end else if (rcnt == 4\x27d8) begin\n                        rs   <= R_DATA;")' \
    $C 's = s.replace("if (rs == R_START && !r_in && rcnt == 4\x27d7) start_ok", "if (rs == R_START && !r_in && rcnt == 4\x27d8) start_ok")'
mutate "a high sample does not abandon the start" $C '
s = s.replace("                R_START: begin                   // 16X: the next 7 clocks\n                    if (r_in) begin", "                R_START: begin                   // 16X: the next 7 clocks\n                    if (1\x27b0) begin")'
mutate "no transition needed: a low line is a start" $C '
s = s.replace("                    end else if (armed) begin", "                    end else begin")'
mutate "data sampled one clock early" $C '
s = s.replace("    wire r_samp  = r_1x || rcnt == 4\x27d15;", "    wire r_samp  = r_1x || rcnt == 4\x27d14;")'
mutate "receiver parity sense inverted" $C '
s = s.replace(": (pmode == 2\x27b00 ? rpar != ((^(rsr & tmask)) ^ mr1[2])", ": (pmode == 2\x27b00 ? rpar == ((^(rsr & tmask)) ^ mr1[2])")'
mutate "forced parity not checked" $C '
s = s.replace(": (pmode == 2\x27b01 ? rpar != mr1[2] : 1\x27b0));", ": 1\x27b0);")'
mutate "unused high bits not cleared" $C '
s = s.replace("    wire [10:0]  newc  = {rbrk, rfe, rpe, rsr & tmask};", "    wire [10:0]  newc  = {rbrk, rfe, rpe, rsr | ~tmask};")'
mutate "break flagged as framing error too" $C '
s = s.replace("    wire        rfe  = !r_in && !rz;", "    wire        rfe  = !r_in;")'
mutate "break end needs no mark" $C '
s = s.replace("                    else if (r_1x || rcnt == 4\x27d7) begin\n                        rs    <= R_IDLE;", "                    else if (1\x27b1) begin\n                        rs    <= R_IDLE;")' \
    $C 's = s.replace("if (rs == R_BRK && r_in && (r_1x || rcnt == 4\x27d7)) brk_end", "if (rs == R_BRK && r_in) brk_end")'
mutate "break end not a change in break" $C '
s = s.replace("        else if ((done && rbrk) || brk_end)", "        else if (done && rbrk)")'
mutate "framing error waits for mark" $C '
s = s.replace("                        rs    <= r_1x ? R_IDLE : R_FE;", "                        rs    <= R_BRK;")'
mutate "receiver disable ignored" $C '
s = s.replace("    wire rx_en_n = (rx_en || c_rx_en) && !c_rx_dis && !c_rx_rst;", "    wire rx_en_n = (rx_en || c_rx_en) && !c_rx_rst;")'
mutate "multidrop keeps data characters while disabled" $C '
s = s.replace("    wire         keep  = done && !remote && !(mdrop && !rx_en && !rpar);", "    wire         keep  = done && !remote;")'

# ---- FIFO and status ----
mutate "FIFO two deep" $C '
s = s.replace("n != 2\x27d3", "n < 2\x27d2").replace("wire       ffull = cnt == 2\x27d3;", "wire       ffull = cnt == 2\x27d2;")'
mutate "no waiting character in the shift register" $C '
s = s.replace("            end else if (!hv) begin\n                h  = newc;", "            end else if (1\x27b0) begin\n                h  = newc;")'
mutate "overrun at the character end, not its start bit" $C '
s = s.replace("        if (start_ok && n == 2\x27d3 && hv) begin", "        if (1\x27b0) begin")'
mutate "overrun drops the new character instead" $C '
s = s.replace("        if (start_ok && n == 2\x27d3 && hv) begin\n            hv   = 1\x27b0;", "        if (start_ok && n == 2\x27d3 && hv) begin\n            hv   = 1\x27b1;")'
mutate "reset error does not clear overrun" $C '
s = s.replace("            oe_n = 1\x27b0;\n        end", "        end")'
mutate "block mode not accumulated" $C '
s = s.replace("    wire [2:0] errs = remote ? 3\x27b000 : (mr1[5] ? acc | top : top);", "    wire [2:0] errs = remote ? 3\x27b000 : top;")'
mutate "FFULL as RxRDY on the interrupt" $C '
s = s.replace("    assign isr_rx = mr1[6] ? ffull : rxrdy;", "    assign isr_rx = rxrdy;")'
mutate "SR TxEMT and TxRDY swapped" $C '
s = s.replace("    assign sr     = {errs, oe && !remote, txemt, txrdy, ffull, rxrdy};", "    assign sr     = {errs, oe && !remote, txrdy, txemt, ffull, rxrdy};")'
mutate "RTS flow control not released" $C '
s = s.replace("            rts_n = rts_hold && n == 2\x27d3;", "            rts_n = rts_hold;")'

# ---- channel modes ----
mutate "local loop leaves TxD running" $C '
s = s.replace("(local_l ? 1\x27b1 : tline)", "tline")'
mutate "remote loop gives characters to the CPU" $C '
s = s.replace("    wire         keep  = done && !remote &&", "    wire         keep  = done &&")'
mutate "echo leaves TxRDY active" $C '
s = s.replace("    assign txrdy    = tx_en && !thr_full && !echo;", "    assign txrdy    = tx_en && !thr_full;")'

# ---- counter/timer ----
mutate "timer reloads at 0000, not 0001" $K '
s = s.replace("    wire  tc = count == 16\x27d1;", "    wire  tc = count == 16\x27d0;")'
mutate "timer ISR[3] on every terminal count" $K '
s = s.replace("                    if (!out)\n                        rdy <= 1\x27b1;", "                    rdy <= 1\x27b1;")'
mutate "stop command stops the timer" $K '
s = s.replace("            if (src && timer) begin", "            if (src && timer && run) begin")'
mutate "counter stops at terminal count" $K '
s = s.replace("                if (tc) begin\n                    rdy <= 1\x27b1;\n                    out <= 1\x27b0;", "                if (tc) begin\n                    rdy <= 1\x27b1;\n                    run <= 1\x27b0;\n                    out <= 1\x27b0;")'
mutate "stop does not clear ISR[3]" $K '
s = s.replace("                rdy <= 1\x27b0;\n                run <= 1\x27b0;", "                run <= 1\x27b0;")'
mutate "X1/16 is X1/8" $K '
s = s.replace("    wire x1_16  = x1_en && x1_pre == 4\x27d15;", "    wire x1_16  = x1_en && x1_pre[2:0] == 3\x27d7;")'
mutate "ACR 101 is IP2, not IP2/16" $K '
s = s.replace("            3\x27b101: src = ip2_16;", "            3\x27b101: src = ip2_en;")'
mutate "counter on TxCB counts TxCA" $K '
s = s.replace("            3\x27b010: src = txb_en;", "            3\x27b010: src = txa_en;")'
mutate "start does not set the output high" $K '
s = s.replace("            count <= preload;\n            out   <= 1\x27b1;\n            run   <= 1\x27b1;", "            count <= preload;\n            run   <= 1\x27b1;")'

# ---- top: IP change, ISR, OP ----
mutate "IP change on one sample" $T '
s = s.replace("if (ip_s[i] == ip_last[i] && ip_s[i] != ip_acc[i]) begin", "if (ip_s[i] != ip_acc[i]) begin")'
mutate "IPCR read does not clear" $T '
s = s.replace("            if (rsel[4])\n                delta <= 4\x27b0000;", "")'
mutate "ISR[7] ignores ACR enables" $T '
s = s.replace("    wire       ipc = |(delta & acr[3:0]);", "    wire       ipc = |delta;")'
mutate "IMR does not mask" $T '
s = s.replace("    assign intr_pull = |(isr & imr);", "    assign intr_pull = |isr;")'
mutate "ISR counter bit in bit 2" $T '
s = s.replace("isr_rxb, txrdyb, ct_rdy, dbrka, isr_rxa,", "isr_rxb, txrdyb, dbrka, ct_rdy, isr_rxa,")'
mutate "set and reset OPR swapped" $T '
s = s.replace("opr <= (opr | (wsel[14] ? din : 8\x27h00)) & ~(wsel[15] ? din : 8\x27h00)", "opr <= (opr | (wsel[15] ? din : 8\x27h00)) & ~(wsel[14] ? din : 8\x27h00)")'
mutate "OP pins not the complement of OPR" $T '
s = s.replace("        opcr[7] ? !txrdyb : !opr[7],", "        opcr[7] ? !txrdyb : opr[7],")'
mutate "OP6 and OP7 functions crossed" $T '
s = s.replace("        opcr[6] ? !txrdya : !opr[6],", "        opcr[6] ? !txrdyb : !opr[6],")'
mutate "OP4 not open drain" $T '
s = s.replace("    assign op_od = {opcr[7], opcr[6], opcr[5], opcr[4],", "    assign op_od = {opcr[7], opcr[6], opcr[5], 1\x27b0,")'
mutate "OP3 01 and 10 swapped" $T '
s = s.replace("            2\x27b01: op3 = ct_out;", "            2\x27b01: op3 = txb_1x ? txb_l : txb1x_l;")'
mutate "IP register bit 7 reads 0" $T '
s = s.replace("            4\x27hd: dout = {1\x27b1, ip_s};", "            4\x27hd: dout = {1\x27b0, ip_s};")'
mutate "dout_oe on writes" $T '
s = s.replace("    assign dout_oe = cs && rw;", "    assign dout_oe = cs;")'
mutate "start counter by any read" $T '
s = s.replace(".start(rsel[14])", ".start(rsel[14] || rsel[6])")'
mutate "RESET leaves OPCR" $T '
s = s.replace("            opcr <= 8\x27h00;\n            opr  <= 8\x27h00;", "            opr  <= 8\x27h00;")'

mut_done
