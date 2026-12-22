#!/usr/bin/env bash
# mutants-i8042.sh - put 8042 defects back; tb_i8042 must fail on each.
#
# The defects a keyboard-controller model is known to grow: status bits
# in the wrong places (the AT and PS/2 layouts differ in bits 4..6), OBF
# cleared by a status read, the wrong interrupt for aux data, the
# command byte's enable bits swapped, a translation table entry off by
# one or the break prefix ANDed as the PS/2 text (wrongly) says,
# translating mouse data, an odd/even parity mix-up, bits taken MSB
# first, time-outs the wrong length, FE/FF swapped, the pulse mask not
# inverted, and the inhibit and password rules each half done.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8042
MUT_TB=tb/tb_i8042.cpp
MUT_SRC="common/rc_sync.sv i8042/i8042_xlat.sv i8042/i8042_ps2.sv i8042/i8042.sv"
MUT_INC="common i8042"
F=i8042/i8042.sv
P=i8042/i8042_ps2.sv
X=i8042/i8042_xlat.sv
mut_init

# ---- host interface and status ----
mutate "status read clears OBF too" $F '
s = s.replace("if (cs && rd && !a0) obf <= 1\x27b0;", "if (cs && rd) obf <= 1\x27b0;")'
mutate "F1 not taken from A0" $F '
s = s.replace("            f1   <= a0;", "            f1   <= 1\x27b1;")'
mutate "parity error and time-out bits swapped (the AT layout mixed in)" $F '
s = s.replace("wire [7:0] status = {st_perr, st_to,", "wire [7:0] status = {st_to, st_perr,")'
mutate "system flag not the command byte bit 2" $F '
s = s.replace("f1, ccb[2], ibf, obf};", "f1, 1\x27b0, ibf, obf};")'
mutate "inhibit bit not updated with the buffer" $F '
s = s.replace("st_inh <= p1_in[7];             // AT p. 1-50, bit 4", "")'
mutate "a good byte leaves the last error bits" $F '
s = s.replace("pend_upd <= 1\x27b1; pend_perr <= 1\x27b0; pend_to <= 1\x27b0;\n                            end\n                        end\n                    end else if (ah_v",
              "pend_upd <= 1\x27b0; pend_perr <= 1\x27b0; pend_to <= 1\x27b0;\n                            end\n                        end\n                    end else if (ah_v")'
mutate "a write while IBF is set is dropped" $F '
s = s.replace("            if (cs && wr) begin\n                ibuf <= din;\n                ibf  <= 1\x27b1;", "            if (cs && wr && !ibf) begin\n                ibuf <= din;\n                ibf  <= 1\x27b1;")'

# ---- interrupts ----
mutate "IRQ1 enabled by bit 1" $F '
s = s.replace("assign irq1  = obf && !st_aux && ccb[0];", "assign irq1  = obf && !st_aux && ccb[1];")'
mutate "IRQ12 for any output" $F '
s = s.replace("assign irq12 = obf &&  st_aux && ccb[1];", "assign irq12 = obf && ccb[1];")'
mutate "D3 output is not aux data" $F '
s = s.replace("pend_aux <= expect_d == E_OBA;", "pend_aux <= 1\x27b0;")'

# ---- commands ----
mutate "AA answers AA" $F '
s = s.replace("pend_v <= 1\x27b1; pend_d <= 8\x27h55;", "pend_v <= 1\x27b1; pend_d <= 8\x27hAA;")'
mutate "AA leaves the system flag" $F '
s = s.replace("ram[0][2] <= 1\x27b1;       // AT p. 1-50, bit 2", "")'
mutate "AD disables the aux port" $F '
s = s.replace("8\x27hAD: ram[0][4] <= 1\x27b1;", "8\x27hAD: ram[0][5] <= 1\x27b1;")'
mutate "A7 disables the keyboard" $F '
s = s.replace("8\x27hA7: ram[0][5] <= 1\x27b1;", "8\x27hA7: ram[0][4] <= 1\x27b1;")'
mutate "RAM addressed by four bits" $F '
s = s.replace("pend_d <= ram[ibuf[4:0]];", "pend_d <= ram[{1\x27b0, ibuf[3:0]}];")'
mutate "D1 swaps A20 and reset" $F '
s = s.replace("op_rc  <= ibuf[0];\n                                    op_a20 <= ibuf[1];", "op_rc  <= ibuf[1];\n                                    op_a20 <= ibuf[0];")'
mutate "pulse mask not inverted" $F '
s = s.replace("pulse   <= ~ibuf[3:0];", "pulse   <= ibuf[3:0];")'
mutate "pulse twice as long" $F '
s = s.replace("pulse_t <= 3\x27(PULSE_TICKS - 1);", "pulse_t <= 3\x27(2 * PULSE_TICKS - 1);")'
mutate "C0 data bits swapped" $F '
s = s.replace("wire [7:0] inport  = {p1_in[7:2], a_dat_lvl, k_dat_lvl};", "wire [7:0] inport  = {p1_in[7:2], k_dat_lvl, a_dat_lvl};")'
mutate "C2 polls the low half" $F '
s = s.replace("8\x27hC2: {st_perr, st_to, st_aux, st_inh} <= inport[7:4];", "8\x27hC2: {st_perr, st_to, st_aux, st_inh} <= inport[3:0];")'
mutate "D0 has IRQ1 and IRQ12 swapped" $F '
s = s.replace("!kbd_clk_pull, irq12, irq1,", "!kbd_clk_pull, irq1, irq12,")'
mutate "E0 reads the test inputs (the Type 2 behaviour)" $F '
s = s.replace("pend_v <= 1\x27b1; pend_d <= 8\x27h00;\n", "pend_v <= 1\x27b1; pend_d <= {6\x27d0, a_clk_lvl, k_clk_lvl};\n")'
mutate "interface test: stuck low and stuck high swapped" $F '
s = s.replace("fsm <= F_IDLE; pend_d <= 8\x27h01; pend_v <= 1\x27b1;", "fsm <= F_IDLE; pend_d <= 8\x27h02; pend_v <= 1\x27b1;")'
mutate "interface test reads the other link" $F '
s = s.replace("2\x27d0: if (!(ch ? a_clk_lvl : k_clk_lvl)) begin", "2\x27d0: if (!(ch ? k_clk_lvl : a_clk_lvl)) begin")'

# ---- the links, from the controller ----
mutate "a device may send while the buffer is full" $F '
s = s.replace("wire idle_room = fsm == F_IDLE && !pend_v && !obf;", "wire idle_room = fsm == F_IDLE && !pend_v;")'
mutate "parity error gives FE" $F '
s = s.replace("pend_v <= 1\x27b1; pend_d <= 8\x27hFF; pend_aux <= 1\x27b0;\n                            pend_upd <= 1\x27b1; pend_perr <= 1\x27b1;",
              "pend_v <= 1\x27b1; pend_d <= 8\x27hFE; pend_aux <= 1\x27b0;\n                            pend_upd <= 1\x27b1; pend_perr <= 1\x27b1;")'
mutate "transmit error gives FF" $F '
s = s.replace("// AT p. 1-48: not clocked out -- FE, time-out\n                        fsm <= F_IDLE;\n                        pend_v <= 1\x27b1; pend_d <= 8\x27hFE;",
              "// AT p. 1-48: not clocked out -- FE, time-out\n                        fsm <= F_IDLE;\n                        pend_v <= 1\x27b1; pend_d <= 8\x27hFF;")'
mutate "response time-out half as long" $F '
s = s.replace("end else if (tmr >= 15\x27(RESP_TIMEOUT)) begin", "end else if (tmr >= 15\x27(RESP_TIMEOUT / 2)) begin")'
mutate "bad-parity response does not set bit 7" $F '
s = s.replace("pend_upd <= 1\x27b1; pend_perr <= ch ? ah_perr : kh_perr;", "pend_upd <= 1\x27b1; pend_perr <= 1\x27b0;")'
mutate "D4 sends to the keyboard" $F '
s = s.replace("ch   <= expect_d == E_AUX;", "ch   <= 1\x27b0;")'
mutate "a disabled keyboard is sent to anyway" $F '
s = s.replace("? F_NOTX : F_TXREQ;", "? F_TXREQ : F_TXREQ;")'

# ---- translation ----
mutate "break prefix ANDed, as the PS/2 text says" $F '
s = s.replace("(kx | {f0_seen, 7\x27d0})", "(kx & {f0_seen, 7\x27h7f})")'
mutate "F0 itself translated and output" $F '
s = s.replace("end else if (ccb[6] && kh == 8\x27hF0) begin", "end else if (1\x27b0) begin")'
mutate "translation keyed to bit 5" $F '
s = s.replace("wire [7:0] kbyte = ccb[6] ?", "wire [7:0] kbyte = ccb[5] ?")'
mutate "aux data translated too" $F '
s = s.replace("pend_d    <= (ah_tmo || ah_perr) ? 8\x27hFF : ah;", "pend_d    <= (ah_tmo || ah_perr) ? 8\x27hFF : (ccb[6] ? kx : ah);")'
mutate "table: 5A (Enter) gives 1D" $X '
s = s.replace("8\x27h5A: o = 8\x27h1C;", "8\x27h5A: o = 8\x27h1D;")'
mutate "table: 78 (F11) left as the PS/2 figure prints it" $X '
s = s.replace("8\x27h78: o = 8\x27h57;", "")'
mutate "table: 83 (F7) missing" $X '
s = s.replace("8\x27h83: o = 8\x27h41;", "")'
mutate "table: a reserved code (6E) off by one" $X '
s = s.replace("8\x27h6E: o = 8\x27h7F;", "8\x27h6E: o = 8\x27h7E;")'

# ---- inhibit and password ----
mutate "inhibit override ignored" $F '
s = s.replace("wire kinh = !p1_in[7] && !ccb[3];", "wire kinh = !p1_in[7];")'
mutate "inhibit drops command responses too" $F '
s = s.replace("end else if (kinh && !kh_resp) begin", "end else if (kinh) begin")'
mutate "A4 answers FA with no password" $F '
s = s.replace("pend_d <= (pw_len != 0) ? 8\x27hFA : 8\x27hF1;", "pend_d <= 8\x27hFA;")'
mutate "secure mode takes commands" $F '
s = s.replace("if (ibf && !secure) begin", "if (ibf) begin")'
mutate "make codes compared, not skipped" $F '
s = s.replace("if (kbyte == ram[5\x27h16] || kbyte == ram[5\x27h17] || kbyte[7]) begin", "if (kbyte[7]) begin")'
mutate "secure mode passes aux data" $F '
s = s.replace("                        if (!secure) begin\n                            pend_v <= 1\x27b1; pend_aux <= 1\x27b1;", "                        if (1\x27b1) begin\n                            pend_v <= 1\x27b1; pend_aux <= 1\x27b1;")'

# ---- the link itself ----
mutate "receive checks even parity" $P '
s = s.replace("rx_perr  <= !(^{rx_d, rx_p}) || !dat_lvl;", "rx_perr  <= (^{rx_d, rx_p}) || !dat_lvl;")'
mutate "receive takes bits MSB first" $P '
s = s.replace("wire [7:0] rx_d  = sh[7:0];", "wire [7:0] rx_d  = {sh[0], sh[1], sh[2], sh[3], sh[4], sh[5], sh[6], sh[7]};")'
mutate "stop bit not checked" $P '
s = s.replace("rx_perr  <= !(^{rx_d, rx_p}) || !dat_lvl;", "rx_perr  <= !(^{rx_d, rx_p});")'
mutate "receive time-out twice as long" $P '
s = s.replace("end else if (tmr >= 15\x27(RX_TIMEOUT)) begin", "end else if (tmr >= 15\x27(2 * RX_TIMEOUT)) begin")'
mutate "send with even parity" $P '
s = s.replace("txd   <= {~^tx_byte, tx_byte};", "txd   <= {^tx_byte, tx_byte};")'
mutate "acknowledge bit ignored" $P '
s = s.replace("if (!dat_lvl) tx_ok  <= 1\x27b1;", "if (1\x27b1) tx_ok  <= 1\x27b1;")'
mutate "start-clocking time-out half as long" $P '
s = s.replace("end else if (tmr >= 15\x27(TX_START_TIMEOUT)) begin", "end else if (tmr >= 15\x27(TX_START_TIMEOUT / 2)) begin")'
mutate "no request to send: start bit with the clock released" $P '
s = s.replace("if (tmr >= 15\x27(RTS_TICKS - 1)) dpull <= 1\x27b1;", "")'
mutate "inhibit does not hold the clock" $P '
s = s.replace("assign clk_pull = (st == S_RTS) || (st == S_IDLE && !en);", "assign clk_pull = (st == S_RTS);")'
mutate "the controller's own clock release taken for a start bit" $P '
s = s.replace("if (en && own == 0 && clk_fall && !dat_lvl) begin", "if (en && clk_fall && !dat_lvl) begin")'
mutate "start detected on any clock fall" $P '
s = s.replace("if (en && own == 0 && clk_fall && !dat_lvl) begin", "if (en && own == 0 && clk_fall) begin")'

mut_done
