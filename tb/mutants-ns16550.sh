#!/usr/bin/env bash
# mutants-ns16550.sh - put 16550 defects back; tb_ns16550 must fail on each.
#
# The defects a 16550 model is known to grow: a baud counter one count
# out, the receiver sampling off mid-bit, parity senses crossed, the
# 16450 and FIFO overrun rules swapped, line errors shown on arrival
# instead of at the top of the FIFO, LSR7 cleared too eagerly, a timeout
# of three character times, the transmitter interrupt delay missing or
# applied always, IIR priorities crossed, any IIR read acknowledging
# THRE, TERI on the wrong edge, loopback wired to the wrong MSR bits,
# and DMA mode 1 without its hysteresis. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ns16550
MUT_TB=tb/tb_ns16550.cpp
MUT_SRC="common/rc_sync.sv ns16550/ns16550.sv"
MUT_INC="common ns16550"
F=ns16550/ns16550.sv
mut_init

# ---- baud generator ----
mutate "baud period N+1" $F '
s = s.replace("bcnt <= (bcnt == 16\x27d1) ? divisor", "bcnt <= (bcnt == 16\x27d0) ? divisor")'
mutate "divisor write does not reload the counter" $F '
s = s.replace("""        if (wr_dll)
            bcnt <= {dlm, din};
        else if (wr_dlm)
            bcnt <= {din, dll};
        else if (xin_en)""", """        if (xin_en)""")'
mutate "/BAUDOUT low for one XIN cycle" $F '
s = s.replace("!(bcnt == 16\x27d1 || (bcnt == 16\x27d2 && divisor != 16\x27d2))", "!(bcnt == 16\x27d1)")'

# ---- character format ----
mutate "1.5 stop bits sent as 2" $F '
s = s.replace("(lcr[1:0] == 2\x27d0 ? 6\x27d24 : 6\x27d32)", "6\x27d32")'
mutate "LCR2 ignored: always one stop bit" $F '
s = s.replace("!lcr[2] ? 6\x27d16 :", "1\x27b1 ? 6\x27d16 :")'
mutate "character time without the parity bit" $F '
s = s.replace("{nbits + {3\x27b000, pen} + 4\x27d1, 4\x27b0000}", "{nbits + 4\x27d1, 4\x27b0000}")'
mutate "transmit parity sense crossed" $F '
s = s.replace("(eps ? ^tx_sr_masked : ~^tx_sr_masked)", "(eps ? ~^tx_sr_masked : ^tx_sr_masked)")'
mutate "transmit stick parity inverted" $F '
s = s.replace("stick ? !eps : (eps ? ^tx_sr_masked", "stick ? eps : (eps ? ^tx_sr_masked")'
mutate "transmit parity over all eight THR bits" $F '
s = s.replace("(eps ? ^tx_sr_masked : ~^tx_sr_masked)", "(eps ? ^tx_sr : ~^tx_sr)")'
mutate "receive parity sense crossed" $F '
s = s.replace("(eps ? ^rx_sr : ~^rx_sr)", "(eps ? ~^rx_sr : ^rx_sr)")'
mutate "receive stick parity inverted" $F '
s = s.replace("stick ? !eps : (eps ? ^rx_sr", "stick ? eps : (eps ? ^rx_sr")'

# ---- transmitter ----
mutate "transmitter bit order reversed after bit 0" $F '
s = s.replace("tx_line <= tx_sr[tx_bit + 3\x27d1];", "tx_line <= tx_sr[3\x27d6 - tx_bit];")'
mutate "start bit at once, not on the bit clock (tIRS)" $F '
s = s.replace("if (tx_tick == 4\x27d15 && tx_armed && tx_n != 5\x27d0) begin", "if (tx_n != 5\x27d0) begin")'
mutate "THR to shift register at the start edge (tSTI 0)" $F '
s = s.replace("tst == T_START && tx_tick == 4\x27d7", "tst == T_START && tx_tick == 4\x27d0")
s = s.replace("""                    T_START: begin
                        if (tx_tick == 4\x27d7) begin""", """                    T_START: begin
                        if (tx_tick == 4\x27d0) begin""")'
mutate "TEMT one clock after the stop bit, not two" $F '
s = s.replace("temt_dly <= 2\x27d2;", "temt_dly <= 2\x27d1;")'
mutate "TEMT ignores the shift register" $F '
s = s.replace("wire temt = tx_n == 5\x27d0 && tsr_empty;", "wire temt = tx_n == 5\x27d0;")'
mutate "16450: a second THR write is dropped" $F '
s = s.replace("wire tx_over   = wr_thr && !tx_clear && !fifo_en && tx_after_pop == cap;", "wire tx_over   = 1\x27b0;")'
mutate "FIFO mode: a write to a full FIFO overwrites" $F '
s = s.replace("!tx_clear && !fifo_en && tx_after_pop == cap", "!tx_clear && tx_after_pop == cap")'
mutate "FIFOs 15 deep" $F '
s = s.replace("wire [4:0] cap = fifo_en ? 5\x27d16 : 5\x27d1;", "wire [4:0] cap = fifo_en ? 5\x27d15 : 5\x27d1;")'
mutate "no transmitter interrupt delay" $F '
s = s.replace("end else if (tx_pop && tx_after_pop == 5\x27d0 && !tx_two) begin", "end else if (1\x27b0) begin")'
mutate "interrupt delay even after two bytes at once" $F '
s = s.replace("tx_after_pop == 5\x27d0 && !tx_two) begin", "tx_after_pop == 5\x27d0) begin")'
mutate "interrupt delay a whole character" $F '
s = s.replace("wire [7:0] hold_ticks = char_ticks - 8\x27d16;", "wire [7:0] hold_ticks = char_ticks;")'
mutate "break does not force SOUT" $F '
s = s.replace("assign sout   = loop_ ? 1\x27b1 : (tx_line && !lcr[6]);", "assign sout   = loop_ ? 1\x27b1 : tx_line;")'

# ---- receiver ----
mutate "receiver samples on clock 7" $F '
s = s.replace("rx_cnt <= 4\x27d9;", "rx_cnt <= 4\x27d10;")'
mutate "receiver samples on clock 9" $F '
s = s.replace("rx_cnt <= 4\x27d9;", "rx_cnt <= 4\x27d8;")'
mutate "SIN read through the tick sampler (a clock late)" $F '
s = s.replace(".level(), .now(sin_s)", ".level(sin_s), .now()")'
mutate "no false-start check" $F '
s = s.replace("""                    if (rx_line) begin
                        rst_q <= R_IDLE;    // false start""", """                    if (1\x27b0) begin
                        rst_q <= R_IDLE;    // false start""")'
mutate "receiver MSB first" $F '
s = s.replace("rx_sr[rx_bit] <= rx_line;", "rx_sr[3\x27d7 - rx_bit] <= rx_line;")'
mutate "FE never set" $F '
s = s.replace("""                                 !rx_line,
                                 pen && rx_par""", """                                 1\x27b0,
                                 pen && rx_par""")'
mutate "PE never set" $F '
s = s.replace("pen && rx_par != par_exp};", "1\x27b0};")'
mutate "break not recognised" $F '
s = s.replace("pend_e   <= {rx_sr == 8\x27d0 && !(pen && rx_par) && !rx_line,", "pend_e   <= {1\x27b0,")'
mutate "no wait for marking after a break" $F '
s = s.replace("rx_brk_wait <= 1\x27b1;", "rx_brk_wait <= 1\x27b0;")'
mutate "no resynchronisation after a framing error" $F '
s = s.replace("""                        rst_q  <= R_START;
                        rx_cnt <= 4\x27d0;""", """                        rst_q  <= R_IDLE;""")'
mutate "16450 mode: character reaches RBR 3 RCLKs late" $F '
s = s.replace("pend_dly <= fifo_en ? 2\x27d3 : 2\x27d1;", "pend_dly <= 2\x27d3;")'
mutate "FIFO mode: character reaches the FIFO 1 RCLK late" $F '
s = s.replace("pend_dly <= fifo_en ? 2\x27d3 : 2\x27d1;", "pend_dly <= 2\x27d1;")'

# ---- receive FIFO and line status ----
mutate "16450 overrun keeps the old character" $F '
s = s.replace("wire       rx_over_wr  = rx_push_req && !rx_push && !fifo_en;", "wire       rx_over_wr  = 1\x27b0;")'
mutate "FIFO overrun overwrites the top" $F '
s = s.replace("rx_push_req && !rx_push && !fifo_en;", "rx_push_req && !rx_push;")'
mutate "OE never set" $F '
s = s.replace("wire       oe_event    = rx_push_req && !rx_push;", "wire       oe_event    = 1\x27b0;")'
mutate "reading LSR does not clear OE" $F '
s = s.replace("lsr_oe  <= (rd_lsr ? 1\x27b0 : lsr_oe) | oe_event;", "lsr_oe  <= lsr_oe | oe_event;")'
mutate "reading LSR does not clear PE/FE/BI" $F '
s = s.replace("lsr_err <= (rd_lsr ? 3\x27d0 : lsr_err)", "lsr_err <= (lsr_err)")'
mutate "errors shown on arrival, not at the top of the FIFO" $F '
s = s.replace("if ((rx_push && rx_after_pop == 5\x27d0) || rx_over_wr) begin", "if (rx_push || rx_over_wr) begin")'
mutate "a pop does not bring up the next errors" $F '
s = s.replace("end else if (rx_pop && rx_after_pop != 5\x27d0) begin", "end else if (1\x27b0) begin")'
mutate "LSR7 cleared by any LSR read" $F '
s = s.replace("lsr7 <= (rd_lsr ? err_below : lsr7)", "lsr7 <= (rd_lsr ? 1\x27b0 : lsr7)")'
mutate "LSR7 never cleared by an LSR read" $F '
s = s.replace("lsr7 <= (rd_lsr ? err_below : lsr7)", "lsr7 <= (lsr7)")'
mutate "LSR7 set in 16450 mode" $F '
s = s.replace("wire [7:0] lsr = {fifo_en && lsr7,", "wire [7:0] lsr = {lsr7,")
s = s.replace("if (rx_clear || !fifo_en)\n                lsr7", "if (rx_clear)\n                lsr7")'
mutate "DR not cleared by reading the last character" $F '
s = s.replace("wire dr = rx_n != 5\x27d0;", "wire dr = rx_n != 5\x27d0 || lsr_oe;")'
mutate "timeout after 3 character times" $F '
s = s.replace("wire [9:0] to_limit = {char_ticks, 2\x27b00};", "wire [9:0] to_limit = {char_ticks, 2\x27b00} - {2\x27b00, char_ticks};")'
mutate "timeout after 5 character times" $F '
s = s.replace("wire [9:0] to_limit = {char_ticks, 2\x27b00};", "wire [9:0] to_limit = {char_ticks, 2\x27b00} + {2\x27b00, char_ticks};")'
mutate "a CPU read does not restart the timeout" $F '
s = s.replace("if (rx_push || rx_pop || rx_clear)", "if (rx_push || rx_clear)")'
mutate "trigger level 4 taken as 2" $F '
s = s.replace("(trig == 2\x27d1) ? 5\x27d4", "(trig == 2\x27d1) ? 5\x27d2")'
mutate "trigger level 8 taken as 7" $F '
s = s.replace("5\x27d8 : 5\x27d14;", "5\x27d7 : 5\x27d14;")'
mutate "trigger level 14 taken as 15" $F '
s = s.replace("5\x27d8 : 5\x27d14;", "5\x27d8 : 5\x27d15;")'
mutate "FCR1 clears without FCR0" $F '
s = s.replace("(wr_fcr && din[0] && din[1])", "(wr_fcr && din[1])")'
mutate "FCR2 does not clear the transmit FIFO" $F '
s = s.replace("(wr_fcr && din[0] && din[2])", "(1\x27b0)")'
mutate "changing FCR0 does not clear the FIFOs" $F '
s = s.replace("wire rx_clear  = fcr_chg ||", "wire rx_clear  = 1\x27b0 ||")'

# ---- interrupts ----
mutate "received data above line status" $F '
s = s.replace("""        if (i_rls)      iid = 3\x27b011;
        else if (i_rda) iid = 3\x27b010;""", """        if (i_rda)      iid = 3\x27b010;
        else if (i_rls) iid = 3\x27b011;""")'
mutate "modem status above THRE" $F '
s = s.replace("else if (i_thr) iid = 3\x27b001;", "else if (i_thr && !i_ms) iid = 3\x27b001;")'
mutate "timeout reported as received data (IIR3 missing)" $F '
s = s.replace("else if (i_cti) iid = 3\x27b110;", "else if (i_cti) iid = 3\x27b010;")'
mutate "IIR6 not set in FIFO mode" $F '
s = s.replace("wire [7:0] iir = {fifo_en, fifo_en,", "wire [7:0] iir = {fifo_en, 1\x27b0,")'
mutate "line status interrupt ignores IER2" $F '
s = s.replace("wire i_rls = ier[2] &&", "wire i_rls = 1\x27b1 &&")'
mutate "any IIR read acknowledges THRE" $F '
s = s.replace("(rd_iir && iid == 3\x27b001 && ipend)", "(rd_iir)")'
mutate "enabling ETBEI does not raise THRE" $F '
s = s.replace("(wr_ier && din[1] && !ier[1] && thre)", "1\x27b0")'
mutate "changing FCR0 does not raise THRE" $F '
s = s.replace("if ((thre && !thre_q) || fcr_chg ||", "if ((thre && !thre_q) ||")'
mutate "THR write does not acknowledge THRE" $F '
s = s.replace("else if (wr_thr || (rd_iir", "else if ((rd_iir")'
mutate "RDA interrupt in FIFO mode on any character" $F '
s = s.replace("(fifo_en ? rx_n >= trig_n : dr)", "(dr)")'

# ---- modem ----
mutate "reading MSR does not clear the deltas" $F '
s = s.replace("msr_delta <= (rd_msr ? 4\x27d0 : msr_delta) | msr_chg;", "msr_delta <= msr_delta | msr_chg;")'
mutate "TERI on the leading edge of RI" $F '
s = s.replace("msr_prev[2] && !msr_now[2],", "!msr_prev[2] && msr_now[2],")'
mutate "TERI on both edges" $F '
s = s.replace("msr_prev[2] && !msr_now[2],", "msr_prev[2] ^ msr_now[2],")'
mutate "MSR not complemented" $F '
s = s.replace(": {!dcd_s, !ri_s, !dsr_s, !cts_s};", ": {dcd_s, ri_s, dsr_s, cts_s};")'
mutate "loopback: CTS from DTR, DSR from RTS" $F '
s = s.replace("{mcr[3], mcr[2], mcr[0], mcr[1]}", "{mcr[3], mcr[2], mcr[1], mcr[0]}")'
mutate "loopback: RI and DCD crossed" $F '
s = s.replace("{mcr[3], mcr[2], mcr[0], mcr[1]}", "{mcr[2], mcr[3], mcr[0], mcr[1]}")'
mutate "loopback leaves /DTR driven" $F '
s = s.replace("assign dtr_n  = loop_ || !mcr[0];", "assign dtr_n  = !mcr[0];")'
mutate "loopback does not hold SOUT marking" $F '
s = s.replace("assign sout   = loop_ ? 1\x27b1 :", "assign sout   = loop_ ? tx_line :")'
mutate "loopback receiver still reads SIN" $F '
s = s.replace("wire rx_line = loop_ ? (tx_line && !lcr[6]) : sin_s;", "wire rx_line = sin_s;")'
mutate "/OUT1 driven by MCR3" $F '
s = s.replace("assign out1_n = loop_ || !mcr[2];", "assign out1_n = loop_ || !mcr[3];")'

# ---- registers and reset ----
mutate "MR clears DLL" $F '
s = s.replace("if (wr_dll) dll <= din;", "if (wr_dll || rst) dll <= rst ? 8\x27d0 : din;")'
mutate "MR leaves SCR" $F '
s = s.replace("            scr     <= 8\x27d0;\n", "")'
mutate "DLAB ignored for IER writes" $F '
s = s.replace("wire wr_ier = cs && wr && addr == 3\x27d1 && !dlab;", "wire wr_ier = cs && wr && addr == 3\x27d1;")'
mutate "DLAB ignored for RBR reads" $F '
s = s.replace("3\x27d0:    dout = dlab ? dll : rxm[rx_rd][7:0];", "3\x27d0:    dout = rxm[rx_rd][7:0];")'

# ---- DMA pins ----
mutate "mode 1 /TXRDY active whenever not full" $F '
s = s.replace("wire tx_dma1 = tx_n == 5\x27d0 || (tx_dma_q && tx_n != 5\x27d16);", "wire tx_dma1 = tx_n != 5\x27d16;")'
mutate "mode 1 /RXRDY drops below the trigger" $F '
s = s.replace("|| timeout || rx_dma_q);", "|| timeout);")'
mutate "mode 1 /RXRDY ignores the timeout" $F '
s = s.replace("(rx_n >= trig_n || timeout || rx_dma_q)", "(rx_n >= trig_n || rx_dma_q)")'
mutate "DMA mode 1 kept in 16450 mode" $F '
s = s.replace("wire dma1 = fifo_en && dma_sel;", "wire dma1 = dma_sel;")'
mutate "mode 0 /TXRDY inverted" $F '
s = s.replace("assign txrdy_n = dma1 ? !tx_dma1 : tx_n != 5\x27d0;", "assign txrdy_n = dma1 ? !tx_dma1 : tx_n == 5\x27d0;")'

mut_done
