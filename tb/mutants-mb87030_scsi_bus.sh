#!/usr/bin/env bash
# mutants-mb87030_scsi_bus.sh - put MB87030 defects back; tb_mb87030_scsi_bus
# (the SPC and the SCSI target on one bus, a disk behind the target) must
# fail on each.
#
# The defects are the ones the HP 340 boot ROM or NetBSD would trip over:
# BDID read back as the number, PCTL
# keeping every bit, no bus free interrupt, a time-out with no supervisory
# time, the wrong TsL, no termination by INTS bit 2, our own BSY taken for
# the target's, the transfer ending on the phase before the count, ACK
# let go on the last MESSAGE IN byte, the buffer's order, TEMP not showing
# the bus, ATN not raised, no disconnect interrupt, our own RST taken as a
# reset condition, the reset condition masked, /RST losing BDID.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mb87030_scsi_bus
MUT_TB=tb/tb_mb87030_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv mb87030/mb87030.sv scsi/scsi_target.sv mb87030/mb87030_scsi_bus.sv"
MUT_INC="common mb87030 scsi"
F=mb87030/mb87030.sv
mut_init

mutate "BDID reads back as the number" $F '
s = s.replace("R_BDID: dout = 8\x27d1 << bdid;", "R_BDID: dout = {5\x27d0, bdid};")'
mutate "PCTL keeps every bit" $F '
s = s.replace("R_PCTL: pctl <= din & 8\x27h87;", "R_PCTL: pctl <= din;")'
mutate "no bus free interrupt" $F '
s = s.replace("            if (pctl[7] && !disabled && !conn && bus_free && !bf_q)\n                ints[5] <= 1\x27b1;", "")'
mutate "bus free interrupt as a level" $F '
s = s.replace("bus_free && !bf_q)", "bus_free)")'
mutate "a time-out with N = 0" $F '
s = s.replace("end else if (clk_en && !n_zero) begin", "end else if (clk_en) begin")'
mutate "TsL without the factor of two" $F '
s = s.replace("+ 24\x27d15) << 1) begin", "+ 24\x27d15)) begin")'
mutate "INTS bit 2 does not end a selection" $F '
s = s.replace("end else if (wr && a == R_INTS && din[2]) begin\n                        q <= Q_IDLE; release_bus();", "end else if (1\x27b0) begin\n                        q <= Q_IDLE; release_bus();")'
mutate "own BSY taken for the target" $F '
s = s.replace("if (s_bsy && dly >= 5\x27d4) begin", "if (s_bsy) begin")'
mutate "TC not cleared by the time-out" $F '
s = s.replace("ints[2] <= 1\x27b1; tc <= \x27\x270; q <= Q_SELTO;".replace(chr(39)*2, chr(39)), "ints[2] <= 1\x27b1; q <= Q_SELTO;")'
mutate "phase checked before the count" $F '
s = s.replace("                Q_XREQ: if (tc == 24\x27d0) begin\n                    q <= Q_XEND;\n                end else if (s_req) begin", "                Q_XREQ: if (s_req && tc != 24\x27d0) begin")'
mutate "no service required on a phase mismatch" $F '
s = s.replace("ints[3] <= 1\x27b1;\n                        q <=", "q <=")'
mutate "ACK let go on the last MESSAGE IN byte" $F '
s = s.replace("if (in_ph && s_msg && s_cd && tc == 24\x27d1) begin", "if (1\x27b0) begin")'
mutate "TC not counted" $F '
s = s.replace("                    tc <= tc - 24\x27d1;\n", "")'
mutate "buffer written at the head" $F '
s = s.replace("if (f_push) fifo[f_pop ? 3\x27(fcnt - 4\x27d1) : fcnt[2:0]] <= f_in;", "if (f_push) fifo[0] <= f_in;")'
mutate "TEMP does not show the bus" $F '
s = s.replace("R_TEMP: dout = (conn && s_io) ? tin : temp;", "R_TEMP: dout = temp;")'
mutate "TEMP shows the live bus, not the byte offered" $F '
s = s.replace("R_TEMP: dout = (conn && s_io) ? tin : temp;", "R_TEMP: dout = (conn && s_io) ? s_db : temp;")'
mutate "a program input transfer ends before the buffer is read" $F '
s = s.replace("Q_XEND: if (!pctl[0] || f_empty) begin", "Q_XEND: if (!pctl[0] || f_empty || prog) begin")'
mutate "Set ATN does nothing" $F '
s = s.replace("3\x27d3: o_atn <= 1\x27b1;", "3\x27d3: ;")'
mutate "no disconnect interrupt" $F '
s = s.replace("conn <= 1\x27b0; ints[5] <= 1\x27b1;", "conn <= 1\x27b0;")'
mutate "own RST is a reset condition" $F '
s = s.replace("if (s_rst && !o_rst && rst_q == 4\x27d0 && !disabled) begin", "if (s_rst && !disabled) begin")'
mutate "the reset condition is masked" $F '
s = s.replace("assign intr = (sctl[0] && ints != 8\x27d0) || ints[0];", "assign intr = sctl[0] && ints != 8\x27d0;")'
mutate "/RST loses BDID" $F '
s = s.replace("if (rst) bdid <= 3\x27d0;", "bdid <= 3\x27d0;")'
mutate "DMA reads the wrong end of the buffer" $F '
s = s.replace("assign dack_dout = fifo[0];", "assign dack_dout = fifo[1];")'
mutate "DMA out takes the wrong byte" $F '
s = s.replace("begin f_push = 1\x27b1; f_in = dack_din; end", "begin f_push = 1\x27b1; f_in = din; end")'
mutate "DMA out pushes when not wanted" $F '
s = s.replace("wire   d_give    = dack && dreq && !x_in;", "wire   d_give    = dack && !x_in;")'
mutate "DMA out request without room" $F '
s = s.replace("assign dreq      = xfer && !prog && (x_in ? !f_empty : !f_full);", "assign dreq      = xfer && !prog && (x_in ? !f_empty : 1\x27b1);")'
mutate "no drain after service required" $F '
s = s.replace("q <= (pctl[0] && !prog && !f_empty) ? Q_XDRAIN : Q_IDLE;", "q <= Q_IDLE;")'
mutate "the drain stops after one byte" $F '
s = s.replace("Q_XDRAIN: if (f_empty) q <= Q_IDLE;", "Q_XDRAIN: q <= Q_IDLE;")'
mutate "the drain is not a transfer" $F '
s = s.replace("|| q == Q_XEND || q == Q_XDRAIN;", "|| q == Q_XEND;")'
mutate "output transfers drain too" $F '
s = s.replace("q <= (pctl[0] && !prog && !f_empty) ? Q_XDRAIN : Q_IDLE;", "q <= (!prog && !f_empty) ? Q_XDRAIN : Q_IDLE;")'
mutate "the DMA direction follows the live bus phase" $F '
s = s.replace("wire   x_in      = x_dir;", "wire   x_in      = in_ph;")'
mutate "the direction is not latched at the command" $F '
s = s.replace("x_dir <= pctl[0]; q <= Q_XREQ;", "q <= Q_XREQ;")'
mutate "SCMD reads back the whole command" $F '
s = s.replace("R_SCMD: dout = {5\x27d0, scmd[2:0]};", "R_SCMD: dout = scmd;")'
mutate "TWAIT not waited" $F '
s = s.replace("if (cnt >= {16\x27d0, tc[7:0]} + 24\x27d6) begin", "if (1\x27b1) begin")'

mut_done
