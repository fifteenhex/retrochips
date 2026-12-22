#!/usr/bin/env bash
# mutants-ncr5380.sh - put NCR 5380 defects back; tb_ncr5380 must fail on each.
#
# The defects a 5380 model is known to grow: parity even instead of odd,
# the phase bits in the wrong order, the selection and bus free filters
# missing or too short, a selection interrupt on the level instead of its
# arrival, arbitration lost to our own SEL, the loss-of-BSY clean-up
# incomplete, RST not held, port 7 clearing too little, the interrupt
# enables ignored, END OF DMA from a bare EOP, the REQ/ACK handshake of
# each DMA direction released early or late (the initiator-send ACK that
# waits for the next /DACK above all), DRQ not dropped under /DACK, READY
# outside block mode, the data bus driven in the wrong phase, and the
# target/initiator gating of the bus signals.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ncr5380
MUT_TB=tb/tb_ncr5380.cpp
MUT_SRC="common/rc_sync.sv ncr5380/ncr5380.sv"
MUT_INC="common ncr5380"
F=ncr5380/ncr5380.sv
mut_init

# ---- parity and phase ----
mutate "received parity checked even" $F '
s = s.replace("wire par_ok = ^{s_db, s_dbp};", "wire par_ok = ~^{s_db, s_dbp};")'
mutate "DBP generated even" $F '
s = s.replace("dbp_pull = drv && db_drive && ~^odr;", "dbp_pull = drv && db_drive && ^odr;")'
mutate "phase match compares MSG and I/O swapped" $F '
s = s.replace("({s_msg, s_cd, s_io} == tcr[2:0])", "({s_io, s_cd, s_msg} == tcr[2:0])")'
mutate "parity checked with checking disabled" $F '
s = s.replace("if (mr_parchk && !rst_cond) begin", "if (!rst_cond) begin")'
mutate "parity interrupt without its enable" $F '
s = s.replace("(par_hit && mr_parint && mr_parchk)", "(par_hit && mr_parchk)")'
mutate "Current SCSI Data read not parity checked" $F '
s = s.replace("if (r_csd && !par_ok) par_hit = 1\x27b1;", "")'
mutate "selection not parity checked" $F '
s = s.replace("if (sel_fire && !par_ok) par_hit = 1\x27b1;", "")'
mutate "initiator DMA receive not parity checked" $F '
s = s.replace("!(NCR53C80 && stop) && !par_ok) par_hit = 1\x27b1;", "1\x27b0) par_hit = 1\x27b1;")'
mutate "target DMA receive not parity checked" $F '
s = s.replace("dma_req && s_ack && !par_ok) par_hit", "dma_req && s_ack && 1\x27b0) par_hit")'

# ---- selection ----
mutate "selection without the settle filter" $F '
s = s.replace("(sel_cnt == C_SETTLE - CW\x27(1))", "(sel_cnt == CW\x27(4))")'
mutate "selection interrupt repeats while selected" $F '
s = s.replace("(sel_cnt == C_SETTLE - CW\x27(1))", "(sel_cnt >= C_SETTLE - CW\x27(1))")'
mutate "selection with BSY true" $F '
s = s.replace("wire sel_cond = s_sel && !s_bsy &&", "wire sel_cond = s_sel &&")'
mutate "selection ignores the Select Enable mask" $F '
s = s.replace("((s_db & ser) != 8\x27h00)", "(s_db != 8\x27h00)")'

# ---- arbitration ----
mutate "bus free filter too short" $F '
s = s.replace("wire bus_free = (free_cnt == C_FREE);", "wire bus_free = (free_cnt >= CW\x27(4));")'
mutate "bus free ignores SEL" $F '
s = s.replace("if (rst || s_bsy || s_sel)", "if (rst || s_bsy)")'
mutate "our own SEL loses arbitration" $F '
s = s.replace("if (aip && s_sel && !icr_sel)", "if (aip && s_sel)")'
mutate "a lost arbitration keeps driving" $F '
s = s.replace("wire arb_drive = aip && !la;", "wire arb_drive = aip;")'
mutate "AIP survives ARBITRATE off" $F '
s = s.replace("aip <= 1\x27b0;\n                la <= 1\x27b0;", "la <= 1\x27b0;")'
mutate "ICR read: AIP and LA swapped" $F '
s = s.replace("dout = {icr_rst, aip, la,", "dout = {icr_rst, la, aip,")'

# ---- loss of BSY ----
mutate "loss of BSY without the settle filter" $F '
s = s.replace("(bsy_cnt == C_SETTLE)", "(bsy_cnt >= CW\x27(4))")'
mutate "loss of BSY without MONITOR BUSY" $F '
s = s.replace("wire bsy_gone = mr_monbsy &&", "wire bsy_gone =")'
mutate "loss of BSY leaves ATN and the data bus" $F '
s = s.replace("icr_sel <= 1\x27b0; icr_atn <= 1\x27b0; icr_dbus <= 1\x27b0;\n                mr[1]", "icr_sel <= 1\x27b0;\n                mr[1]")'
mutate "loss of BSY leaves DMA MODE" $F '
s = s.replace("mr[1] <= 1\x27b0;\n", "")'
mutate "DMA MODE taken without BSY" $F '
s = s.replace("mr <= {din[7:2], din[1] && s_bsy, din[0]};", "mr <= din;")'

# ---- reset and the interrupt latch ----
mutate "bus RST does not interrupt (only ASSERT RST)" $F '
s = s.replace("wire rst_rise = rst_cond && !rst_q && !rst;", "wire rst_rise = icr_rst && !rst_q && !rst;")'
mutate "reset on the RST edge only, not held" $F '
s = s.replace("if (rst || rst_cond) begin\n            odr", "if (rst || rst_rise) begin\n            odr")'
mutate "ASSERT RST cleared by its own reset" $F '
s = s.replace("if (rst)\n                icr_rst <= 1\x27b0;", "if (1\x27b1)\n                icr_rst <= 1\x27b0;")'
mutate "interrupt latch cleared by RST" $F '
s = s.replace("        if (rst)\n            irq_r <= 1\x27b0;", "        if (rst || rst_cond)\n            irq_r <= 1\x27b0;")'
mutate "port 7 does not clear IRQ" $F '
s = s.replace("else if (r_rpi)\n            irq_r <= 1\x27b0;", "")'
mutate "port 7 does not clear PARITY ERROR" $F '
s = s.replace("else if (r_rpi)\n                par_err <= 1\x27b0;", "")'
mutate "port 7 does not clear BUSY ERROR" $F '
s = s.replace("else if (r_rpi)\n                busy_err <= 1\x27b0;", "")'
mutate "port 7 clears END OF DMA" $F '
s = s.replace("else if (r_rpi)\n                busy_err <= 1\x27b0;", "else if (r_rpi)\n                busy_err <= 1\x27b0;\n            if (r_rpi) end_dma <= 1\x27b0;")'
mutate "TEST MODE leaves the drivers on" $F '
s = s.replace("wire drv       = !icr_test;", "wire drv       = 1\x27b1;")'

# ---- EOP and phase mismatch ----
mutate "EOP interrupt without its enable" $F '
s = s.replace("(eop_hit && mr_eopint)", "eop_hit")'
mutate "EOP interrupt only with a DMA cycle" $F '
s = s.replace("(eop_rise || (strobe && eop))", "(strobe && eop)")'
mutate "END OF DMA from EOP without a DMA cycle" $F '
s = s.replace("wire strobe = dma_rd || dma_wr;", "wire strobe = dma_rd || dma_wr || eop;")'
mutate "DMA MODE off keeps END OF DMA" $F '
s = s.replace("        end_dma <= 1\x27b0;\n    endtask", "    endtask")'
mutate "phase mismatch interrupt without DMA MODE" $F '
s = s.replace("wire  pm_hit   = mr_dma && req_rise", "wire  pm_hit   = req_rise")'
mutate "phase mismatch interrupt on the REQ level" $F '
s = s.replace("wire  pm_hit   = mr_dma && req_rise", "wire  pm_hit   = mr_dma && s_req")'

# ---- the DMA port ----
mutate "DRQ not dropped under /DACK" $F '
s = s.replace("assign drq      = drq_r && !dack;", "assign drq      = drq_r;")'
mutate "READY outside block mode" $F '
s = s.replace("assign ready    = mr_block && drq_r;", "assign ready    = drq_r;")'
mutate "DMA MODE off keeps DRQ" $F '
s = s.replace("dst <= D_IDLE;\n        drq_r <= 1\x27b0;", "dst <= D_IDLE;")'
mutate "a start register works without DMA MODE" $F '
s = s.replace("if (mr_dma && !(w_mr && !(din[1] && s_bsy))) begin", "if (!(w_mr && !(din[1] && s_bsy))) begin")'
mutate "normal mode: the byte ends with /IOR, not /DACK" $F '
s = s.replace("wire byte_end = taken && (mr_block || !dack);", "wire byte_end = taken;")'
mutate "block mode: the byte waits for /DACK to go" $F '
s = s.replace("wire byte_end = taken && (mr_block || !dack);", "wire byte_end = taken && !dack;")'
mutate "a DMA write does not load the ODR" $F '
s = s.replace("if (dma_wr)\n                odr <= dma_din;", "")'
mutate "receive: ACK/REQ released before the DMA cycle" $F '
s = s.replace("D_HOLD: if (byte_end) begin", "D_HOLD: if (1\x27b1) begin")'
mutate "initiator receive: ACK released with REQ still true" $F '
s = s.replace("if (!s_req) begin\n                                dma_ack <= 1\x27b0;", "if (1\x27b1) begin\n                                dma_ack <= 1\x27b0;")'
mutate "initiator receive: DRQ after EOP" $F '
s = s.replace("drq_r <= !stop;\n                            taken <= 1\x27b0;\n                            dst <= D_HOLD;\n                        end else", "drq_r <= 1\x27b1;\n                            taken <= 1\x27b0;\n                            dst <= D_HOLD;\n                        end else")'
mutate "initiator send: ACK released as REQ goes" $F '
s = s.replace("D_WREQOFF: if (!s_req) begin", "D_WREQOFF: if (!s_req) begin\n                        dma_ack <= 1\x27b0;")'
mutate "initiator send: the next byte does not release ACK" $F '
s = s.replace("D_WDACK: if (byte_end) begin\n                        dma_ack <= 1\x27b0;", "D_WDACK: if (byte_end) begin")'
mutate "initiator send: DRQ while REQ is true" $F '
s = s.replace("end else\n                            dst <= D_WREQOFF;", "end else begin\n                            drq_r <= 1\x27b1; dst <= D_WREQOFF; end")'
mutate "initiator: REQ answered in the wrong phase" $F '
s = s.replace("D_WREQ: if (s_req && phase_match &&", "D_WREQ: if (s_req &&")'
mutate "initiator drives DB with I/O true" $F '
s = s.replace("(!s_io && phase_match)", "(phase_match)")'
mutate "initiator drives DB in the wrong phase" $F '
s = s.replace("(!s_io && phase_match)", "(!s_io)")'
mutate "target send: REQ without the data set-up" $F '
s = s.replace("if (dcnt + CW\x27(1) >= C_DESKEW) begin", "if (1\x27b1) begin")'
mutate "target send: REQ with ACK still true" $F '
s = s.replace("D_SETUP: if (!s_ack && tick) begin", "D_SETUP: if (tick) begin")'
mutate "target send: no DRQ on ACK" $F '
s = s.replace("drq_r <= !stop;\n                            taken <= 1\x27b0;\n                            dst <= stop", "drq_r <= 1\x27b0;\n                            taken <= 1\x27b0;\n                            dst <= stop")'
mutate "target receive: REQ with ACK still true" $F '
s = s.replace("if (!s_ack && !stop)\n                            dma_req <= 1\x27b1;", "if (!stop)\n                            dma_req <= 1\x27b1;")'
mutate "target receive: REQ after EOP" $F '
s = s.replace("if (!s_ack && !stop)\n                            dma_req <= 1\x27b1;", "if (!s_ack)\n                            dma_req <= 1\x27b1;")'

# ---- register map and bus gating ----
mutate "BSR: ATN and ACK swapped" $F '
s = s.replace("busy_err, s_atn, s_ack};", "busy_err, s_ack, s_atn};")'
mutate "bus status: BSY and REQ swapped" $F '
s = s.replace("dout = {s_rst, s_bsy, s_req,", "dout = {s_rst, s_req, s_bsy,")'
mutate "ATN driven in target mode" $F '
s = s.replace("assign atn_pull = drv && icr_atn && !mr_target;", "assign atn_pull = drv && icr_atn;")'
mutate "ACK driven in target mode" $F '
s = s.replace("(icr_ack || dma_ack) && !mr_target;", "(icr_ack || dma_ack);")'
mutate "target lines driven in initiator mode" $F '
s = s.replace("assign req_pull = drv && mr_target &&", "assign req_pull = drv &&")'

mut_done
