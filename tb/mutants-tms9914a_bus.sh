#!/usr/bin/env bash
# mutants-tms9914a_bus.sh - pin-level defects; tb_tms9914a_bus must fail.
#
# The read or write strobe of the wrong sense or taken at its start instead
# of its end, CE or DBIN or WE ignored, the DMA cycle reading the wrong
# register, a WE pulse in a DMA read taken as a write, the data lines
# reversed (D0 is the MSB), driven on registers 4 and 5 or after the
# strobe ends, RESET active high, phi not the part clock, ACCRQ of the
# wrong sense or not passed, the transceiver controls inverted, and every
# GPIB pin direction swapped. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=tms9914a_bus
MUT_TB=tb/tb_tms9914a_bus.cpp
MUT_SRC="common/rc_sync.sv tms9914a/tms9914a.sv tms9914a/tms9914a_bus.sv"
MUT_INC="common tms9914a"
F=tms9914a/tms9914a_bus.sv
mut_init

# ---- the host cycle ----
mutate "read: CE ignored" $F '
s = s.replace("return (!ce_n_ && dbin_ && accgr_n_) ||", "return (dbin_ && accgr_n_) ||")'
mutate "read: DBIN ignored" $F '
s = s.replace("return (!ce_n_ && dbin_ && accgr_n_) ||", "return (!ce_n_ && accgr_n_) ||")'
mutate "read: CE of the wrong sense" $F '
s = s.replace("return (!ce_n_ && dbin_ && accgr_n_) ||", "return (ce_n_ && dbin_ && accgr_n_) ||")'
mutate "write: CE ignored" $F '
s = s.replace("return (!ce_n_ && !we_n_ && !dbin_ && accgr_n_) ||", "return (!we_n_ && !dbin_ && accgr_n_) ||")'
mutate "write: WE ignored" $F '
s = s.replace("return (!ce_n_ && !we_n_ && !dbin_ && accgr_n_) ||", "return (!ce_n_ && !dbin_ && accgr_n_) ||")'
mutate "write: WE of the wrong sense" $F '
s = s.replace("return (!ce_n_ && !we_n_ && !dbin_ && accgr_n_) ||", "return (!ce_n_ && we_n_ && !dbin_ && accgr_n_) ||")'
mutate "read taken when the strobe starts" $F '
s = s.replace("wire rd_fall = rd_prev && !rd_now;", "wire rd_fall = !rd_prev && rd_now;")'
mutate "write taken when the strobe starts" $F '
s = s.replace("wire wr_fall = wr_prev && !wr_now;", "wire wr_fall = !wr_prev && wr_now;")'
mutate "write data taken after the strobe (current sample)" $F '
s = s.replace("wire [7:0] wdata = {cp[2], cp[3], cp[4], cp[5], cp[6], cp[7], cp[8], cp[9]};", "wire [7:0] wdata = {c2[2], c2[3], c2[4], c2[5], c2[6], c2[7], c2[8], c2[9]};")'
mutate "address taken after the strobe" $F '
s = s.replace(".rs(strobe ? rs_prev : rs_now),", ".rs(rs_now),")'
mutate "write data not reversed (D0 taken as the LSB)" $F '
s = s.replace("wire [7:0] wdata = {cp[2], cp[3], cp[4], cp[5], cp[6], cp[7], cp[8], cp[9]};", "wire [7:0] wdata = {cp[9], cp[8], cp[7], cp[6], cp[5], cp[4], cp[3], cp[2]};")'
mutate "read data not reversed" $F '
s = s.replace("assign d_out[n] = core_dout[7 - n];", "assign d_out[n] = core_dout[n];")'
mutate "data driven when CE alone is low" $F '
s = s.replace("assign d_oe    = rd_now && rd_live &&", "assign d_oe    = !c2[16] && rd_live &&")'
mutate "data driven on registers 4 and 5" $F '
s = s.replace(" && rs_now != 3\x27d4 && rs_now != 3\x27d5;", ";")'
mutate "data driven on a write" $F '
s = s.replace("assign d_oe    = rd_now && rd_live &&", "assign d_oe    = (rd_now || wr_now) && rd_live &&")'
mutate "data lines stay driven after the strobe ends (raw pins ignored)" $F '
s = s.replace("assign d_oe    = rd_now && rd_live &&", "assign d_oe    = rd_now &&")'

# ---- DMA ----
mutate "DMA read: DBIN sense not inverted" $F '
s = s.replace("|| (!accgr_n_ && !dbin_);", "|| (!accgr_n_ && dbin_);")'
mutate "DMA ignored: ACCGR does not select Data In/Out" $F '
s = s.replace("return accgr_n_ ? rs_ : 3\x27d7;", "return rs_;")'
mutate "DMA write: WE ignored" $F '
s = s.replace("|| (!accgr_n_ && dbin_ && !we_n_);", "|| (!accgr_n_ && dbin_);")'
mutate "DMA read: a WE pulse writes" $F '
s = s.replace("|| (!accgr_n_ && dbin_ && !we_n_);", "|| (!accgr_n_ && dbin_ && !we_n_) || (!accgr_n_ && !we_n_);")'
mutate "CE still enables the cycle with ACCGR low" $F '
s = s.replace("return (!ce_n_ && dbin_ && accgr_n_) ||", "return (!ce_n_ && dbin_) ||")'
mutate "ACCGR not passed to the core" $F '
s = s.replace(".dma_gr(!c2[10])", ".dma_gr(1\x27b0)")'
mutate "ACCGR of the wrong sense to the core" $F '
s = s.replace(".dma_gr(!c2[10])", ".dma_gr(c2[10])")'
mutate "ACCRQ pin not inverted" $F '
s = s.replace("assign accrq_n = !accrq;", "assign accrq_n = accrq;")'

# ---- RESET and phi ----
mutate "RESET active high" $F '
s = s.replace("wire rst  = !c2[1];", "wire rst  = c2[1];")'
mutate "RESET ignored" $F '
s = s.replace("wire rst  = !c2[1];", "wire rst  = 1\x27b0;")'
mutate "phi falling edge is the tick" $F '
s = s.replace("wire tick = c2[0] && !cp[0];", "wire tick = !c2[0] && cp[0];")'
mutate "tick every core clock (phi ignored)" $F '
s = s.replace("wire tick = c2[0] && !cp[0];", "wire tick = 1\x27b1;")'

# ---- the transceiver controls and the GPIB pins ----
mutate "CONT not inverted" $F '
s = s.replace("assign cont_n = !cic;", "assign cont_n = cic;")'
mutate "TE not passed" $F '
s = s.replace("assign te     = te_w;", "assign te     = 1\x27b0;")'
mutate "DIO enable not TE" $F '
s = s.replace("assign dio_oe  = te_w;", "assign dio_oe  = !te_w;")'
mutate "DIO not inverted (true is low)" $F '
s = s.replace("assign dio_o   = ~dio_out;", "assign dio_o   = dio_out;")'
mutate "DAV enable not TE" $F '
s = s.replace("assign dav_oe  = te_w;", "assign dav_oe  = !te_w;")'
mutate "DAV not inverted" $F '
s = s.replace("assign dav_o   = !dav_out;", "assign dav_o   = dav_out;")'
mutate "NDAC enable not !TE" $F '
s = s.replace("assign ndac_oe = !te_w;", "assign ndac_oe = te_w;")'
mutate "NRFD enable not !TE" $F '
s = s.replace("assign nrfd_oe = !te_w;", "assign nrfd_oe = te_w;")'
mutate "NDAC not inverted" $F '
s = s.replace("assign ndac_o  = !ndac_out;", "assign ndac_o  = ndac_out;")'
mutate "NRFD not inverted" $F '
s = s.replace("assign nrfd_o  = !nrfd_out;", "assign nrfd_o  = nrfd_out;")'
mutate "ATN enable not CONT" $F '
s = s.replace("assign atn_oe  = cic;", "assign atn_oe  = !cic;")'
mutate "ATN not inverted" $F '
s = s.replace("assign atn_o   = !atn_out;", "assign atn_o   = atn_out;")'
mutate "EOI enable follows TE even with ATN true" $F '
s = s.replace("assign eoi_oe  = atn_line ? cic : te_w;", "assign eoi_oe  = te_w;")'
mutate "EOI enable follows CONT even with ATN false" $F '
s = s.replace("assign eoi_oe  = atn_line ? cic : te_w;", "assign eoi_oe  = cic;")'
mutate "SRQ enable not !CONT" $F '
s = s.replace("assign srq_oe  = !cic;", "assign srq_oe  = cic;")'
mutate "REN not passed" $F '
s = s.replace("assign ren_pull = ren_out;", "assign ren_pull = 1\x27b0;")'
mutate "IFC not passed" $F '
s = s.replace("assign ifc_pull = ifc_out;", "assign ifc_pull = 1\x27b0;")'

# ---- the lines read back ----
mutate "IFC pin not read" $F '
s = s.replace("wire ext_ifc  = !g2[0] && !ifc_out;", "wire ext_ifc  = 1\x27b0;")'
mutate "REN pin not read" $F '
s = s.replace("wire ext_ren  = !g2[1] && !ren_out;", "wire ext_ren  = 1\x27b0;")'
mutate "SRQ pin not read" $F '
s = s.replace("wire ext_srq  = !g2[2] && !srq_out;", "wire ext_srq  = 1\x27b0;")'
mutate "EOI pin not read" $F '
s = s.replace("wire ext_eoi  = !g2[3] && !eoi_out;", "wire ext_eoi  = 1\x27b0;")'
mutate "ATN pin not read" $F '
s = s.replace("wire ext_atn  = !g2[4] && !atn_out;", "wire ext_atn  = 1\x27b0;")'
mutate "NRFD pin not read" $F '
s = s.replace("wire ext_nrfd = !g2[5] && !nrfd_out;", "wire ext_nrfd = 1\x27b0;")'
mutate "NDAC pin not read" $F '
s = s.replace("wire ext_ndac = !g2[6] && !ndac_out;", "wire ext_ndac = 1\x27b0;")'
mutate "DAV pin not read" $F '
s = s.replace("wire ext_dav  = !g2[7] && !dav_out;", "wire ext_dav  = 1\x27b0;")'
mutate "DIO pins not read" $F '
s = s.replace("wire [7:0] ext_dio = ~g2[15:8] & ~dio_out;", "wire [7:0] ext_dio = 8\x27h00;")'
mutate "DIO pins read true-high" $F '
s = s.replace("wire [7:0] ext_dio = ~g2[15:8] & ~dio_out;", "wire [7:0] ext_dio = g2[15:8] & ~dio_out;")'
mutate "TR not passed" $F '
s = s.replace(".int_pull, .tr,", ".int_pull, .tr(),")'
mutate "INT not passed" $F '
s = s.replace(".int_pull, .tr,", ".int_pull(), .tr,")'

mut_done
