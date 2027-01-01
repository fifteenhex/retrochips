#!/usr/bin/env bash
# mutants-tms9914a.sh - put TMS9914A defects back; tb_tms9914a must fail
# on each.
#
# The defects a 9914A model is likely to grow: an interrupt status read
# that does not clear, or BI/BO not cleared by the data registers; INT
# not gated by dai or by the masks; the bus status showing its own IFC;
# lon and ton not unaddressing each other; REM not set when addressed
# with REN, or rtl overriding local lockout; the controller not taking
# charge on sic, gts and tca swapped, rlc ignored; MLA, MTA or UNL
# decoded wrong, the address register's dal ignored; the DAC holdoff
# missing or dacr not releasing it; the RFD holdoff missing, or hdfa not
# holding; END not taken from EOI; feoi not putting EOI on the next
# byte; ERR not raised with no acceptor; the serial poll status without
# RQS, or SRQ not released while polled; the parallel poll response
# missing; swrst not clearing the addressed states. Each is a one-line
# edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=tms9914a
MUT_TB=tb/tb_tms9914a.cpp
MUT_SRC="tms9914a/tms9914a.sv"
MUT_INC="tms9914a"
F=tms9914a/tms9914a.sv
mut_init

# ---- the interrupt registers and INT ----
mutate "reading Int Status 0 does not clear it" $F '
s = s.replace("isr0 <= (r_isr0 ? 6\x27d0 : isr0)", "isr0 <= isr0")'
mutate "reading Int Status 1 does not clear it" $F '
s = s.replace("isr1 <= (r_isr1 ? 8\x27d0 : isr1)", "isr1 <= isr1")'
mutate "BO not cleared by writing Data Out" $F '
s = s.replace("            if (w_dor) isr0[4] <= 1\x27b0;", "")'
mutate "dai ignored" $F '
s = s.replace("assign int_pull = !dai_f && (int0 || int1);", "assign int_pull = int0 || int1;")'
mutate "Int Mask 1 ignored" $F '
s = s.replace("wire int1 = |(isr1 & imr1);", "wire int1 = |isr1;")'
mutate "the bus status shows its own IFC" $F '
s = s.replace("ifc && !sic_f, ren};", "ifc, ren};")'
mutate "RLC not raised" $F '
s = s.replace("wire ev_rlc = rem != rem_q;", "wire ev_rlc = 1\x27b0;")'
mutate "MAC not raised" $F '
s = s.replace("                                if (!lads) ev_mac <= 1\x27b1;\n", "")'
mutate "MA not raised" $F '
s = s.replace("                        ev_ma   <= ma_ev;", "                        ev_ma   <= 1\x27b0;")'
mutate "UNC not raised" $F '
s = s.replace("                        ev_unc  <= unc_cmd;", "                        ev_unc  <= 1\x27b0;")'
mutate "an unrecognised command not passed through" $F '
s = s.replace("                        if (unc_cmd) cpt <= dio;", "")'
mutate "IFC interrupt not raised" $F '
s = s.replace("ext_ifc && !ifc_q && !sic_f};", "1\x27b0};")'

# ---- addressing ----
mutate "lon does not unaddress the talker" $F '
s = s.replace("                if (a_cs && !dal) tads <= 1\x27b0;", "")'
mutate "ton does not unaddress the listener" $F '
s = s.replace("                if (a_cs && !dat) lads <= 1\x27b0;", "")'
mutate "UNL ignored" $F '
s = s.replace("                            if (unl) lads <= 1\x27b0;\n                            else if (mla)", "                            if (mla)")'
mutate "UNT ignored" $F '
s = s.replace("                            if (unt || ota) begin", "                            if (ota) begin")'
mutate "dal ignored" $F '
s = s.replace("cmd[4:0] == myaddr && !dal;", "cmd[4:0] == myaddr;")'
mutate "the address one bit short" $F '
s = s.replace("wire [4:0] myaddr = adr[4:0];", "wire [4:0] myaddr = {1\x27b0, adr[3:0]};")'
mutate "LPAS not kept" $F '
s = s.replace("                            lpas <= mla;", "                            lpas <= 1\x27b0;")'
mutate "IFC does not unaddress" $F '
s = s.replace("            if (ifcin || sic_f) begin lads <= 1\x27b0;", "            if (sic_f) begin lads <= 1\x27b0;")'
mutate "swrst leaves the addressed states" $F '
s = s.replace("            lads <= 1\x27b0; tads <= 1\x27b0; lpas <= 1\x27b0;", "            lpas <= 1\x27b0;")'

# ---- remote/local ----
mutate "REM not set when addressed with REN" $F '
s = s.replace("if (lads && !lads_q && !(rtl_f && !llo)) rem <= 1\x27b1;", "")'
mutate "rtl overrides local lockout" $F '
s = s.replace("if (aux(A_RTL) && !llo) rem <= 1\x27b0;", "if (aux(A_RTL)) rem <= 1\x27b0;")'
mutate "LLO not latched" $F '
s = s.replace("if (ah == AH_CDS && atn && c_llo) llo <= 1\x27b1;", "")'
mutate "REN false does not return to local" $F '
s = s.replace("            if (!ren) begin rem <= 1\x27b0; llo <= 1\x27b0; end\n            else begin", "            begin")'

# ---- the controller ----
mutate "sic does not take charge" $F '
s = s.replace("        else if (sic_f) cst <= C_ACS;", "")'
mutate "gts does not drop ATN" $F '
s = s.replace("        else if (cst == C_ACS && aux(A_GTS)) cst <= C_SBS;", "")'
mutate "tca does not raise ATN" $F '
s = s.replace("(aux(A_TCA) || aux(A_TCS))", "aux(A_TCS)")'
mutate "rlc ignored" $F '
s = s.replace("        else if (cst != C_IDS && aux(A_RLC)) cst <= C_IDS;", "")'
mutate "sic does not drive IFC" $F '
s = s.replace("assign ifc_out = sic_f;", "assign ifc_out = 1\x27b0;")'
mutate "sre does not drive REN" $F '
s = s.replace("assign ren_out = sre_f;", "assign ren_out = 1\x27b0;")'

# ---- the handshakes ----
mutate "no DAC holdoff" $F '
s = s.replace("                            dac_hold <= 1\x27b1;", "                            dac_hold <= 1\x27b0;")'
mutate "a DAC holdoff on a masked GET" $F '
s = s.replace("if ((get_ev && imr1[7])", "if ((get_ev)")'
mutate "dacr does not release" $F '
s = s.replace("            if (aux(A_DACR)) dac_hold <= 1\x27b0;", "")'
mutate "no RFD holdoff" $F '
s = s.replace("                        rfd_hold <= 1\x27b1;", "                        rfd_hold <= 1\x27b0;")'
mutate "hdfa does not hold" $F '
s = s.replace("if (r_dir && !hdfa && !end_hold)", "if (r_dir && !end_hold)")'
mutate "rhdf does not release" $F '
s = s.replace("            if (aux(A_RHDF)) begin rfd_hold <= 1\x27b0; end_hold <= 1\x27b0; end", "")'
mutate "END not taken from EOI" $F '
s = s.replace("                        ev_end <= eoi;", "                        ev_end <= 1\x27b0;")'
mutate "data byte not stored" $F '
s = s.replace("                        dir <= dio;", "")'
mutate "feoi ignored" $F '
s = s.replace("eoi_send <= feoi_f;", "eoi_send <= 1\x27b0;")'
mutate "feoi kept for every byte" $F '
s = s.replace("eoi_send <= feoi_f; feoi_f <= 1\x27b0;", "eoi_send <= feoi_f;")'
mutate "no ERR without an acceptor" $F '
s = s.replace("if (!nrfd && !ndac) begin sh <= SH_ERS; ev_err <= 1\x27b1; end", "if (1\x27b0) begin end")'
mutate "DAV without waiting for RFD" $F '
s = s.replace("                                else if (!nrfd) sh <= SH_TRS;", "                                else sh <= SH_TRS;")'
mutate "DAV dropped before DAC" $F '
s = s.replace("                        else if (!ndac) begin\n                            sh <= SH_WNS;", "                        else begin\n                            sh <= SH_WNS;")'
mutate "BO not raised after a byte" $F '
s = s.replace("ev_bo <= !(spms && tads); end", "ev_bo <= 1\x27b0; end")'
mutate "the acceptor does not take its own commands" $F '
s = s.replace("wire  ah_on = !swrst && (atn || lacs);", "wire  ah_on = !swrst && ((ext_atn && !cic) || lacs);")'

# ---- polls ----
mutate "serial poll status without RQS" $F '
s = s.replace("{spr[7], spr[6] || rsv2_f, spr[5:0]}", "{spr[7], rsv2_f, spr[5:0]}")'
mutate "SRQ not released while polled" $F '
s = s.replace("(spr[6] || rsv2_f) && !(spms && tads);", "(spr[6] || rsv2_f);")'
mutate "SPE ignored" $F '
s = s.replace("                        if (c_spe) spms <= 1\x27b1;", "")'
mutate "SPAS not raised" $F '
s = s.replace("            ev_spas <= 1\x27b1;", "            ev_spas <= 1\x27b0;")'
mutate "rpp does not put EOI out" $F '
s = s.replace("|| (rpp_f && cst == C_ACS);", ";")'
mutate "the poll response not in Command Pass Through" $F '
s = s.replace("3\x27d6: dout = rpp_f ? dio : cpt;", "3\x27d6: dout = cpt;")'

# ---- the host bus ----
mutate "register 4 driven" $F '
s = s.replace("rs != 3\x27d4 && rs != 3\x27d5;", "rs != 3\x27d5;")'
mutate "Address Status bits shifted" $F '
s = s.replace("{rem, llo, atn, lpas, tpas, lads, tads, ulpa}", "{llo, rem, atn, lpas, tpas, lads, tads, ulpa}")'

# ---- ACCRQ and TE ----
mutate "ACCRQ not set by BI" $F '
s = s.replace("if (ev_bi || (ev_bo && cst != C_ACS)) accrq_r <= 1\x27b1;", "if (ev_bo && cst != C_ACS) accrq_r <= 1\x27b1;")'
mutate "ACCRQ not set by BO" $F '
s = s.replace("if (ev_bi || (ev_bo && cst != C_ACS)) accrq_r <= 1\x27b1;", "if (ev_bi) accrq_r <= 1\x27b1;")'
mutate "ACCRQ set by BO in CACS" $F '
s = s.replace("(ev_bo && cst != C_ACS)", "ev_bo")'
mutate "ACCRQ not cleared by reading Data In" $F '
s = s.replace("if (r_dir || w_dor || dma_gr) accrq_r", "if (w_dor || dma_gr) accrq_r")'
mutate "ACCRQ not cleared by writing Data Out" $F '
s = s.replace("if (r_dir || w_dor || dma_gr) accrq_r", "if (r_dir || dma_gr) accrq_r")'
mutate "ACCRQ not cleared by ACCGR" $F '
s = s.replace("if (r_dir || w_dor || dma_gr) accrq_r", "if (r_dir || w_dor) accrq_r")'
mutate "ACCRQ cleared by reading Int Status 0" $F '
s = s.replace("if (r_dir || w_dor || dma_gr) accrq_r", "if (r_dir || w_dor || dma_gr || r_isr0) accrq_r")'
mutate "ACCRQ not cleared by swrst" $F '
s = s.replace("if (rst || swrst) accrq_r <= 1\x27b0;", "if (rst) accrq_r <= 1\x27b0;")'
mutate "TE not high in TACS" $F '
s = s.replace("(cst == C_ACS || tacs || (eoi", "(cst == C_ACS || (eoi")'
mutate "TE not high in CACS" $F '
s = s.replace("(cst == C_ACS || tacs || (eoi", "(tacs || (eoi")'
mutate "TE not high for the parallel poll response" $F '
s = s.replace(" || (eoi && atn && cst == C_IDS));", ");")'
mutate "TE high on ATN alone (EOI ignored)" $F '
s = s.replace("(eoi && atn && cst == C_IDS)", "(atn && cst == C_IDS)")'
mutate "TE not dropped by swrst" $F '
s = s.replace("assign te = !swrst && (", "assign te = (")'

mut_done
