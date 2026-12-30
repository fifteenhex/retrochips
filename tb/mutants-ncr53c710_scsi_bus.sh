#!/usr/bin/env bash
# mutants-ncr53c710_scsi_bus.sh - put 53C710 defects back;
# tb_ncr53c710_scsi_bus must fail on each.
#
# The list is what a model of this part is known to get wrong or what the
# data manual's small print decides: the register lanes and reset values,
# the DSP top-byte start, the transfer-control truth table (jump-if-false
# with no compare is a no-op; mask bits are ignored; both compares must
# agree), relative addressing from the NEXT instruction, carry enable,
# the table indirect sign extension and word order, the alignment rules of
# a transfer, interrupt stacking and the fatal/non-fatal split, ACK held
# after the last message in byte, ATN dropped before the last message out
# byte, the DMA FIFO flush and the residual on a phase mismatch, the
# unexpected-disconnect rule, and the SCSI delays.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# The build's precompiled headers are about 100 MB each with this
# Verilator (5.048), past mutlib's default 20 MB cap, which kills cc1plus
# and reports every mutant BROKEN. The cap is raised for this suite only;
# a run log that size would still stop it.
MUT_FSIZE=${MUT_FSIZE:-262144}
. tb/mutlib.sh

MUT_TOP=ncr53c710_scsi_bus
MUT_TB=tb/tb_ncr53c710_scsi_bus.cpp
MUT_SRC="common/rc_sync.sv ncr53c710/ncr53c710.sv scsi/scsi_target.sv ncr53c710/ncr53c710_scsi_bus.sv"
MUT_INC="common ncr53c710 scsi"
MUT_TOP_PARAMS="-GSTO_TICKS=4000"
F=ncr53c710/ncr53c710.sv
mut_init

# ---- registers ----
mutate "SCNTL0 resets to 00, not C0 (p. 4-4)" $F '
s = s.replace("scntl0 <= 8\x27hC0;", "scntl0 <= 8\x27h00;")'
mutate "DSTAT DFE not reported" $F '
s = s.replace("6\x27h0C: rreg = {dfe, 1\x27b0, dstat_v};", "6\x27h0C: rreg = {1\x27b0, 1\x27b0, dstat_v};")'
mutate "a SCRIPTS read of CTEST2 leaves SIGP set (p. 4-20)" $F '
s = s.replace("if (ps == P_RW && !cs && dcmd[5:3] != 3\x27d5 && dbc[21:16] == 6\x27h16) begin", "if (1\x27b0) begin")'
mutate "CTEST1 empty lanes read 0" $F '
s = s.replace(": {dfe ? 4\x27hF : 4\x27h0,", ": {4\x27h0,")'
mutate "SFBR writable by the CPU" $F '
s = s.replace("6\x27h08: if (w_scr) sfbr <= d;", "6\x27h08: sfbr <= d;")'
mutate "LCRC write stores the value" $F '
s = s.replace("6\x27h23: lcrc <= 8\x27h00;", "6\x27h23: lcrc <= d;")'
mutate "any DSP byte starts SCRIPTS" $F '
s = s.replace("6\x27h2C: dsp[7:0] <= d;", "6\x27h2C: begin dsp[7:0] <= d; if (!man) start = 1\x27b1; end")'
mutate "DMODE MAN ignored" $F '
s = s.replace("if (!man) start = 1\x27b1;", "start = 1\x27b1;")'
mutate "DCNTL STD ignored" $F '
s = s.replace("if (d[2]) start = 1\x27b1;  // STD", ";")'
mutate "registers on swapped lanes" $F '
s = s.replace("rlong = {rreg({la, 2\x27d3}), rreg({la, 2\x27d2}), rreg({la, 2\x27d1}), rreg({la, 2\x27d0})};", "rlong = {rreg({la, 2\x27d0}), rreg({la, 2\x27d1}), rreg({la, 2\x27d2}), rreg({la, 2\x27d3})};")'
mutate "CTEST2 read leaves SIGP" $F '
s = s.replace("6\x27h16: sigp <= 1\x27b0;", "6\x27h16: ;")'
mutate "CTEST3 read when empty: no gross error" $F '
s = s.replace("end else ev_s = ev_s | S_SGE;", "end else ;")'
mutate "software reset clears EA" $F '
s = s.replace("dcntl <= {2\x27b00, dcntl[5], 5\x27b00000};", "dcntl <= 8\x27h00;")'
mutate "DFIFO reads 8 bits" $F '
s = s.replace("6\x27h20: rreg = {1\x27b0, dfifo};", "6\x27h20: rreg = {1\x27b1, dfifo};")'
mutate "CTEST5 ADCK always adds 1" $F '
s = s.replace("dnad <= dnad + 32\x27(xfer_n(dnad[1:0], dbc));", "dnad <= dnad + 32\x27d1;")'

# ---- transfer control ----
mutate "relative jump from the jump itself, not the next instruction" $F '
s = s.replace("tgt = tc_rel ? dsp + sext24(dsps[23:0]) : dsps;", "tgt = tc_rel ? dsp - 32\x27d8 + sext24(dsps[23:0]) : dsps;")'
mutate "relative jump offset not sign extended" $F '
s = s.replace("tgt = tc_rel ? dsp + sext24(dsps[23:0]) : dsps;", "tgt = tc_rel ? dsp + {8\x27d0, dsps[23:0]} : dsps;")'
mutate "CALL saves the target, not the return address" $F '
s = s.replace("temp <= dsp;", "temp <= tgt;")'
mutate "jump-if-false with no compare jumps" $F '
s = s.replace("wire       tc_take = tc_tf ? all_t : (any_cmp && all_f);", "wire       tc_take = tc_tf ? all_t : all_f;")'
mutate "mask bits compared instead of ignored" $F '
s = s.replace("wire       cmp_dat = ((sfbr ^ dbc[7:0]) & ~dbc[15:8]) == 8\x27h00;", "wire       cmp_dat = ((sfbr ^ dbc[7:0]) & dbc[15:8]) == 8\x27h00;")'
mutate "phase compare against the live lines" $F '
s = s.replace("wire       cmp_ph  = trg ? s_atn : (ph_l == iph);", "wire       cmp_ph  = trg ? s_atn : (s_ph == iph);")'
mutate "INT does not raise SIR" $F '
s = s.replace("                ev_d = ev_d | D_SIR;\n", "")'
mutate "transfer control opcode 1xx not illegal" $F '
s = s.replace("if (iopc[2] || (tc_cy && (tc_cp || tc_cd))) begin", "if (tc_cy && (tc_cp || tc_cd)) begin")'

# ---- read/write ----
mutate "carry enable ignored: carry always added" $F '
s = s.replace("{8\x27d0, dcmd[0] && carry}", "{8\x27d0, carry}")'
mutate "ADD does not set the carry" $F '
s = s.replace("carry <= rw_sum[8];", "carry <= carry;")'
mutate "operator 00 uses the register, not the immediate" $F '
s = s.replace("2\x27d0:    rw_res = dbc[15:8];", "2\x27d0:    rw_res = rw_op0;")'
mutate "move from SFBR takes the register" $F '
s = s.replace("rw_op0 = (dcmd[5:3] == 3\x27d5) ? sfbr : rreg(dbc[21:16]);", "rw_op0 = rreg(dbc[21:16]);")'

# ---- block moves, memory moves, transfers ----
mutate "table indirect: address before count" $F '
s = s.replace("                dbc <= m_rd[23:0];\n                m_addr <= m_addr + 32\x27d4;", "                dnad <= m_rd;\n                m_addr <= m_addr + 32\x27d4;")'
mutate "table indirect offset not sign extended" $F '
s = s.replace("m_addr <= dsa + sext24(dsps[23:0]);", "m_addr <= dsa + {8\x27d0, dsps[23:0]};")'
mutate "indirect move uses the pointer address as data" $F '
s = s.replace("        P_INDF: if (m_done) begin\n            dnad <= m_rd;", "        P_INDF: if (m_done) begin\n            dnad <= m_addr;")'
mutate "zero-count block move not illegal" $F '
s = s.replace("                end else if (dbc == 24\x27d0) begin\n                    ev_d = ev_d | D_IID;\n                    ps <= P_IDLE;\n                end else\n                    ps <= P_BM_PH;\n            end\n            2\x27b01", "                end else\n                    ps <= P_BM_PH;\n            end\n            2\x27b01")'
mutate "indirect and table indirect together not illegal" $F '
s = s.replace("if ((bm_ind && bm_ti) || (bm_op == trg)) begin", "if (bm_op == trg) begin")'
mutate "memory move alignment not checked" $F '
s = s.replace("if (dcmd[5:0] != 6\x27d0 || dsps[1:0] != temp[1:0] || dbc == 24\x27d0) begin\n                    ev_d = ev_d | ((dcmd[5:0] != 6\x27d0 || dsps[1:0] != temp[1:0]) ? D_IID : 6\x27h00);\n                    ps <= (dcmd[5:0] != 6\x27d0 || dsps[1:0] != temp[1:0]) ? P_IDLE : P_END;", "if (dcmd[5:0] != 6\x27d0 || dbc == 24\x27d0) begin\n                    ev_d = ev_d | ((dcmd[5:0] != 6\x27d0) ? D_IID : 6\x27h00);\n                    ps <= (dcmd[5:0] != 6\x27d0) ? P_IDLE : P_END;")'
mutate "a longword at an odd word address" $F '
s = s.replace("            xfer_n = (n >= 24\x27d2) ? 3\x27d2 : 3\x27d1;\n        else if (n >= 24\x27d4)", "            xfer_n = (n >= 24\x27d4) ? 3\x27d4 : (n >= 24\x27d2) ? 3\x27d2 : 3\x27d1;\n        else if (n >= 24\x27d4)")'
mutate "big-endian lanes ignored for data" $F '
s = s.replace("lane_of = big ? ~ad : ad;", "lane_of = ad;")'
mutate "own registers not decoded on a master cycle" $F '
s = s.replace("wire [31:0] m_rd    = mself ? self_rd : mrdata;", "wire [31:0] m_rd    = mrdata;")'
mutate "FETCH/ during the table indirect read with FM" $F '
s = s.replace("m_fetch <= !fm;\n                    m_addr <= dsa + sext24(dsps[23:0]);", "m_fetch <= 1\x27b1;\n                    m_addr <= dsa + sext24(dsps[23:0]);")'
mutate "FC0 not driven low on a fetch with PD" $F '
s = s.replace("assign fc      = {dmode[5:4], !(pd && m_fetch)};", "assign fc      = {dmode[5:4], 1\x27b1};")'

# ---- interrupts, single step, abort, faults ----
mutate "single step gives no SSI" $F '
s = s.replace("                ev_d = ev_d | D_SSI;\n", "")'
mutate "abort only on the edge of ABRT" $F '
s = s.replace("if (abort_c && !dstat_v[4] && !dstat_p[4])", "if (abort_c && !dstat_v[4] && !dstat_p[4] && !i_abrt)")'
mutate "ABRT/ pin used without EPG" $F '
s = s.replace("wire abort_c = i_abrt || (epg && !abrt_n);", "wire abort_c = i_abrt || !abrt_n;")'
mutate "watchdog counts in 8 BCLK units" $F '
s = s.replace("if (wd_sub == 4\x27d15)", "if (wd_sub[2:0] == 3\x27d7)")'
mutate "DWT 0 does not disable the watchdog" $F '
s = s.replace("wire        wd_fire = m_req && (dwt != 8\x27d0) && (wd_cnt == 8\x27d0);", "wire        wd_fire = m_req && (wd_cnt == 8\x27d0);")'
mutate "bus fault reported as watchdog" $F '
s = s.replace("ev_d = ev_d | (merr ? D_BF : D_WTD);", "ev_d = ev_d | D_WTD;")'
mutate "no interrupt stacking" $F '
s = s.replace("        if (sip || dip) begin\n            // a bit", "        if (1\x27b0) begin\n            // a bit")'
mutate "stacked interrupts never fall through" $F '
s = s.replace("if (!sip_n && !dip_n && (sp != 8\x27h00 || dp != 6\x27h00)) begin", "if (1\x27b0) begin")'
mutate "a masked non-fatal interrupt sets SIP" $F '
s = s.replace("wire [7:0] sip_mask = 8\x27hAF | (sien & 8\x27h50);", "wire [7:0] sip_mask = 8\x27hFF;")'
mutate "IRQ/ not latched: masking releases it" $F '
s = s.replace("(irq_l && !(rd_sstat0 || rd_dstat));", "1\x27b0;")'
mutate "SCSI RST level sensitive" $F '
s = s.replace("if (s_rst && !rst_q) begin", "if (s_rst) begin")'

# ---- the SCSI core ----
mutate "arbitration delay too short" $F '
s = s.replace("localparam int unsigned T_ARB     = 60;", "localparam int unsigned T_ARB     = 20;")'
mutate "no bus clear + settle before the IDs" $F '
s = s.replace("localparam int unsigned T_CLRSET  = 30;", "localparam int unsigned T_CLRSET  = 3;")'
mutate "no data set-up before ACK" $F '
s = s.replace("localparam int unsigned T_SETUP   = 2;", "localparam int unsigned T_SETUP   = 0;")'
mutate "EXC ignored" $F '
s = s.replace("x_dly <= 8\x27(T_SETUP) + (scntl1[7] ? 8\x27d1 : 8\x27d0);", "x_dly <= 8\x27(T_SETUP);")'
mutate "selection waits on its own BSY" $F '
s = s.replace("                if (!s_bsy)\n                    q_bsy_gone <= 1\x27b1;", "                q_bsy_gone <= 1\x27b1;")'
mutate "ATN asserted with SEL, not with the release of BSY" $F '
s = s.replace("                    woa <= 1\x27b1;\n                            q_sel <= 1\x27b1;", "                    woa <= 1\x27b1;\n                            q_sel <= 1\x27b1;\n                            if (q_atn) socl[3] <= 1\x27b1;")'
mutate "a higher ID does not win arbitration" $F '
s = s.replace("if ((s_db & ~(top_id(scid) | (top_id(scid) - 8\x27d1))) != 8\x27h00) begin", "if (1\x27b0) begin")'
mutate "SEL from another device does not end arbitration" $F '
s = s.replace("                if (s_sel) begin\n                    q_bsy <= 1\x27b0; q_den <= 1\x27b0;", "                if (1\x27b0) begin\n                    q_bsy <= 1\x27b0; q_den <= 1\x27b0;")'
mutate "selection time-out leaves ATN" $F '
s = s.replace("                        q_sel <= 1\x27b0; q_den <= 1\x27b0;\n                        socl[3] <= 1\x27b0;", "                        q_sel <= 1\x27b0; q_den <= 1\x27b0;")'
mutate "Notime ignored for selection" $F '
s = s.replace("end else if (cclk && !notime) begin", "end else if (cclk) begin")'
mutate "BTD ignored" $F '
s = s.replace("con && !btd && !notime &&", "con && !notime &&")'
mutate "phase latched while REQ is high, not on its edge" $F '
s = s.replace("        if (s_req && !req_q) begin\n            ph_l <= s_ph;", "        if (s_req) ph_l <= s_ph;\n        if (s_req && !req_q) begin")'
mutate "ATN kept over the last message out byte" $F '
s = s.replace("                if (x_ph == PH_MOUT && x_rem == 24\x27d1)\n                    socl[3] <= 1\x27b0;", "")'
mutate "ACK released after the last message in byte" $F '
s = s.replace("            if (x_ph == PH_MIN && x_rem == 24\x27d1)\n                socl[6] <= 1\x27b1;", "")'
mutate "ACK held after the last byte of every input phase" $F '
s = s.replace("            if (x_ph == PH_MIN && x_rem == 24\x27d1)\n                socl[6] <= 1\x27b1;", "            if (x_rem == 24\x27d1)\n                socl[6] <= 1\x27b1;")'
mutate "SFBR takes every byte, not the first" $F '
s = s.replace("if (x_first) sfbr <= s_db;", "sfbr <= s_db;")'
mutate "receive FIFO not emptied on a phase mismatch" $F '
s = s.replace("(x_halt ? 1\x27b1 : (fcnt >= 7\x27(xfer_n(dnad[1:0], dbc))))", "(x_halt ? 1\x27b0 : (fcnt >= 7\x27(xfer_n(dnad[1:0], dbc))))")'
mutate "DFIFO not loaded from DBC at the start of a move" $F '
s = s.replace("dfifo <= dbc[6:0];", "dfifo <= 7\x27d0;")'
mutate "no prefetch: memory read only into an empty FIFO" $F '
s = s.replace("froom >= 7\x27(bm_n_rd)) begin", "fcnt == 7\x27d0 && !olf) begin")'
mutate "COMMAND COMPLETE not a legal disconnect" $F '
s = s.replace("disc_ok <= (s_db == 8\x27h00) || (s_db == 8\x27h04);", "disc_ok <= (s_db == 8\x27h04);")'
mutate "every disconnect legal" $F '
s = s.replace("if (llm || !disc_ok)", "if (llm)")'
mutate "parity checked even" $F '
s = s.replace("if (epc && !(^{s_db, s_dbp})) begin", "if (epc && (^{s_db, s_dbp})) begin")'
mutate "AAP ignored" $F '
s = s.replace("if (aap) socl[3] <= 1\x27b1;", ";")'
mutate "DHP inverted" $F '
s = s.replace("if (dhp) x_par <= 1\x27b1;", "if (!dhp) x_par <= 1\x27b1;")'
mutate "AESP ignored" $F '
s = s.replace("wire       o_par = ~^o_db ^ aesp;", "wire       o_par = ~^o_db;")'
mutate "ESR ignored" $F '
s = s.replace("if (esr && !s_bsy && s_sel", "if (!s_bsy && s_sel")'
mutate "reselection IDs not kept in LCRC" $F '
s = s.replace("lcrc <= s_db;\n", "")'
mutate "COM ignored: SFBR always gets the IDs" $F '
s = s.replace("if (!com) sfbr <= s_db;", "sfbr <= s_db;")'
mutate "COM ignored: no switch to target role" $F '
s = s.replace("if (!com) scntl0[0] <= 1\x27b1;   // auto-switch to target", ";")'
mutate "SIGP does not end WAIT RESELECT" $F '
s = s.replace("|| (trg ? resel_ev : seld_ev) || sigp) begin", "|| (trg ? resel_ev : seld_ev)) begin")'
mutate "ADB drives the data bus whatever I/O says" $F '
s = s.replace("wire adb_drive = adb && (trg ? socl[0] : !s_io);", "wire adb_drive = adb;")'

# ---- the diagnostic FIFOs and the loopback read-back ----
mutate "SFWR ignored: SODL takes the write" $F '
s = s.replace("6\x27h06: if (ctest4[3]) begin", "6\x27h06: if (1\x27b0) begin")'
mutate "SSTAT2 FF does not count the SCSI FIFO" $F '
s = s.replace("6\x27h0F: rreg = {sfcnt, sdp_l, ph_l};", "6\x27h0F: rreg = {4\x27b0000, sdp_l, ph_l};")'
mutate "SCSI FIFO holds seven" $F '
s = s.replace("if (sfcnt != 4\x27d8) begin", "if (sfcnt != 4\x27d7) begin")'
mutate "CTEST3 does not unload" $F '
s = s.replace("sfcnt <= sfcnt - 4\x27d1;", "sfcnt <= sfcnt;")'
mutate "CTEST3 returns zero" $F '
s = s.replace("6\x27h17: rreg = sfcnt != 4\x27d0 ? sfifo[0][7:0] : 8\x27h00;", "6\x27h17: rreg = 8\x27h00;")'
mutate "SCSI FIFO parity: even for odd" $F '
s = s.replace("{aesp ? ^d : ~^d, d}", "{aesp ? ~^d : ^d, d}")'
mutate "CTEST2 SFP not latched" $F '
s = s.replace("sfp_l <= sfifo[0][8];", "sfp_l <= 1\x27b0;")'
mutate "a repeated SGE is stacked again" $F '
s = s.replace("sp = sp | (ev_s & ~sv);", "sp = sp | ev_s;")'
mutate "CTEST6 ignores the lane select" $F '
s = s.replace("wire        lane_mode = ctest4[2];", "wire        lane_mode = 1\x27b0;")'
mutate "every lane is lane 0" $F '
s = s.replace("wire [1:0]  lane_sel  = ctest4[1:0];", "wire [1:0]  lane_sel  = 2\x27d0;")'
mutate "a lane holds 15" $F '
s = s.replace("if (lcnt[lane_sel] != 5\x27d16) begin", "if (lcnt[lane_sel] != 5\x27d15) begin")'
mutate "a lane byte takes no parity from CTEST7 DFP" $F '
s = s.replace("{ctest7[3], d};", "{1\x27b0, d};")'
mutate "reading a lane does not latch DFP" $F '
s = s.replace("dfp_l <= lanef[lane_sel][0][8];", "dfp_l <= dfp_l;")'
mutate "CTEST1 in lane mode: FFL not per lane" $F '
s = s.replace("lcnt[3] == 5\x27d16, lcnt[2] == 5\x27d16, lcnt[1] == 5\x27d16, lcnt[0] == 5\x27d16}", "4\x27b0000}")'
mutate "DSTAT DFE ignores the lanes" $F '
s = s.replace("wire        dfe   = lane_mode ? lane_dfe : (fcnt == 7\x27d0);", "wire        dfe   = (fcnt == 7\x27d0);")'
mutate "SBDL does not read SODL in loopback" $F '
s = s.replace("6\x27h0A: rreg = slbe ? (s_db | sodl) : s_db;", "6\x27h0A: rreg = s_db;")'
mutate "SBDL reads SODL without SLBE" $F '
s = s.replace("6\x27h0A: rreg = slbe ? (s_db | sodl) : s_db;", "6\x27h0A: rreg = s_db | sodl;")'

mut_done
