#!/usr/bin/env bash
# mutants-wd1772.sh - defects a WD1772 model is known to grow; tb_wd1772
# must fail on every one.
#
# The status layouts, the INTRQ and DRQ resets and Force Interrupt's
# conditions; spin-up and motor off counted wrongly or the h flag read the
# 179x way; stepping rates, pulse and direction timing, Restore's 255, the
# TR00 and U rules; verify and the ID search timeouts, the comparisons,
# the CRC; the data mark window, record type and lost data; the write gap
# counts, data marks, zeros, CRC and trailer; precompensation; the MFM
# and FM encodings and sync patterns; the separator; Write Track's codes.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd1772
MUT_TB=tb/tb_wd1772.cpp
MUT_SRC="common/rc_sync.sv wd1772/wd1772.sv"
MUT_INC="wd1772 common"
F=wd1772/wd1772.sv
mut_init

r() { mutate "$1" $F "s = s.replace($2, $3, 1)"; }

# ---- status and the host side ----
r "Type I status: TR00 and index crossed" '"at_t0, index, busy}"' '"index, at_t0, busy}"'
r "Type II status: S1 not DRQ" '"s_lost, drq, busy}"' '"s_lost, 1\x27b0, busy}"'
r "Type II status: S5 not the record type" '"{mo, s_wp, s_rec, s_rnf"' '"{mo, s_wp, 1\x27b0, s_rnf"'
r "status read does not clear INTRQ" '"if (rd_end && addr == 2\x27d0 && !sticky) intrq <= 1\x27b0;"' '""'
r "any register read clears INTRQ" '"if (rd_end && addr == 2\x27d0 && !sticky) intrq"' '"if (rd_end && !sticky) intrq"'
r "DR read does not clear DRQ" '"if (rd_end && addr == 2\x27d3) drq <= 1\x27b0;"' '""'
r "command write does not clear INTRQ" '"if (wr_begin && addr == 2\x27d0 && !sticky) intrq <= 1\x27b0;"' '""'
r "INTRQ cleared at the end of a command write" '"if (wr_begin && addr == 2\x27d0 && !sticky) intrq"' '"if (wr_end && addr == 2\x27d0 && !sticky) intrq"'
r "DRQ cleared at the end of a data write" '"if (wr_begin && addr == 2\x27d3) drq"' '"if (wr_end && addr == 2\x27d3) drq"'
r "status read ignores the D8 latch" '"addr == 2\x27d0 && !sticky) intrq <= 1\x27b0;   // p. 47\n            if (rd_end"' '"addr == 2\x27d0) intrq <= 1\x27b0;   // p. 47\n            if (rd_end"'
r "D0 does not end a busy command" '"                if (busy) begin\n                    busy <= 1\x27b0;"' '"                if (busy) begin\n                    busy <= 1\x27b1;"'
r "D8 does not interrupt" '"if (din[3]) intrq <= 1\x27b1;"' '""'
r "D4 not armed" '"idx_int <= din[2];"' '"idx_int <= 1\x27b0;"'
r "idle Force Interrupt keeps the Type II view" '"                    t1view <= 1\x27b1;\n                    s_rnf <= 1\x27b0; s_crc <= 1\x27b0;"' '"                    s_rnf <= 1\x27b0; s_crc <= 1\x27b0;"'
r "a busy D0 clears the CRC bit" '"                    st <= S_IDLE;\n                    step <= 1\x27b0;\n                    wnstop <= 1\x27b1;"' '"                    st <= S_IDLE;\n                    step <= 1\x27b0; s_crc <= 1\x27b0;\n                    wnstop <= 1\x27b1;"'
# ---- motor ----
r "motor off after ten revolutions (the 1984 sheet)" '"if (idle_idx == 4\x27d8)"' '"if (idle_idx == 4\x27d9)"'
r "spin-up of five revolutions" '"if (icnt == 4\x27d5) begin\n                    s_spun"' '"if (icnt == 4\x27d4) begin\n                    s_spun"'
r "h read the 179x way (h = 1 spins up)" '"if (!din[3] && !mo) begin"' '"if (din[3] && !mo) begin"'
r "spin-up even with the motor on" '"if (!din[3] && !mo) begin"' '"if (!din[3]) begin"'
r "S5 not set by the spin-up" '"                    s_spun <= 1\x27b1;\n                    icnt"' '"                    icnt"'
# ---- stepping ----
r "rate 00 = 2 ms (the 1984 sheet)" '": ((cmd[1:0] == 2\x27d0) ? 18\x27d48000"' '": ((cmd[1:0] == 2\x27d0) ? 18\x27d16000"'
r "rate 01 = 3 ms (the 1984 sheet)" '": ((cmd[1:0] == 2\x27d0) ? 18\x27d48000 : (cmd[1:0] == 2\x27d1) ? 18\x27d96000"' '": ((cmd[1:0] == 2\x27d0) ? 18\x27d48000 : (cmd[1:0] == 2\x27d1) ? 18\x27d24000"'
r "rate 10 = 5 ms (the 1984 sheet)" '": (cmd[1:0] == 2\x27d2) ? 18\x27d16000 : 18\x27d24000)"' '": (cmd[1:0] == 2\x27d2) ? 18\x27d40000 : 18\x27d24000)"'
r "rate 11 = 6 ms (the 1984 sheet)" '": (cmd[1:0] == 2\x27d2) ? 18\x27d16000 : 18\x27d24000)"' '": (cmd[1:0] == 2\x27d2) ? 18\x27d16000 : 18\x27d48000)"'
r "rates of the WD1770" '"parameter bit WD1770 = 1\x27b0"' '"parameter bit WD1770 = 1\x27b1"'
r "settling 30 ms (the WD1770 value)" '"SETTLE = WD1770 ? 18\x27d240000 : 18\x27d120000;"' '"SETTLE = WD1770 ? 18\x27d240000 : 18\x27d240000;"'
r "settling 12 ms" '"SETTLE = WD1770 ? 18\x27d240000 : 18\x27d120000;"' '"SETTLE = WD1770 ? 18\x27d240000 : 18\x27d96000;"'
r "TR loaded while busy" '"if (wr_end && addr == 2\x27d1 && !busy) tr <= din;"' '"if (wr_end && addr == 2\x27d1) tr <= din;"'
r "SR loaded while busy" '"if (wr_end && addr == 2\x27d2 && !busy) sr <= din;"' '"if (wr_end && addr == 2\x27d2) sr <= din;"'
r "write: INTRQ 22 us after the CRC" '"tmr <= mfm ? 18\x27d13 : 18\x27d29;"' '"tmr <= mfm ? 18\x27d0 : 18\x27d29;"'
r "write: INTRQ 26 us after the CRC" '"tmr <= mfm ? 18\x27d13 : 18\x27d29;"' '"tmr <= mfm ? 18\x27d29 : 18\x27d29;"'
r "STEP pulse 31 CLKs" '"rate - (mfm ? 18\x27d32 : 18\x27d64)"' '"rate - (mfm ? 18\x27d31 : 18\x27d64)"'
r "FM STEP pulse as MFM" '"rate - (mfm ? 18\x27d32 : 18\x27d64)"' '"rate - (mfm ? 18\x27d32 : 18\x27d32)"'
r "no direction set-up" '"tmr <= first_step ? (mfm ? 18\x27d192 : 18\x27d384) : 18\x27d0;"' '"tmr <= 18\x27d0;"'
r "FM direction set-up as MFM" '"(mfm ? 18\x27d192 : 18\x27d384)"' '"(mfm ? 18\x27d192 : 18\x27d192)"'
r "restore from 254" '"tr <= 8\x27hFF; dr <= 8\x27h00;"' '"tr <= 8\x27hFE; dr <= 8\x27h00;"'
r "seek to TR instead of DR" '"                            dsr <= dr;               // seek"' '"                            dsr <= tr;               // seek"'
r "seek direction inverted" '"dirc <= (dsr > tr);"' '"dirc <= (dsr < tr);"'
r "TR00 does not end stepping out" '"if (at_t0 && !dirc) begin"' '"if (1\x27b0) begin"'
r "TR00 ends stepping in too" '"if (at_t0 && !dirc) begin"' '"if (at_t0) begin"'
r "U flag ignored" '"                        if (cmd[4])\n                            tr <="' '"                        if (1\x27b1)\n                            tr <="'
r "Step reverses the direction" '"(cmd[6] ? !cmd[5] : dirc) ? tr"' '"(cmd[6] ? !cmd[5] : !dirc) ? tr"'
r "step-in/out direction swapped" '"if (cmd[6]) dirc <= !cmd[5];"' '"if (cmd[6]) dirc <= cmd[5];"'
# ---- verify and the ID search ----
r "no settling before verify" '"                if (tr == dsr) begin\n                    st <= S_VERIFY;\n                    tmr <= SETTLE;"' '"                if (tr == dsr) begin\n                    st <= S_VERIFY;\n                    tmr <= 18\x27d0;"'
r "V flag ignored" '"if (!cmd[2]) finish();"' '"if (1\x27b0) finish();"'
r "verify gives up after five index holes" '"(ctype == 3\x27d1) ? 4\x27d5 : 4\x27d4)) begin\n                        s_rnf <= 1\x27b1;\n                        finish();\n                    end\n                end\n                if (m_id)"' '"(ctype == 3\x27d1) ? 4\x27d4 : 4\x27d4)) begin\n                        s_rnf <= 1\x27b1;\n                        finish();\n                    end\n                end\n                if (m_id)"'
r "Type II gives up after four index holes" '"(ctype == 3\x27d1) ? 4\x27d5 : 4\x27d4)) begin\n                        s_rnf <= 1\x27b1;\n                        finish();\n                    end\n                end\n                if (m_id)"' '"(ctype == 3\x27d1) ? 4\x27d5 : 4\x27d3)) begin\n                        s_rnf <= 1\x27b1;\n                        finish();\n                    end\n                end\n                if (m_id)"'
r "verify accepts a bad ID CRC" '"                                if (rb_crc0) begin\n                                    s_crc <= 1\x27b0;"' '"                                if (1\x27b1) begin\n                                    s_crc <= 1\x27b0;"'
r "verify ignores the track" '"                        end else if (ctype == 3\x27d1) begin\n                            if (id_tr == tr) begin"' '"                        end else if (ctype == 3\x27d1) begin\n                            if (1\x27b1) begin"'
r "sector not compared" '"end else if (id_tr == tr && id_sec == sr) begin"' '"end else if (id_tr == tr) begin"'
r "track not compared (Type II)" '"end else if (id_tr == tr && id_sec == sr) begin"' '"end else if (id_sec == sr) begin"'
r "bad ID CRC not flagged (Type II)" '"                            if (!rb_crc0)\n                                s_crc <= 1\x27b1;"' '"                            if (!rb_crc0)\n                                s_crc <= 1\x27b0;"'
r "CRC bit not reset by a good ID" '"                                s_crc <= 1\x27b0;\n                                if (cmd[5]) begin"' '"                                if (cmd[5]) begin"'
r "ID mark accepted without the A1s" '"(mfm ? (rb_after_a1 && !rb_am && rb == 8\x27hFE)"' '"(mfm ? (!rb_am && rb == 8\x27hFE)"'
# ---- read ----
r "data mark window of 3 bytes" '"tmr <= mfm ? 18\x27d43 * byte_t"' '"tmr <= mfm ? 18\x27d3 * byte_t"'
r "record type inverted" '"s_rec <= !rb[1];"' '"s_rec <= rb[1];"'
r "lost data not flagged (read)" '"                if (fcnt < seclen) begin\n                    if (drq) s_lost <= 1\x27b1;"' '"                if (fcnt < seclen) begin\n                    if (1\x27b0) s_lost <= 1\x27b1;"'
r "sector length 256 << n" '"wire [10:0] seclen = 11\x27d128 << id_len;"' '"wire [10:0] seclen = 11\x27d256 << id_len;"'
r "data CRC not checked" '"                    if (!rb_crc0) begin\n                        s_crc <= 1\x27b1;\n                        finish();\n                    end else if (cmd[4]) begin"' '"                    if (1\x27b0) begin\n                        s_crc <= 1\x27b1;\n                        finish();\n                    end else if (cmd[4]) begin"'
r "multiple read: SR not advanced" '"                    end else if (cmd[4]) begin\n                        sr <= sr + 8\x27d1;"' '"                    end else if (cmd[4]) begin\n                        sr <= sr;"'
r "multiple write: SR not advanced" '"                else if (cmd[4]) begin\n                    sr <= sr + 8\x27d1;"' '"                else if (cmd[4]) begin\n                    sr <= sr;"'
r "E flag ignored" '"                if (!cmd[2]) st <= S_WPCHK;"' '"                if (1\x27b1) st <= S_WPCHK;"'
r "read address: SR not loaded" '"                            sr <= id_tr;"' '""'
r "read track does not wait for the index" '"S_RT_IDX: if (idx) st <= S_RT;"' '"S_RT_IDX: st <= S_RT;"'
# ---- write ----
r "write protect ignored" '"if (is_write && wprot) begin"' '"if (1\x27b0) begin"'
r "write: first DRQ not checked" '"                            if (drq) begin\n                                s_lost <= 1\x27b1;\n                                finish();\n                            end else\n                                tmr <= 18\x27d1 * byte_t;"' '"                            if (1\x27b0) begin\n                                s_lost <= 1\x27b1;\n                                finish();\n                            end else\n                                tmr <= 18\x27d1 * byte_t;"'
r "write: 10 bytes before WG in MFM" '"if (mfm) tmr <= 18\x27d11 * byte_t;"' '"if (mfm) tmr <= 18\x27d10 * byte_t;"'
r "write: 11 zeros in MFM" '"if (fcnt < (mfm ? 11\x27d12 : 11\x27d6)) begin"' '"if (fcnt < (mfm ? 11\x27d11 : 11\x27d6)) begin"'
r "write: two A1s" '"end else if (mfm && fcnt < 11\x27d15) begin"' '"end else if (mfm && fcnt < 11\x27d14) begin"'
r "write: a0 ignored" '"wnext <= cmd[0] ? 8\x27hF8 : 8\x27hFB;"' '"wnext <= 8\x27hFB;"'
r "write: FM mark without clock C7" '"wnkind <= mfm ? K_DATA : K_C7;"' '"wnkind <= K_DATA;"'
r "write: a late byte repeats DR" '"                            s_lost <= 1\x27b1;\n                            wnext <= 8\x27h00;\n                        end else\n                            wnext <= dr;"' '"                            s_lost <= 1\x27b1;\n                            wnext <= dr;\n                        end else\n                            wnext <= dr;"'
r "write: CRC bytes swapped" '"2\x27d0: wnkind <= K_CRC1;"' '"2\x27d0: wnkind <= K_CRC2;"'
r "write: trailer 4E" '"2\x27d2: begin wnext <= 8\x27hFF;"' '"2\x27d2: begin wnext <= 8\x27h4E;"'
r "write CRC preset at every A1" '"(w_a1 ? crc_byte(wcrc, 8\x27hA1) : crc_byte(16\x27hFFFF, 8\x27hA1))"' '"crc_byte(16\x27hFFFF, 8\x27hA1)"'
r "WG two half cells early" '"w_rise <= 2\x27d3; w_drain"' '"w_rise <= 2\x27d1; w_drain"'
r "WG held a half cell long" '"w_drain <= 3\x27d4;"' '"w_drain <= 3\x27d7;"'
# ---- precompensation and pulses ----
r "precomp early and late swapped" '"wire [5:0] wd_start = early ? 6\x27d3 : late ? 6\x27d5 : 6\x27d4;"' '"wire [5:0] wd_start = early ? 6\x27d5 : late ? 6\x27d3 : 6\x27d4;"'
r "precomp enable inverted" '"w_pre <= !cmd[1];          // P = 0 enables (p. 48)"' '"w_pre <= cmd[1];          // P = 0 enables (p. 48)"'
r "precomp in FM too" '"wire early = w_pre && mfm &&"' '"wire early = w_pre &&"'
r "precomp: data pulse rule reversed" '": ( pipe[5] && !pipe[1]));"' '": (!pipe[5] && pipe[1]));"'
r "precomp: clock pulse never shifted" '"(c_is_clk ? (!pipe[6] && !pipe[4] && !pipe[2] &&  pipe[0])"' '"(c_is_clk ? 1\x27b0"'
r "WD pulse 7 CLKs nominal" '"wire [5:0] wd_stop  = mfm ? 6\x27d10 : 6\x27d15;"' '"wire [5:0] wd_stop  = mfm ? 6\x27d11 : 6\x27d15;"'
r "FM WD pulse as MFM" '"wire [5:0] wd_stop  = mfm ? 6\x27d10 : 6\x27d15;"' '"wire [5:0] wd_stop  = mfm ? 6\x27d10 : 6\x27d10;"'
# ---- encoding, marks, separator ----
r "MFM clock between every 0" '"r[2 * i + 1] = !q && !d[i];"' '"r[2 * i + 1] = !d[i];"'
r "written A1 with its clock (44A9)" '"wire [15:0] wenc = (wnkind == K_A1) ? 16\x27h4489"' '"wire [15:0] wenc = (wnkind == K_A1) ? 16\x27h44A9"'
r "written C2 with its clock (52A4)" '": (wnkind == K_C2) ? 16\x27h5224"' '": (wnkind == K_C2) ? 16\x27h52A4"'
r "reader A1 sync on 44A9" '"(rnew == 16\x27h4489)"' '"(rnew == 16\x27h44A9)"'
r "reader CRC preset at every A1" '"(r_mark && r_sync_a1 && !r_a1) ?"' '"(r_mark && r_sync_a1) ?"'
r "FM mark detector wants clock FF" '"((rnc == 8\x27hC7) && ((rnd[7:2]"' '"((rnc == 8\x27hFF) && ((rnd[7:2]"'
r "FM CRC not preset at a mark" '": (r_mark && r_fm_mark)          ? crc_byte(16\x27hFFFF, rnd)"' '": 1\x27b0 ? crc_byte(16\x27hFFFF, rnd)"'
r "resync inside a field" '"wire r_mark = am_en && (r_sync_a1"' '"wire r_mark = (r_sync_a1"'
r "separator does not follow the pulses" '"wc <= 6\x27(({1\x27b0, wc} + {2\x27b0, hc[5:1]}) >> 1) + 6\x27d1;"' '"wc <= wc + 6\x27d1;"'
r "DDEN polarity inverted" '"wire mfm   = !dden_lv;"' '"wire mfm   = dden_lv;"'
r "FM half cell 24 CLKs" '"wire [5:0] hc = mfm ? 6\x27d16 : 6\x27d32;"' '"wire [5:0] hc = mfm ? 6\x27d16 : 6\x27d24;"'
# ---- Write Track ----
r "write track: F5 written as data" '"8\x27hF5: wt_kind = K_A1;"' '"8\x27hF5: wt_kind = K_DATA;"'
r "write track: F6 written as data" '"8\x27hF6: wt_kind = K_C2;"' '"8\x27hF6: wt_kind = K_DATA;"'
r "write track: F7 written as data (MFM)" '"                8\x27hF6: wt_kind = K_C2;\n                8\x27hF7: wt_kind = K_CRC1;"' '"                8\x27hF6: wt_kind = K_C2;\n                8\x27hF7: wt_kind = K_DATA;"'
r "write track: FM FB without clock C7" '"8\x27hF8, 8\x27hF9, 8\x27hFA, 8\x27hFB, 8\x27hFE: wt_kind = K_C7;"' '"8\x27hF8, 8\x27hF9, 8\x27hFA, 8\x27hFE: wt_kind = K_C7;"'
r "write track: one CRC byte" '"                    end else if (pend_crc2) begin\n                        wnkind <= K_CRC2;"' '"                    end else if (1\x27b0) begin\n                        wnkind <= K_CRC2;"'
r "write track: a late byte repeats DR" '"                        s_lost <= 1\x27b1;\n                        wnext <= 8\x27h00; wnkind <= K_DATA;"' '"                        s_lost <= 1\x27b1;\n                        wnext <= dr; wnkind <= K_DATA;"'
r "write track: first DRQ not checked" '"                else if (drq) begin\n                    s_lost <= 1\x27b1;\n                    finish();\n                end else\n                    st <= S_WT_IDX;"' '"                else if (1\x27b0) begin\n                    s_lost <= 1\x27b1;\n                    finish();\n                end else\n                    st <= S_WT_IDX;"'
r "write track runs past the index" '"if (wt_idx || idx) begin"' '"if (1\x27b0) begin"'

mut_done
