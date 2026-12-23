#!/usr/bin/env bash
# mutants-i8259a.sh - put 8259A defects back; tb_i8259a must fail on each.
#
# The defects an interrupt-controller model is known to grow: the
# priority order backwards or not rotated, an in-service level that does
# not block its own level or the ones below, the mask not gating, special
# mask and special fully nested mode ignored or applied too widely, the
# edge-sense latch not cleared by ICW1 or by the acknowledge (the QEMU
# DN3500 trap) or cleared while the line is low, level mode treated as
# edge, no freeze during the INTA sequence or the poll, the default IR7
# set in service or given another level, the vector bytes, the pulse
# counts and the AEOI instant of each protocol, the non-specific EOI
# picking the wrong IS bit, every OCW2 code, OCW3's enables, the poll
# word and its one-shot, the ICW sequence's SNGL/IC4 rules and what ICW1
# resets, and the cascade: CAS on non-slave levels, CAS released early,
# a master answering for its slave, a slave answering any ID, the
# master/slave choice and the SP/EN buffer enable.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=i8259a_tb_top
MUT_TB=tb/tb_i8259a.cpp
MUT_SRC="common/rc_sync.sv i8259a/i8259a.sv $PWD/tb/i8259a_tb_top.sv"
MUT_INC="common i8259a"
F=i8259a/i8259a.sv
mut_init

# ---- the resolver ----
mutate "priority runs backwards (lowest+1 is the LOWEST)" $F '
s = s.replace("lvl_at = low + 3\x27d1 + k;", "lvl_at = low - k;")'
mutate "rotation ignored: IR0 always highest" $F '
s = s.replace("l = lvl_at(lowest, 3\x27(k));", "l = 3\x27(k);")'
mutate "the mask does not gate a request" $F '
s = s.replace("wire [7:0] req = irr & ~imr;", "wire [7:0] req = irr;")'
mutate "in-service bits block nothing" $F '
s = s.replace("wire [7:0] blk = smm ? (isr & ~imr) : isr;", "wire [7:0] blk = 8\x27h00;")'
mutate "an in-service level does not block its own level" $F '
s = s.replace("if (req[l] && (!blk[l] || sfn[l])) begin", "if (req[l]) begin")'
mutate "an in-service level does not block lower levels" $F '
s = s.replace("end else if (blk[l]) begin\n                    stop = 1\x27b1;", "end else if (1\x27b0) begin\n                    stop = 1\x27b1;")'
mutate "special mask mode ignored by the resolver" $F '
s = s.replace("wire [7:0] blk = smm ? (isr & ~imr) : isr;", "wire [7:0] blk = isr;")'
mutate "special mask mode: in service bits ignored entirely" $F '
s = s.replace("wire [7:0] blk = smm ? (isr & ~imr) : isr;", "wire [7:0] blk = smm ? 8\x27h00 : isr;")'
mutate "special fully nested mode ignored" $F '
s = s.replace("wire [7:0] sfn = (sfnm && casc && master) ? icw3 : 8\x27h00;", "wire [7:0] sfn = 8\x27h00;")'
mutate "SFNM re-enters every level, not just slave inputs" $F '
s = s.replace("wire [7:0] sfn = (sfnm && casc && master) ? icw3 : 8\x27h00;", "wire [7:0] sfn = sfnm ? 8\x27hFF : 8\x27h00;")'
mutate "INT is any IRR bit" $F '
s = s.replace("assign intr = res_v;", "assign intr = |irr;")'

# ---- the priority cell ----
mutate "ICW1 does not clear the edge-sense latches (the DN3500 trap)" $F '
s = s.replace("edge_l & ~(w_icw1 ? 8\x27hFF : ack_m)", "edge_l & ~ack_m")'
mutate "the acknowledge does not clear the edge-sense latch" $F '
s = s.replace("edge_l & ~(w_icw1 ? 8\x27hFF : ack_m)", "edge_l & ~(w_icw1 ? 8\x27hFF : 8\x27h00)")'
mutate "clear wins over IR low (ICW1 disarms a low line)" $F '
s = s.replace("wire [7:0] edge_n  = ~ir_s | (edge_l & ~(w_icw1 ? 8\x27hFF : ack_m));", "wire [7:0] edge_n  = (~ir_s | edge_l) & ~(w_icw1 ? 8\x27hFF : ack_m);")'
mutate "level mode treated as edge" $F '
s = s.replace("(ir_s & (ltim_n ? 8\x27hFF : edge_n))", "(ir_s & edge_n)")'
mutate "edge mode treated as level" $F '
s = s.replace("(ir_s & (ltim_n ? 8\x27hFF : edge_n))", "ir_s")'
mutate "the request latch is a sticky flag, not transparent" $F '
s = s.replace("(ir_s & (ltim_n ? 8\x27hFF : edge_n))", "((irr | ir_s) & (ltim_n ? 8\x27hFF : edge_n))")'
mutate "LTIM taken from D2" $F '
s = s.replace("ltim <= din[3];", "ltim <= din[2];")'
mutate "no freeze: the IRR follows IR during the sequence" $F '
s = s.replace("wire       hold    = frozen || p1;", "wire       hold    = 1\x27b0;")'
mutate "the freeze does not start until after the first pulse" $F '
s = s.replace("wire       hold    = frozen || p1;", "wire       hold    = frozen;")' \
    $F 's = s.replace("if (p1) begin\n                    frozen <= 1\x27b1;", "if (p1) begin\n                    frozen <= 1\x27b0;")'
mutate "the acknowledged IRR bit is not reset during the freeze" $F '
s = s.replace("irr    <= hold ? (irr & ~ack_m) :", "irr    <= hold ? irr :")'

# ---- the INTA sequence ----
mutate "default level 0 instead of IR7" $F '
s = s.replace("wire [2:0] lvl_now  = res_v ? res_l : 3\x27d7;", "wire [2:0] lvl_now  = res_v ? res_l : 3\x27d0;")'
mutate "a default IR7 sets ISR bit 7" $F '
s = s.replace("wire [7:0] set_isr  = (ack_now && res_v) ? (8\x27h01 << res_l) : 8\x27h00;", "wire [7:0] set_isr  = ack_now ? (8\x27h01 << lvl_now) : 8\x27h00;")'
mutate "8086 vector ORs ICW2 bits 2..0 in" $F '
s = s.replace("if (upm)      vec = {icw2[7:3], vec_lvl};", "if (upm)      vec = icw2 | {5\x27d0, vec_lvl};")'
mutate "8086 first pulse drives the bus" $F '
s = s.replace("vec_oe = !upm && !slave;", "vec_oe = !slave;")'
mutate "CALL opcode wrong (0xCC)" $F '
s = s.replace("vec    = 8\x27hCD;", "vec    = 8\x27hCC;")'
mutate "ADI sense reversed" $F '
s = s.replace("else if (adi) vec = {a75, vec_lvl, 2\x27b00};", "else if (!adi) vec = {a75, vec_lvl, 2\x27b00};")'
mutate "interval 8 keeps A5" $F '
s = s.replace("else          vec = {a75[2:1], vec_lvl, 3\x27b000};", "else          vec = {a75[2:1], vec_lvl, a75[0], 2\x27b00};")'
mutate "third byte is the low address again" $F '
s = s.replace("vec    = icw2;\n                vec_oe = !upm && drv_hi;", "vec    = {a75, vec_lvl, 2\x27b00};\n                vec_oe = !upm && drv_hi;")'
mutate "MCS-80 sequence is two pulses" $F '
s = s.replace("wire       last_n   = upm ? (seq == 2\x27d1) : (seq == 2\x27d2);", "wire       last_n   = seq == 2\x27d1;")'
mutate "8086 sequence is three pulses" $F '
s = s.replace("wire       last_n   = upm ? (seq == 2\x27d1) : (seq == 2\x27d2);", "wire       last_n   = seq == 2\x27d2;")'
mutate "uPM taken from ICW4 bit 1" $F '
s = s.replace("{sfnm, bufm, ms, aeoi, upm} <= din[4:0];", "{sfnm, bufm, ms, upm, aeoi} <= din[4:0];")'
mutate "AEOI ignored" $F '
s = s.replace("wire       aeoi_now = inta && last_n && aeoi", "wire       aeoi_now = inta && last_n && 1\x27b0")'
mutate "AEOI on the first pulse" $F '
s = s.replace("wire       aeoi_now = inta && last_n && aeoi", "wire       aeoi_now = p1 && aeoi")'
mutate "rotate in AEOI ignored" $F '
s = s.replace("if (raeoi) lowest <= ns_top[2:0];", "if (1\x27b0) lowest <= ns_top[2:0];")'
mutate "rotate in AEOI set and clear swapped" $F '
s = s.replace("3\x27b100: raeoi <= 1\x27b1;", "3\x27b100: raeoi <= 1\x27b0;").replace("3\x27b000: raeoi <= 1\x27b0;", "3\x27b000: raeoi <= 1\x27b1;")'

# ---- end of interrupt ----
mutate "non-specific EOI resets the LOWEST priority IS bit" $F '
s = s.replace("for (int k = 7; k >= 0; k--)\n            if (v[lvl_at", "for (int k = 0; k < 8; k++)\n            if (v[lvl_at")'
mutate "non-specific EOI ignores the rotation" $F '
s = s.replace("wire [3:0] ns_top = top_of(eoi_of, lowest);", "wire [3:0] ns_top = top_of(eoi_of, 3\x27d7);")'
mutate "special mask mode: EOI clears masked IS bits" $F '
s = s.replace("wire [7:0] eoi_of = smm ? (isr_a & ~imr) : isr_a;", "wire [7:0] eoi_of = isr_a;")'
mutate "rotate on non-specific EOI does not rotate" $F '
s = s.replace("if (din[7]) lowest <= ns_top[2:0];", "if (1\x27b0) lowest <= ns_top[2:0];")'
mutate "non-specific EOI always rotates" $F '
s = s.replace("if (din[7]) lowest <= ns_top[2:0];", "lowest <= ns_top[2:0];")'
mutate "specific EOI clears every IS bit" $F '
s = s.replace("3\x27b011: isr[din[2:0]] <= 1\x27b0;", "3\x27b011: isr <= 8\x27h00;")'
mutate "rotate on specific EOI does not rotate" $F '
s = s.replace("isr[din[2:0]] <= 1\x27b0;\n                        lowest <= din[2:0];", "isr[din[2:0]] <= 1\x27b0;")'
mutate "rotate on specific EOI does not reset the IS bit" $F '
s = s.replace("isr[din[2:0]] <= 1\x27b0;\n                        lowest <= din[2:0];", "lowest <= din[2:0];")'
mutate "set priority sets the HIGHEST level" $F '
s = s.replace("3\x27b110: lowest <= din[2:0];", "3\x27b110: lowest <= din[2:0] - 3\x27d1;")'
mutate "OCW2 no-operation code acts as a specific EOI" $F '
s = s.replace("3\x27b011: isr[din[2:0]] <= 1\x27b0;", "3\x27b011, 3\x27b010: isr[din[2:0]] <= 1\x27b0;")'

# ---- OCW3 and reads ----
mutate "ESMM ignored" $F '
s = s.replace("if (din[6]) smm <= din[5];", "smm <= din[5];")'
mutate "RR ignored: RIS always taken" $F '
s = s.replace("if (din[1]) ris <= din[0];", "ris <= din[0];")'
mutate "RIS sense reversed" $F '
s = s.replace("else         dout = ris ? isr : irr;", "else         dout = ris ? irr : isr;")'
mutate "A0 = 1 reads the IRR, not the IMR" $F '
s = s.replace("else if (a0) dout = imr;", "else if (a0) dout = irr;")'
mutate "poll command ignored" $F '
s = s.replace("if (din[2]) begin\n                    poll   <= 1\x27b1;", "if (1\x27b0) begin\n                    poll   <= 1\x27b1;")'
mutate "poll is not one read" $F '
s = s.replace("if (r_poll) begin\n                poll   <= 1\x27b0;", "if (r_poll) begin\n                poll   <= poll;")'
mutate "poll does not set the IS bit" $F '
s = s.replace("wire [7:0] isr_a  = isr | set_isr | (r_poll && res_v ? (8\x27h01 << res_l) : 8\x27h00);", "wire [7:0] isr_a  = isr | set_isr;")'
mutate "poll word I bit in D3" $F '
s = s.replace("dout = {res_v, 4\x27b0000, res_v ? res_l : 3\x27d0};", "dout = {4\x27b0000, res_v, res_v ? res_l : 3\x27d0};")'
mutate "poll does not freeze from WR to RD" $F '
s = s.replace("poll   <= 1\x27b1;\n                    frozen <= 1\x27b1;", "poll   <= 1\x27b1;")'
mutate "read drives without /CS" $F '
s = s.replace("dout_oe = cs && rd;", "dout_oe = rd;")'

# ---- initialisation ----
mutate "a write without /CS is taken" $F '
s = s.replace("wire       w_a1   = cs && wr &&  a0;", "wire       w_a1   = wr &&  a0;")'
mutate "OCW2 and OCW3 told apart by D4, not D3" $F '
s = s.replace("wire       w_ocw2 = cs && wr && !a0 && !din[4] && !din[3];", "wire       w_ocw2 = cs && wr && !a0 && !din[4] && !din[2];").replace("wire       w_ocw3 = cs && wr && !a0 && !din[4] &&  din[3];", "wire       w_ocw3 = cs && wr && !a0 && !din[4] &&  din[2];")'
mutate "SNGL sense reversed in the ICW order" $F '
s = s.replace("ist  <= !sngl ? S_ICW3 : ic4 ? S_ICW4 : S_READY;", "ist  <= sngl ? S_ICW3 : ic4 ? S_ICW4 : S_READY;")'
mutate "IC4 ignored: ICW4 always expected" $F '
s = s.replace("ist  <= ic4 ? S_ICW4 : S_READY;", "ist  <= S_ICW4;").replace("ist  <= !sngl ? S_ICW3 : ic4 ? S_ICW4 : S_READY;", "ist  <= !sngl ? S_ICW3 : S_ICW4;")'
mutate "ICW1 does not clear the IMR" $F '
s = s.replace("ic4  <= din[0];\n                imr  <= \x270;", "ic4  <= din[0];")'
mutate "ICW1 does not reset the priority" $F '
s = s.replace("imr  <= \x270;\n                lowest <= 3\x27d7;", "imr  <= \x270;")'
mutate "ICW1 does not clear special mask mode" $F '
s = s.replace("smm  <= 1\x27b0;\n                ris  <= 1\x27b0;", "ris  <= 1\x27b0;")'
mutate "ICW1 does not set the status read to IRR" $F '
s = s.replace("smm  <= 1\x27b0;\n                ris  <= 1\x27b0;", "smm  <= 1\x27b0;")'
mutate "IC4 = 0 leaves the ICW4 functions" $F '
s = s.replace("if (!din[0]) {sfnm, bufm, ms, aeoi, upm} <= \x270;", "")'

# ---- cascade ----
mutate "CAS carries every level, not only slave inputs" $F '
s = s.replace("cas_q     <= (casc && master && icw3[lvl_now]) ? lvl_now : 3\x27d0;", "cas_q     <= lvl_now;")'
mutate "CAS released after the second pulse in MCS-80 mode" $F '
s = s.replace("end else begin\n                    seq <= seq + 2\x27d1;\n                end", "end else begin\n                    seq <= seq + 2\x27d1;\n                    if (!p1) cas_q <= \x270;\n                end")'
mutate "the master answers byte 2 for its slave" $F '
s = s.replace("wire drv_hi = slave ? sel : !ack_slave;", "wire drv_hi = slave ? sel : 1\x27b1;")'
mutate "a slave answers whatever the CAS lines say" $F '
s = s.replace("wire       sel      = slave && cas_in == icw3[2:0];", "wire       sel      = slave;")'
mutate "slave ID compared with ICW3 bits 3..1" $F '
s = s.replace("wire       sel      = slave && cas_in == icw3[2:0];", "wire       sel      = slave && cas_in == icw3[3:1];")'
mutate "a slave sets its ISR on the first pulse, selected or not" $F '
s = s.replace("wire       ack_now  = (p1 && !slave) ||", "wire       ack_now  = p1 ||")'
mutate "a slave drives the CALL opcode too" $F '
s = s.replace("vec_oe = !upm && !slave;", "vec_oe = !upm;")'
mutate "buffered mode ignored: SP pin always decides" $F '
s = s.replace("wire master = bufm ? ms : sp_in;", "wire master = sp_in;")'
mutate "M/S used when not buffered" $F '
s = s.replace("wire master = bufm ? ms : sp_in;", "wire master = ms;")'
mutate "EN high while driving" $F '
s = s.replace("assign en_out  = !dout_oe;", "assign en_out  = dout_oe;")'
mutate "SP/EN always an output" $F '
s = s.replace("assign en_oe   = bufm;", "assign en_oe   = 1\x27b1;")'
mutate "CAS driven by a slave too" $F '
s = s.replace("assign cas_oe  = master;", "assign cas_oe  = 1\x27b1;")'

mut_done
