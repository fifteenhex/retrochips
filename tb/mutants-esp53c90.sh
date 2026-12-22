#!/usr/bin/env bash
# mutants-esp53c90.sh - put back the defects a 53C90 model would have if
# it were the 53C96 under another name, and the defects of its own eight-
# bit bus; tb_esp53c90 (the core built with REGSET = 0 on esp53c90_bus.sv)
# must fail on each. None of these changes the 53C96 build, so the 53C96
# benches cannot see them: this suite is the only thing that does.
#
# The list: the registers and commands the 53C90 does not have (config 2
# and 3, the status register's interrupt bit, the FIFO flags' sequence
# step, select with ATN3, reset ATN), reset chip's hold on the registers,
# the RESETO watchdog's two times and its trigger, the eight-bit DMA
# port (one byte per DACK/, DREQ at one byte, room for one), and the bus
# layer's strobes.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=esp53c90_tb_top
MUT_TB=tb/tb_esp53c90.cpp
MUT_SRC="common/rc_sync.sv esp53c96/esp53c96.sv esp53c96/esp53c90_bus.sv scsi/scsi_target.sv $PWD/tb/esp53c90_tb_top.sv"
MUT_INC="common esp53c96 scsi"
F=esp53c96/esp53c96.sv
B=esp53c96/esp53c90_bus.sv
mut_init

# ---- the register set ----
mutate "53C90 has config 2 (the 53C90A's bits)" $F '
s = s.replace("(REGSET == 1) ? 8\x27h1F : 8\x27h00;", "(REGSET == 1) ? 8\x27h1F : 8\x27h1F;")'
mutate "53C90 has config 3" $F '
s = s.replace("CFG3_BITS = (REGSET >= 2) ? 8\x27hFF : 8\x27h00;", "CFG3_BITS = 8\x27hFF;")'
mutate "53C90 status reports INT in bit 7" $F '
s = s.replace("if (REGSET == 0 && rs == 4\x27h4)", "if (1\x27b0 && rs == 4\x27h4)")'
mutate "53C90 FIFO flags carry the sequence step" $F '
s = s.replace("if (REGSET == 0 && rs == 4\x27h7)", "if (1\x27b0 && rs == 4\x27h7)")'

# ---- the command set ----
mutate "53C90 runs select with ATN3" $F '
s = s.replace("((q0[6:0] == 7\x27h46) && REGSET < 1)", "((q0[6:0] == 7\x27h46) && 1\x27b0)")'
mutate "53C90 runs reset ATN" $F '
s = s.replace("((q0[6:0] == 7\x27h1B) && REGSET < 2)", "((q0[6:0] == 7\x27h1B) && 1\x27b0)")'
mutate "reset chip does not hold the registers" $F '
s = s.replace("rc_lock_n = (REGSET == 0);", "rc_lock_n = 1\x27b0;")'
mutate "the command after reset chip does not free it" $F '
s = s.replace("if (din[6:0] != 7\x27h02)\n                    rc_lock_n = 1\x27b0;", "")'
mutate "reset chip holds the command register too" $F '
s = s.replace("if (cs && !rw && rc_lock && rs != 4\x27h3) begin", "if (cs && !rw && rc_lock) begin")'
mutate "reset chip clears the bus ID (the 53C90A rule)" $F '
s = s.replace("            if (REGSET == 1)\n                cfg1_n[2:0] = 3\x27d0;", "            cfg1_n[2:0] = 3\x27d0;")'

# ---- the RESETO watchdog ----
mutate "T1 without the factor two" $F '
s = s.replace("32\x27d7682 * {28\x27d0, ccf_eff}) - 32\x27d2)", "32\x27d3841 * {28\x27d0, ccf_eff}) - 32\x27d1)")'
mutate "T1 without the minus one" $F '
s = s.replace("32\x27d7682 * {28\x27d0, ccf_eff}) - 32\x27d2)", "32\x27d7682 * {28\x27d0, ccf_eff}))")'
mutate "T2 not scaled by the clock factor" $F '
s = s.replace("wd_t2  = 16\x27(32\x27d130 * {28\x27d0, ccf_eff});", "wd_t2  = 16\x27d130;")'
mutate "RESETO stays up after T2" $F '
s = s.replace("wd_on  <= !wd_on;", "wd_on  <= 1\x27b1;")'
mutate "any unserviced interrupt trips RESETO" $F '
s = s.replace("wire        wd_run = (REGSET < 2) && irq_r && intr[7];", "wire        wd_run = (REGSET < 2) && irq_r;")'
mutate "no watchdog at all (the 53C96)" $F '
s = s.replace("wire        wd_run = (REGSET < 2) && irq_r && intr[7];", "wire        wd_run = 1\x27b0 && irq_r && intr[7];")'
mutate "IGS never high" $F '
s = s.replace("assign igs    = mode_i;", "assign igs    = 1\x27b0;")'

# ---- the eight-bit DMA port ----
mutate "eight-bit DMA moves two bytes a cycle" $F '
s = s.replace("assign dack_k     = !DMA16 ? 2\x27d1 :", "assign dack_k     = !DMA16 ? 2\x27d2 :")'
mutate "eight-bit DREQ waits for two bytes in" $F '
s = s.replace("drq_in  = DMA16 ? drq_in2 : (dma_in && cnt != 5\x27d0);", "drq_in  = drq_in2;")'
mutate "eight-bit DREQ wants room for two out" $F '
s = s.replace("need_out = (DMA16 && remain >= 17\x27d2)", "need_out = (remain >= 17\x27d2)")'

# ---- the bus layer ----
mutate "bus: register read repeated every clock of RD/" $B '
s = s.replace("if (c_rd && !c_rd_q) begin", "if (c_rd) begin")'
mutate "bus: DMA read pops every clock of the strobe" $B '
s = s.replace("wire dma_rd  = !dw_pend && d_rd && !dr_done;", "wire dma_rd  = !dw_pend && d_rd;")'
mutate "bus: DREQ not dropped during a DACK/ cycle" $B '
s = s.replace("assign drq    = core_drq && !(d_wr || d_wr_q || dw_pend) && !(d_rd && !dr_done);", "assign drq    = core_drq;")'
mutate "bus: RESETO without RESET" $B '
s = s.replace("(reset || core_reseto)", "(core_reseto)")'
mutate "bus: DB7-0 driven after RD/ rises" $B '
s = s.replace("wire c_drive = rd_done && c_rd && !cs_n && !rd_n;", "wire c_drive = rd_done && c_rd;")'
mutate "bus: write data taken on the strobe first clock" $B '
s = s.replace("        if (c_wr) begin\n            wa <= s_a;\n            wd <= s_d;\n        end", "        if (c_wr && !c_wr_q) begin\n            wa <= s_a;\n            wd <= s_d;\n        end")'

mut_done
