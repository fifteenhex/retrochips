#!/usr/bin/env bash
# mutants-ncr5380_bus.sh - defects of the 5380's pin cycles; tb_ncr5380_bus
# must fail on each: a write taken as its strobe starts, a read with the
# wrong address, D7..D0 left on after the strobe, the DMA read not driving
# the bus, /DACK hidden from the core, a short /EOP lost, /RESET inverted.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ncr5380_bus
MUT_TB=tb/tb_ncr5380_bus.cpp
MUT_SRC="common/rc_sync.sv ncr5380/ncr5380.sv ncr5380/ncr5380_bus.sv"
MUT_INC="common ncr5380"
F=ncr5380/ncr5380_bus.sv
mut_init

mutate "register write taken as /IOW starts" $F '
s = s.replace("wire c_wr_go = c_wr_q && !c_wr;", "wire c_wr_go = c_wr && !c_wr_q;")'
mutate "register read with the latched write address" $F '
s = s.replace(".a(c_rd_go ? s_a : wa)", ".a(wa)")'
mutate "D7..D0 held two clocks after /IOR" $F '
s = s.replace("wire c_drive = c_rd_q && c_rd && !cs_n && !ior_n;", "wire c_drive = c_rd_q && c_rd;")'
mutate "a DMA read does not drive D7..D0" $F '
s = s.replace("assign d_oe  = c_drive || d_drive;", "assign d_oe  = c_drive;")'
mutate "/DACK not passed to the core" $F '
s = s.replace(".dack(s_dack),", ".dack(1\x27b0),")'
mutate "a short /EOP inside the strobe lost" $F '
s = s.replace(".eop(s_eop || eop_seen)", ".eop(s_eop)")'
mutate "/RESET taken active high" $F '
s = s.replace("rst_s1 <= !reset_n;", "rst_s1 <= reset_n;")'
mutate "a DMA write strobe at /IOW start" $F '
s = s.replace("wire d_wr_go = d_wr_q && !d_wr;", "wire d_wr_go = d_wr && !d_wr_q;")'

mut_done
