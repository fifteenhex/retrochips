#!/usr/bin/env bash
# mutants-mc6850_bus.sh - pin-level defects; tb_mc6850_bus must fail.
#
# A chip select ignored or of the wrong sense, the access taken as E
# rises instead of as it falls, D driven while E is low or on a write,
# the transmitter on TX CLK's rising edge, the receiver on RX CLK's
# falling edge, the two serial clocks swapped, and the power-on input
# ignored. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=mc6850_bus
MUT_TB=tb/tb_mc6850_bus.cpp
MUT_SRC="common/rc_sync.sv mc6850/mc6850.sv mc6850/mc6850_bus.sv"
MUT_INC="common mc6850"
F=mc6850/mc6850_bus.sv
mut_init

mutate "CS0 ignored" $F '
s = s.replace("wire       a_cs = prev[14] && prev[13] && !prev[12];", "wire       a_cs = prev[13] && !prev[12];")'
mutate "CS1 ignored" $F '
s = s.replace("wire       a_cs = prev[14] && prev[13] && !prev[12];", "wire       a_cs = prev[14] && !prev[12];")'
mutate "/CS2 ignored" $F '
s = s.replace("wire       a_cs = prev[14] && prev[13] && !prev[12];", "wire       a_cs = prev[14] && prev[13];")'
mutate "/CS2 active high" $F '
s = s.replace("wire       a_cs = prev[14] && prev[13] && !prev[12];", "wire       a_cs = prev[14] && prev[13] && prev[12];")'
mutate "access on the rising edge of E" $F '
s = s.replace("wire e_fall  = prev[15] && !e_s;", "wire e_fall  = !prev[15] && e_s;")'
mutate "D driven while E is low" $F '
s = s.replace("assign d_oe = e && e_s && core_oe;", "assign d_oe = core_oe;")'
mutate "D driven on any selected cycle" $F '
s = s.replace("assign d_oe = e && e_s && core_oe;", "assign d_oe = e && e_s && live_cs;")'
mutate "transmitter on the rising edge of TX CLK" $F '
s = s.replace("wire tx_fall = prev[1] && !m2[4];", "wire tx_fall = !prev[1] && m2[4];")'
mutate "receiver on the falling edge of RX CLK" $F '
s = s.replace("wire rx_rise = !prev[0] && m2[3];", "wire rx_rise = prev[0] && !m2[3];")'
mutate "transmitter clocked by RX CLK" $F '
s = s.replace("wire tx_fall = prev[1] && !m2[4];", "wire tx_fall = prev[0] && !m2[3];")'
mutate "/CTS pin not connected" $F '
s = s.replace(".cts_n(m2[1])", ".cts_n(1\x27b0)")'
mutate "/DCD pin not connected" $F '
s = s.replace(".dcd_n(m2[0])", ".dcd_n(1\x27b0)")'
mutate "power-on input ignored" $F '
s = s.replace(".rst(rst_s2)", ".rst(1\x27b0)")'

mut_done
