#!/usr/bin/env bash
# mutants-wd1772_bus.sh - bus-cycle defects; tb_wd1772_bus must fail.
#
# A reset taken from the wrong edge of the cycle (p. 61's note), the
# write data or the address taken after /CS rises, DAL driven too long or
# in a write, CLK taken on both edges, /MR not connected, A1 and A0
# crossed, a read cycle taken for a write.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd1772_bus
MUT_TB=tb/tb_wd1772_bus.cpp
MUT_SRC="common/rc_sync.sv wd1772/wd1772.sv wd1772/wd1772_bus.sv"
MUT_INC="wd1772 common"
F=wd1772/wd1772_bus.sv
mut_init

r() { mutate "$1" $F "s = s.replace($2, $3, 1)"; }

r "write resets at the trailing edge" '".wr_begin(fall && !m2[10])"' '".wr_begin(rise && !snap[10])"'
r "read resets at the leading edge" '".rd_end(rise && snap[10])"' '".rd_end(fall && m2[10])"'
r "snapshot follows the pins after /CS rises" '"if (!m2[11]) snap <= m2[10:0];"' '"snap <= m2[10:0];"'
r "write data from the live pins" '".din(snap[7:0])"' '".din(m2[7:0])"'
r "address from the live pins at the rise" '"wire [1:0] ra = cs_l ? m2[9:8] : snap[9:8];"' '"wire [1:0] ra = m2[9:8];"'
r "DAL held until the synchroniser sees /CS" '"assign dal_oe  = core_oe && !cs_n && rw;"' '"assign dal_oe  = core_oe;"'
r "DAL driven in a write" '"wire       rd_now = cs_l && m2[10];"' '"wire       rd_now = cs_l;"'
r "CLK on both edges" '".tick(ck[1] && !ck[2])"' '".tick(ck[1] != ck[2])"'
r "/MR not connected" '"wire rst  = !mr[1];"' '"wire rst  = 1\x27b0;"'
r "A1 and A0 crossed" '"m1 <= {cs_n, rw, a, dal_in};"' '"m1 <= {cs_n, rw, a[0], a[1], dal_in};"'
r "a read cycle writes" '".wr_end(rise && !snap[10])"' '".wr_end(rise)"'

mut_done
