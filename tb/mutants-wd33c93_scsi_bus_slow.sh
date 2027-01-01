#!/usr/bin/env bash
# mutants-wd33c93_scsi_bus_slow.sh - the service request against a target
# that is slow to its first REQ (SEL_REQ_DLY = 385), which is the only bench
# where the race of U-Boot's d8275ffe283 has a window; tb_wd33c93_scsi_bus_slow
# must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=wd33c93_scsi_bus
MUT_TB=tb/tb_wd33c93_scsi_bus_slow.cpp
MUT_TOP_PARAMS=-GSEL_REQ_DLY=385
MUT_SRC="common/rc_sync.sv wd33c93/wd33c93.sv scsi/scsi_target.sv wd33c93/wd33c93_scsi_bus.sv"
MUT_INC="common wd33c93 scsi"
C=wd33c93/wd33c93.sv
T=scsi/scsi_target.sv
mut_init

mutate "the service request not waiting for the target's REQ" $C '
old = "if (!s_req || int_r || pend_v)"
assert old in s
s = s.replace(old, "if (int_r || pend_v)")'
mutate "the service request reports the phase, not 88" $C '
old = "post_v = 1\x27b1; post_c = 8\x27h88;\n                                req_rep"
assert old in s
s = s.replace(old, "post_v = 1\x27b1; post_c = {5\x27b10001, ph};\n                                req_rep")'
mutate "the target ignores SEL_REQ_DLY" $T '
old = "if (SEL_REQ_DLY != 0) begin"
assert old in s
s = s.replace(old, "if (1\x27b0) begin")'
mutate "the target waits one tick too few" $T '
old = "if (sdly > 16\x27d1)"
assert old in s
s = s.replace(old, "if (sdly > 16\x27d40)")'
mutate "the target forgets ATN after the delay" $T '
old = "T_SEL_DLY: if (tick) begin\n                if (sdly > 16\x27d1)\n                    sdly <= sdly - 16\x27d1;\n                else if (s_atn) begin"
assert old in s
s = s.replace(old, "T_SEL_DLY: if (tick) begin\n                if (sdly > 16\x27d1)\n                    sdly <= sdly - 16\x27d1;\n                else if (1\x27b0) begin")'

mut_done
