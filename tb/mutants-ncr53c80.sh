#!/usr/bin/env bash
# mutants-ncr53c80.sh - the 53C80's own defects (SP-1051 Appendix A5):
# Last Byte Sent never set, set too early or kept after DMA MODE goes,
# and the initiator-receive ACK after an EOP. tb_ncr53c80 must fail on each.
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=ncr5380
MUT_TOP_PARAMS=-GNCR53C80=1
MUT_TB=tb/tb_ncr53c80.cpp
MUT_SRC="common/rc_sync.sv ncr5380/ncr5380.sv"
MUT_INC="common ncr5380"
F=ncr5380/ncr5380.sv
mut_init

mutate "Last Byte Sent never read" $F '
s = s.replace("dout = {NCR53C80 ? lbs : 1\x27b0,", "dout = {1\x27b0,")'
mutate "53C80 ACKs after EOP like the 5380" $F '
s = s.replace("!(NCR53C80 && stop && op == OP_IRECV)", "1\x27b1")'
mutate "initiator send: Last Byte Sent at REQ, not as it goes" $F '
s = s.replace("end else\n                            dst <= D_WREQOFF;", "end else begin\n                            if (stop) lbs <= 1\x27b1; dst <= D_WREQOFF; end")'
mutate "target send: Last Byte Sent with ACK still true" $F '
s = s.replace("D_LAST: if (!s_ack) begin", "D_LAST: if (1\x27b1) begin")'
mutate "DMA MODE off keeps Last Byte Sent" $F '
s = s.replace("taken <= 1\x27b0;\n        lbs <= 1\x27b0;\n", "taken <= 1\x27b0;\n")'
mutate "Start DMA Initiator Receive does not restart after EOP" $F '
s = s.replace("taken <= 1\x27b0;\n                    stop <= 1\x27b0;\n", "taken <= 1\x27b0;\n")'

mut_done
