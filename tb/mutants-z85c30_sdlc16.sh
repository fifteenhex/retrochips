#!/usr/bin/env bash
# mutants-z85c30_sdlc16.sh - the synchronous bit cell's defects;
# tb_z85c30_sdlc16 (tb_z85c30 against -GSYNC_CELL=16) must fail on each.
#
# SYNC_CELL slows the synchronous transmitter's minimum to a bit cell of
# that many RTxC cycles (doc/z85c30.md, "Synchronous modes, the
# minimum"). The defects: the cell ignored, one cycle short, the cell
# reaching the asynchronous transmitter, the counter running in an
# asynchronous mode so the first cell is short. Each is a one-line edit.
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=z85c30
MUT_TOP_PARAMS="-GSYNC_CELL=16"
MUT_TB=tb/tb_z85c30_sdlc16.cpp
MUT_SRC="common/rc_sync.sv z85c30/z85c30_chan.sv z85c30/z85c30.sv"
MUT_INC="common z85c30"
C=z85c30/z85c30_chan.sv
T=z85c30/z85c30.sv
mut_init

mutate "the cell ignored (RTxC itself)" $C '
s = s.replace("""if (!async) tx_ev = rtxc_ev && sy_cnt == 8\x27d0;""", """if (!async) tx_ev = rtxc_ev;""", 1)'
mutate "the cell one RTxC cycle short" $C '
s = s.replace("""sy_cnt == 8\x27(SYNC_CELL - 1)""", """sy_cnt == 8\x27(SYNC_CELL - 2)""", 1)'
mutate "the cell reaches the asynchronous transmitter" $C '
s = s.replace("""if (crst || async) sy_cnt <= 8\x27d0;""", """if (crst) sy_cnt <= 8\x27d0;""", 1)
s = s.replace("""if (!async) tx_ev = rtxc_ev && sy_cnt == 8\x27d0;""", """if (!async) tx_ev = rtxc_ev && sy_cnt == 8\x27d0;
        else if (sy_cnt != 8\x27d0) tx_ev = 1\x27b0;""", 1)'
mutate "the parameter not passed to the channels" $T '
s = s.replace("""z85c30_chan #(.SYNC_CELL(SYNC_CELL)) u (""", """z85c30_chan u (""", 1)'

mut_done
