#!/usr/bin/env bash
# The MC6840's 28-pin DIP. The only document on this VM is the user's
# manual MC6840UM (AD-1), a scan with NO text layer and no pin-assignment
# drawing. Figure 5-13 (page 5-14, PDF page 48) draws the part as a
# package in pin order with names and no numbers, pin 1 marked with a
# dot, so tools/dip_scan_order.py reads the names from their glyphs and
# numbers them by the package's order. The part's own label inside the
# package ("MC 6840 PTM C000") is masked. One reading is corrected from
# the 150 dpi rendering: pin 1 is V-SS, whose subscripted SS and pin-1 dot
# the glyph reader reads as "4". The subscripted rows sit lower than
# their neighbours, hence --pitch-tol 0.35 (a lost or split row would
# move a gap by 50% or more). Figures 5-3 and 2-2, which print the
# numbers, are the witnesses: doc/mc6840.md, "Pin table".
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 -P "$OLDPWD/tools/dip_scan_order.py" \
    /workspace/files/retrochips-refs/mc6840/MC6840UM.pdf 48 362,530 310,334.5 344,372 28 \
    --mask 334,402,354,447 --pitch-tol 0.35 --read-as '4=VSS'
