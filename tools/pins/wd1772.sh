#!/usr/bin/env bash
# The WD1770/1772's 28-pin DIP: the "PIN DESIGNATION" drawing on page 1 of
# the extract (book page 43 of Western Digital's 1984 Storage Management
# Products handbook; doc/wd1772.md, "Pin table"). The scan has NO text
# layer, so tools/dip_scan.py reads every label from its glyphs and finds
# the overbars in the picture. One reading was corrected from the 150 dpi
# rendering: pin 19 is RD, which the glyph match reads as PD (its R and P
# score 0.62 and 0.60, and it says so).
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 -P "$OLDPWD/tools/dip_scan.py" \
    /workspace/files/retrochips-refs/wd1772/WD1770_1772_1984_Storage_Products_pp43-66_71-72.pdf 1 \
    117,240 290,309.5 326,335 364,373.5 386,410 28 --read-as '/PD=/RD'
