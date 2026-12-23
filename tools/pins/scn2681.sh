#!/usr/bin/env bash
# The SCN2681's 40-pin DIP: the "PIN CONFIGURATION" drawing on page 1 of
# the extract (book page 2-189 of Signetics' 1986 Microprocessor data
# manual; doc/scn2681.md, "Pin table"). The drawing is a scan with NO text
# layer and its pin numbers are printed inside little boxes, so
# tools/dip_boxed.py erases the box outlines from the number strips and
# tools/dip_scan.py reads every glyph. One number and eleven names were
# corrected from the 300 dpi rendering: the number at y 196.2 on the left
# is 5 (its glyph match scores 6 at 0.43 and 5 at 0.42), and the names
# whose R, D, B, 1, 2, 5, 6 and 7 the match confuses.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 -P "$OLDPWD/tools/dip_boxed.py" \
    /workspace/files/retrochips-refs/scn2681/SCN2681_Signetics_1986_Microprocessor_Data_Manual_p200-218.pdf 1 \
    162,311 340,353.3 353.6,360.4 386.2,393.6 394.5,412 40 \
    --number-at L:196.2=5 \
    --read-as PDN=RDN --read-as RXD8=RXDB --read-as TXO8=TXDB --read-as OPI=OP1 \
    --read-as O1=D1 --read-as C7=D7 --read-as INTPN=INTRN --read-as O2=D2 \
    --read-as TXOA=TXDA --read-as IP8=IP6 --read-as IPS=IP5
