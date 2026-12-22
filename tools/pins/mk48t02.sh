#!/usr/bin/env bash
# The MK48T02's 24-pin DIP, Figure 1 on page 1 of the SGS-Thomson data
# sheet of June 1988 (doc/mk48t02.md). The text layer has the numbers
# and the names but not the subscripts; pins 2 and 23 (both read "As")
# and the three whole words are read from the rendering.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_sub.py" \
    /workspace/files/retrochips-refs/mk48t02/mk48t02_sgs-thomson_1988.pdf 1 \
    220,265,345,425 244,254 312,323 24 \
    --read-as Vee=VCC --read-as Vi=W --read-as GNO=GND --pin 2=A6 --pin 23=A8
