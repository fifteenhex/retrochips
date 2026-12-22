#!/usr/bin/env bash
# The Am7990's 48-pin DIP: the Am79C90 data sheet's connection diagram
# (page 2, a text layer), which the C-LANCE sheet calls pin-for-pin the
# Am7990's; the Am7990 sheet's own drawing is a scan without text
# (doc/am7990.md). VSS is on pins 1 and 24.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_supplies.py" VSS \
    /workspace/files/retrochips-refs/lance/Am79c90.pdf 2 40,320,262,690 129,140 200,211 48
