#!/usr/bin/env bash
# The 8042's 40-pin DIP: the W83C42 data sheet's "Pin Configuration"
# drawing, page 2 (Winbond, July 1994; doc/i8042.md, "Pin table").
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_rows.py" \
    /workspace/files/retrochips-refs/i8042/w83c42_1994.pdf 2 280,170,450,422 325,336 378,389 40
