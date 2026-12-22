#!/usr/bin/env bash
# The 16550's 40-pin DIP, the PC16550D Pin Functions table pp.4-7 (doc/ns16550.md).
# The table's last row (XOUT, pin 17) is alone on p.7, so pages 4-6 find 39.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/pin_list.py" \
    /workspace/files/retrochips-refs/uart16550/pc16550d.pdf 4-7 40 50,100 105,125
