#!/usr/bin/env bash
# The 6522's 40-pin DIP, page 1 of the Rockwell R6522 data sheet (doc/via6522.md).
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_ocr.py" \
    /workspace/files/macchips-refs/datasheets/r6522.pdf 1 370,510,500,715 405,422 445,462 40
