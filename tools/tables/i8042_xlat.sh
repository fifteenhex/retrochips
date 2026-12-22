#!/usr/bin/env bash
# The 8042's scan-code translation (set 2 in, set 1 out): Figure 1,
# "Keyboard Controller Translation", page 5 of the Keyboard/Auxiliary
# Device Controller section of IBM's PS/2 Hardware Interface Technical
# Reference, Common Interfaces (84F9735, 1990/91), page 9 of the excerpt
# in /workspace/files/retrochips-refs/i8042/ (doc/i8042.md, "Scan-code
# translation"). Every --read-as below was read from the page rendered at
# 220 dpi: the OCR reads D as 0 in these cells, which gives another valid
# byte, so no fixed rule could see it.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/hex_table.py" \
    /workspace/files/retrochips-refs/i8042/ps2_hitr_common_kbc_1990.pdf 9 52,470 \
    55,80:95,135 155,185:200,245 260,290:305,350 \
    --read-as 1:00:OF=0D:0F --read-as 1:10:11=1D:11 --read-as 1:14:10=14:1D \
    --read-as 1:20:13=2D:13 --read-as 1:22:20=22:2D --read-as 1:2F:50-=2F:5D- \
    --read-as 2:40:19=4D:19 --read-as 2:50:2B=5D:2B --read-as 2:55:00=55:0D --read-as 2:50:60-=50:6D- \
    --read-as 3:60:7E-=6D:7E- --read-as 3:70:49=7D:49 --read-as 3:74:40=74:4D \
    --read-as 3:6A:m-=6A:7D- "$@"
