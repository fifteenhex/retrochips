#!/usr/bin/env bash
# The SC-499's AT-bus connector J1: Table 3.0 on sheet 13 (PDF page 14)
# of Apollo's 008845 Specification for QIC-36 Tape Controller (Jan 1986),
# doc/sc499.md. A PIN column beside a NAME column; the text layer is OCR
# of a scan, and each reading below was read off the rendered table (150
# dpi): l and O for 1 and 0, a slash read as I, and T/C as TIC.
# The supplies are in Table 1.0 (sheet 8) and are not in this table.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/col_pairs.py" \
    /workspace/files/apollochips-refs/08845_Apollo_Specification_for_QIC-36_Tape_Controller_Jan86.pdf 14 \
    50,140 210,300 290,610 --expect=27 \
    DBl=DB1 DBO=DB0 All=A11 A3l=A31 AOO=A00 DRQl=DRQ1 IDACKl=/DACK1 IDACK2=/DACK2 \
    IDACK3=/DACK3 'II OW=/IOW' IIOR=/IOR TIC=T/C
