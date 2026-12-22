#!/usr/bin/env bash
# The 82072's 40-pin DIP: Table 1, "82072 Pin Description", pp. 2-4 of the
# data sheet as cut from the 1987 handbook (book pp. 3-33..3-35;
# doc/i82072.md, "Pin table"). The DIP drawing on p. 1 has no pin numbers in
# its text layer, so the table's Symbol and DIP columns are read instead.
# Every --read-as was decided from the 150 dpi rendering of the table: the
# text layer drops the overbars of DACK, RD, WR and CS and misreads 0 as O
# and W, C, IDX, DW and RDY.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/pin_desc.py" \
    /workspace/files/retrochips-refs/i82072/82072_intel1987.pdf 2-4 40 45,90 90,120 \
    --read-as 'DACK=/DACK' --read-as 'RD=/RD' --read-as 'iNA=/WR' --read-as 'es=/CS' \
    --read-as 'AO=A0' --read-as 'DBO-7=DB0-7' --read-as 'lOX=IDX' --read-as 'OW=DW' \
    --read-as 'TRKO=TRK0' --read-as 'ROY=RDY' \
    --supply Vss
