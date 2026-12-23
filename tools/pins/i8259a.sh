#!/usr/bin/env bash
# The 8259A's 28-pin DIP: Table 1, "Pin Description", p. 2-121 of the
# 1983 Intel Microprocessors and Peripherals Handbook (page 2 of the cut;
# doc/i8259a.md, "Pin table"). The pin configuration drawing (Figure 2,
# p. 2-120) is a scan whose text layer reads IR7 as "IA7" and IR1 as "'R'",
# so the table's Symbol and Pin No. columns are read instead; the result
# agrees pin for pin with the drawing as rendered. Every --read-as was
# decided from the 150 dpi rendering of the table: the text layer drops
# the overbars of CS, WR, RD, INTA and SP/EN and the subscripts of VCC,
# D7-D0, CAS0-CAS2, IR0-IR7 and A0.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/pin_desc.py" \
    /workspace/files/retrochips-refs/i8259a/8259A_Intel_1983_Microprocessors_and_Peripherals_Handbook_p144-161.pdf \
    2 28 30,75 75,110 \
    --read-as 'Vee=VCC' --read-as 'CS=/CS' --read-as 'WR=/WR' --read-as 'RD=/RD' \
    --read-as 'D7-Do=D7-0' --read-as 'CASo-CAS2=CAS0-2' --read-as 'SP/EN=/SP//EN' \
    --read-as 'IRO-IR7=IR0-7' --read-as 'INTA=/INTA' --read-as 'Ao=A0'
