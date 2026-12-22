#!/usr/bin/env bash
# The YM2149's 40-pin DIP: the "PIN LAYOUT" drawing on page 2 of the Yamaha
# data sheet (catalog LSI-2121492, 1992.9; doc/ym2149.md, "Pin table").
# The text layer drops seven left-hand numbers (pins 1, 2, 4, 5, 7, 8, 18:
# --face numbers them from the pin opposite), keeps only the word next to
# the number for "ANALOG CHANNEL x", and garbles several names; every
# --read-as was decided from the 150 dpi rendering. N.C is on pins 2 and 5.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_supplies.py" NC \
    /workspace/files/retrochips-refs/ym2149/YM2149_199209.pdf 2 160,90,460,300 270,284 348,362 40 --face \
    --read-as 'Vss(GND)=VSS' --read-as 'Vcc(=VCC' --read-as 'N.C=NC' \
    --read-as 'B=ANALOG_B' --read-as 'A=ANALOG_A' --read-as 'ANALOG=ANALOG_C' \
    --read-as '!OBS=IOB5' --read-as '!OBI=IOB1' --read-as 'IOBO=IOB0' \
    --read-as '!OAS=IOA5' --read-as 'IOAI=IOA1' --read-as 'IOAO=IOA0' \
    --read-as 'AS=A8' --read-as 'A9=/A9' --read-as 'SEL=/SEL' --read-as 'RESET=/RESET' \
    --read-as 'BC!=BC1' --read-as 'DAS=DA5' --read-as 'DAI=DA1' --read-as 'DAO=DA0' \
    --read-as 'TEST!=TEST1'
