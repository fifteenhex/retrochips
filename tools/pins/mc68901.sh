#!/usr/bin/env bash
# The MC68901's 48-pin DIP, from two printings of Motorola's drawing
# (doc/mc68901.md, "Pin table"): the Jan 1984 data sheet ADI-984 p.8-1
# (PDF page 45) and the 1988 Technical Summary in the M68000 Family
# Reference p.8-66 (page 27 of the extract). Neither text layer has every
# pin: the data sheet's has one pin number and lost eleven names, the
# summary's has 21 of the 24 right-hand numbers and lost eleven left-hand
# names. Rows come from the printed numbers; the two are merged, every
# pin both name must agree, and the RAW=NAME readings of garbled words
# were made by looking at the renderings. Seven left-hand names are on
# neither text layer and were read from the renderings (--seen).
# SPDX-License-Identifier: GPL-2.0-or-later
R=/workspace/files/retrochips-refs/mc68901
cd /tmp && exec python3 "$OLDPWD/tools/dip_merge.py" 48 \
    --src $R/MC68901_Multi-Function_Peripheral_Jan84.pdf 45 240,530 \
        185,214 215,225 0,0 283,290 \
        vcc=VCC T80=TBO XTAl1=XTAL1 TAl,=TAI T81=TBI 10=I0 11=I1 \
        cs=CS lACK=IACK DO=D0 ClK=CLK ill=IEI lEO=IEO FiR=RR TIl=TR \
    --src $R/MC68901_technical_summary_M68000_Family_Reference_1988_pp8-40_8-66.pdf 27 140,420 \
        88,112 0,0 163,175 179,184 \
        Rlw=R/W TOO=TDO TAl=TAI OS=DS OTACK=DTACK lACK=IACK 07=D7 06=D6 \
        05=D5 04=D4 03=D3 02=D2 01=D1 DO=D0 ill=IEI lEO=IEO IRO=IRQ FiR=RR \
        TIl=TR 17=I7 16=I6 15=I5 14=I4 13=I3 \
    --seen 3=RS2 --seen 4=RS3 --seen 6=RS5 --seen 7=TC --seen 8=SO \
    --seen 9=SI --seen 24=I2
