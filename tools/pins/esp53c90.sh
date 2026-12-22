#!/usr/bin/env bash
# The NCR 53C90's two packages, figure 2 on p. 2 of the NCR 53C90A/53C90B
# data sheet (1991), "NCR 53C90 and 53C90A Pin Configurations"
# (doc/esp53c90.md): the 68-pin PLCC, then the 80-pin QFP. Every other pin
# is numbered and the top and bottom labels are not in the text layer, so
# tools/qfp_seq.py reads every label from its glyphs and numbers them by
# position, each printed number checking the rest. The glyph reader was
# trained on the left and right labels, which have no B, F, M or Y and
# whose OCR reads the letter O as 0; every --read-as below was read off
# the rendered drawing (150 and 400 dpi). Both runs must exit 0.
# SPDX-License-Identifier: GPL-2.0-or-later
D=/workspace/files/retrochips-refs/esp53c90/53C90A-53C90B_Advanced_SCSI_Controller_1991.pdf
T="180,182,207.7,348;408.8,182,440,348"
R="--read-as Voo=VDD --read-as SDII/=SDI1/ --read-as SD00/=SDO0/ --read-as SD0I/=SDO1/
   --read-as SD02/=SDO2/ --read-as SD03/=SDO3/ --read-as SD04/=SDO4/ --read-as SD05/=SDO5/
   --read-as SD06/=SDO6/ --read-as SD07/=SDO7/ --read-as SD0P/=SDOP/ --read-as SEL0/=SELO/
   --read-as REQ0/=REQO/ --read-as ACK0/=ACKO/ --read-as AISG0/=MSGO/ --read-as C/D0=C/DO
   --read-as I/00=I/OO --read-as ATN0/=ATNO/ --read-as RST0/=RSTO/ --read-as AISGI/=MSGI/
   --read-as I/0I=I/OI --read-as AI=A1 --read-as RESET0=RESETO --read-as DP0=DB0"
cd /tmp || exit 1
python3 "$OLDPWD/tools/qfp_seq.py" "$D" 2 68 "$T" \
    h:180,182,207.7,348:216,180,230,350:+1 \
    v:225,362.5,393,393:225,342,393,356:+1 \
    h:408.8,182,440,348:384,180,397,350:-1 \
    v:225,130,393,167.5:225,175,393,188:-1 \
    $R --read-as EST0/=BSYO/ --read-as PSTI/=BSYI/ --read-as DEI=DB1 --read-as DII2=DB2 \
    --read-as DD3=DB3 --read-as DP4=DB4 --read-as DII5=DB5 --read-as DE6=DB6 \
    --read-as DP7=DB7 --read-as DIPPAI=DIFFM || exit 1
echo
exec python3 "$OLDPWD/tools/qfp_seq.py" "$D" 2 80 "$T" \
    h:200,469.6,226.2,656.1:234,460,248,665:+1:24 \
    v:245,671,385,700:245,651,385,664:+1 \
    h:393.5,466,428,660:369,460,383,651:-1 \
    v:240,419,388,447.5:240,456,388,468:-1 \
    $R --read-as PST0/=BSYO/ --read-as PSVI/=BSYI/ --read-as DPI=DB1 --read-as DP2=DB2 \
    --read-as DP3=DB3 --read-as DP4=DB4 --read-as DP5=DB5 --read-as DP6=DB6 \
    --read-as DP7=DB7 --read-as DIEPAI=DIFFM
