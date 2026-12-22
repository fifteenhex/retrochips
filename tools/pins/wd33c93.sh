#!/usr/bin/env bash
# The WD33C93A's 40-pin DIP: the drawing on page 4 of the 1991 data sheet
# (doc/wd33c93.md, "Pin table"). Every --pin reading was decided from the
# drawing rendered at 300 dpi, overbars included; the same OCR word `~`
# is MSG on pin 2 and SD2 on pin 29, which is why readings are per pin.
# SPDX-License-Identifier: GPL-2.0-or-later
P=/workspace/files/retrochips-refs/wd33c93/WD33C93A_SCSI_Bus_Controller_1991.pdf
cd /tmp && exec python3 "$OLDPWD/tools/dip_pins.py" "$P" 4 40,55,245,285 104,115 185,197 40 \
    --repeat GND \
    --pin '1:1/0=/I/O'  --pin '2:~=/MSG'    --pin 3:GNO=GND     --pin '4:C/O=/C/D' \
    --pin 5:SSY=/BSY    --pin 6:sa:=/SEL    --pin 7:eLK=CLK     --pin 8:rmo=/DRQ \
    --pin 9:OACK=/DACK  --pin 10:INTRa=INTRQ --pin 12:01=D1     --pin 16:os=D5 \
    --pin 18:07=D7      --pin 19:AO=A0      --pin 20:GNO=GND    --pin 21:cs=/CS \
    --pin 22:wr:.=/WE   --pin 23:RE=/RE     --pin 25:SUP=/SDP   --pin 26:soc=/SD0 \
    --pin 27:SIn=/SD1   --pin 28:GNO=GND    --pin '29:~=/SD2'   --pin 30:goo=/SD3 \
    --pin 31:SD4=/SD4   --pin 32:S05=/SD5   --pin 33:SOO=/SD6   --pin 34:SU1=/SD7 \
    --pin 35:GNO=GND    --pin 36:MR=/MR     --pin '37:i\1"N=/ATN' --pin 38:ACK=/ACK \
    --pin 39:REO=/REQ   --pin 40:vee=VCC
