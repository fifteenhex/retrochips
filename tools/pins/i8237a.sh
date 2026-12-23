#!/usr/bin/env bash
# The 8237A's 40-pin DIP: Figure 2, "Pin Configuration", on page 2-88 of
# the 1983 Intel Microprocessors and Peripherals Handbook (page 1 of the
# extract; doc/i8237a.md, "Pin table"). The drawing is a JBIG2 scan in a
# bold condensed face that tools/dip_scan.py reads as 35 numbers (three of
# them 38) and mostly garbled names, so tools/dip_scan_set.py numbers the
# rows by position, checks the printed numbers against the positions, and
# names each row from the set the pin description (Table 1, pp. 2-89 and
# 2-90) lists. Pins 5, 20 and 31 carry the drawing's own labels: (NOTE 11)
# (an input to be held high, note 11 on p. 2-97), (GND) VSS and VCC(+5V).
# Every --pin was read off the 400 dpi rendering of the drawing: pins 32
# and 38 read cleanly as the wrong name (A1 for A0, A6 for A5), the rest
# are ambiguous readings.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 -P -B "$OLDPWD/tools/dip_scan_set.py" \
    /workspace/files/retrochips-refs/i8237a/8237A_Intel_1983_Microprocessors_and_Peripherals_Handbook_p112-126.pdf 1 \
    438.5,564 378,397 403.5,408.4 428.3,433.3 440,459 40 \
    --names 'IOR,IOW,MEMR,MEMW,(NOTE11),READY,HLDA,ADSTB,AEN,HRQ,CS,CLK,RESET,DACK0-3,DREQ0-3,DB0-7,VCC(+5V),(GND)VSS,EOP,A0-7' \
    --pin 4=MEMW --pin 22=DB6 --pin 27=DB3 --pin 28=DB2 --pin 30=DB0 --pin 31='VCC(+5V)' \
    --pin 32=A0 --pin 38=A5
