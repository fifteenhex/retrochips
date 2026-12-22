#!/usr/bin/env bash
# The NCR 5380's 40-pin DIP, the pinout on p. 3 (PDF page 5) of the NCR
# 5380 SCSI Interface Chip Design Manual, May 1985 (doc/ncr5380.md). The
# text layer has every name and no numbers; each repair below was read
# off the rendered drawing.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_names.py" \
    /workspace/files/retrochips-refs/ncr5380/NCR_5380_SCSI_Interface_Chip_Design_Manual_May85.pdf 5 \
    465,670 390,400 522,532 40 DO=D0 OB6=DB6 OB4=DB4 OB3=DB3 OB2=DB2 OB1=DB1 DBO=DB0 \
    110=I/O C/O=C/D REO=REQ 01=D1 02=D2 03=D3 04=D4 05=D5 06=D6 07=D7 VOO=VDD AD=A0 \
    lOW=IOW DACR=DACK lOR=IOR IRa=IRQ ORO=DRQ
