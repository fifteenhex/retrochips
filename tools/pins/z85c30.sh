#!/usr/bin/env bash
# The Z85C30's 40-pin DIP: figure 2 of the Z85C30 product specification,
# page 65 of Zilog's 1995 Serial Communications Controllers data book
# (doc/z85c30.md, "Pin table"). The --read-as words were read from the
# rendered drawing; pin 1's number is absent from the text layer and is
# taken from pin 40, which it faces.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_ocr.py" \
    /workspace/files/macchips-refs/datasheets/zilog_scc_databook_1995.pdf 65 \
    40,60,240,320 108,122 168,182 40 --keep-case --face \
    --read-as 01=D1 --read-as 05=D5 --read-as 07=D7 --read-as 02=D2 \
    --read-as 04=D4 --read-as 06=D6 --read-as NIR=/WR --read-as -+SV=+5V
