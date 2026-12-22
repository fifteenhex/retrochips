#!/usr/bin/env bash
# The MC146818's 24-pin DIP, page 3 of the Motorola data sheet ADI-856-R1
# (doc/mc146818.md). The text layer has the names but not the numbers.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/dip_names.py" \
    /workspace/files/retrochips-refs/mc146818/mc146818_motorola_1983.pdf 3 \
    425,565 300,325 390,415 24 ADO=AD0 'AD?=AD7' SOW=SQW IRO=IRQ IT=CE
