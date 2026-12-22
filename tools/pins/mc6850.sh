#!/usr/bin/env bash
# The MC6850's 24-pin DIP. The pin-assignment drawing on page 1 of the
# 1983 data book extract has lost Rx Data, IRQ and E from its text layer,
# so the numbers come from Figure 9, the expanded block diagram (page 5),
# which labels every signal with its pin; the drawing is the second
# witness (--dip). doc/mc6850.md has the table and the rendering checks.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/fig_pins.py" \
    /workspace/files/retrochips-refs/mc6850/mc6850_motorola_1983.pdf 5 24 60,100,440,370 \
    DO=D0 D121=D1/21 D220=D2/20 D319=D3/19 D418=D4/18 D517=D5/17 D616=D6/16 D715=D7/15 \
    'I nterrupt Request=Interrupt Request' \
    --dip 1 430,565 320,350 405,430
