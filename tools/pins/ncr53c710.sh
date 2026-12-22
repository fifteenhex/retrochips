#!/usr/bin/env bash
# The 53C710's 160-pin QFP, figure 1-2 on page 9 (1-4) of the NCR 53C710
# Data Manual, June 1992 (doc/ncr53c710.md). The page's text layer covers
# the left side and the right side's names only, so every label is read
# from its glyphs (tools/qfp_glyphs.py), trained on that text layer.
# SPDX-License-Identifier: GPL-2.0-or-later
cd /tmp && exec python3 "$OLDPWD/tools/qfp_glyphs.py" \
    /workspace/files/retrochips-refs/ncr53c710/ncr53c710_data_manual_jun92.pdf 9 160 \
    "86,196,132.5,531;479.2,198,530,531" "142.8,196,151.5,531" \
    h:86,196,132.5,531:142.8,196,151.5,531 \
    v:141.5,549.2,470,600:141.5,530.5,470,538.6 \
    h:479.2,198,530,531:456.8,198,469.9,531 \
    v:141.5,151,470,173.6:141.5,184.8,470,196.6
