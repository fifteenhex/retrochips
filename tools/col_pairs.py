#!/usr/bin/env python3
# col_pairs.py - a connector's pin table printed as a PIN column beside a
# NAME column, one row per entry: pair the two by their rows.
#
#   col_pairs.py PDF PAGE PIN_X0,PIN_X1 NAME_X0,NAME_X1 Y0,Y1 [READING=AS ...]
#                [--expect=N]
#
# PAGE is 1-based. The x ranges select the two columns, the y range the
# table body. Words whose tops are within ROW_TOL points are one row; the
# words of a column inside a row are joined with spaces ("A12 THRU A31",
# "RESET DRV"). A READING=AS argument replaces a garbled word of the text
# layer (or a whole cell, when the reading has a space in it) with what
# the rendered page shows; every replacement made is
# printed, and one that matched nothing is an error, so the command line
# records exactly what was read off the picture.
#
# Exit 1 when a row has a pin and no name (or the reverse), when a pin is
# listed twice, or when the count is not --expect.
#
# Needs PyMuPDF; run with plain python3 (or -P) from outside the PDF's
# directory.
#
# SPDX-License-Identifier: GPL-2.0-or-later
import sys
import fitz

ROW_TOL = 4.0


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    expect = None
    for a in argv[1:]:
        if a.startswith("--expect="):
            expect = int(a.split("=", 1)[1])
    if len(args) < 5:
        sys.exit(__doc__ if __doc__ else "usage: see the header")
    pdf, page = args[0], int(args[1])
    px = [float(v) for v in args[2].split(",")]
    nx = [float(v) for v in args[3].split(",")]
    yr = [float(v) for v in args[4].split(",")]
    readings = dict(a.split("=", 1) for a in args[5:])
    used = set()

    words = fitz.open(pdf)[page - 1].get_text("words")
    body = [w for w in words if yr[0] <= w[1] <= yr[1]]
    body.sort(key=lambda w: (w[1], w[0]))
    rows = []
    for w in body:
        if rows and abs(w[1] - rows[-1][0]) <= ROW_TOL:
            rows[-1][1].append(w)
        else:
            rows.append([w[1], [w]])

    def col(ws, xr):
        out = []
        for w in sorted(ws, key=lambda w: w[0]):
            if xr[0] <= w[0] <= xr[1]:
                t = w[4]
                if t in readings:
                    print(f"  read {t!r} as {readings[t]!r} (y {w[1]:.1f})")
                    used.add(t)
                    t = readings[t]
                out.append(t)
        cell = " ".join(out)
        if len(out) > 1 and cell in readings:
            print(f"  read {cell!r} as {readings[cell]!r}")
            used.add(cell)
            cell = readings[cell]
        return cell

    bad = 0
    seen = {}
    pairs = []
    for y, ws in rows:
        p, n = col(ws, px), col(ws, nx)
        if not p and not n:
            continue
        if not p or not n:
            print(f"  ROW AT y {y:.1f}: pin {p!r} name {n!r} -- one side missing")
            bad += 1
            continue
        if p in seen:
            print(f"  PIN {p} TWICE: {seen[p]!r} and {n!r}")
            bad += 1
        seen[p] = n
        pairs.append((p, n))
    for p, n in pairs:
        print(f"{p:16s} {n}")
    for r in readings:
        if r not in used:
            print(f"  READING {r!r} MATCHED NOTHING")
            bad += 1
    print(f"{len(pairs)} pins found")
    if expect is not None and len(pairs) != expect:
        print(f"  EXPECTED {expect}")
        bad += 1
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
