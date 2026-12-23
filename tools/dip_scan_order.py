#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a SCANNED drawing that has no text
layer and prints the NAMES ONLY, in package order, with no pin numbers.

    python3 tools/dip_scan_order.py <pdf> <page> <y0,y1> <lname_x0,x1>
                                    <rname_x0,x1> <pins> [--read-as RAW=NAME ...]
                                    [--mask x0,y0,x1,y1 ...] [--pitch-tol F]

dip_names.py does this for a drawing with a text layer; this is the same
numbering rule with dip_scan.py's glyph reader underneath. All coordinates
are PDF points on the page. The two x ranges are strips holding only the
names inside the left and the right edge of the package; <y0,y1> bounds
both. --mask blanks a rectangle of the rendering first: the part's own
label printed inside the package (MC6840 PTM ...) shares rows with the
names, and a strip wide enough for the longest name would take it in.
Every mask is printed.

1. Each strip is cut into text rows and every row is read from its glyphs
   by dip_scan.py's reader (reference glyphs drawn from Helvetica, overbars
   found in the picture and written as a leading '/'). Every doubtful glyph
   is printed with its runner-up.
2. Each column must hold exactly <pins>/2 rows, and the rows must be
   EVENLY SPACED (every gap within 15% of the median gap, or --pitch-tol):
   a row lost or split by the reader would shift every number below it, so
   it stops the extraction rather than being numbered past. A lost row
   doubles a gap and a split one halves it, so a looser tolerance (a name
   with a subscript, V-SS, sits lower than its neighbours) still catches
   both.
3. Pins are numbered by the package's order: the left column 1 to n/2 from
   the top, the right column n/2+1 to n from the bottom. Which corner is
   pin 1 is not inferred: the drawing's pin-1 mark has to be in the left
   column's first row, and the reader's "dot dropped" note there (or a
   short band above it) is printed so the command's output says so.

A garbled reading is corrected only by --read-as RAW=NAME, decided by
looking at the rendering; each is printed, and one that matches nothing is
an error. The exit status is 1 if a column has the wrong number of rows,
the spacing is uneven, a row is unreadable, a name is found twice, or a
--read-as was unused.

Needs PyMuPDF and numpy. Run with `python3 -P` from outside the directory
the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import sys
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitz  # noqa: E402
import numpy as np  # noqa: E402
import dip_scan as ds  # noqa: E402


def read_column(img, refs, x0, x1, y0, y1):
    rows = []
    for t, b, bars in ds.strip_rows(img, x0, x1, y0, y1):
        row = img[t:b, x0:x1]
        text, glyphs, notes = ds.read_row(row, refs, ds.LETTERS)
        marked = text
        if bars and text:
            cover = []
            for bx0, bx1 in bars:
                for gi, (g0, g1) in enumerate(glyphs):
                    ov = min(bx1, x0 + g1) - max(bx0, x0 + g0)
                    if ov > 0.5 * (g1 - g0):
                        cover.append(gi)
            if cover:
                c0, c1 = min(cover), max(cover)
                if c0 == 0 and c1 == len(text) - 1:
                    marked = "/" + text
                notes.append(f"overbar over {text[c0:c1 + 1]!r}")
            else:
                notes.append("short band above the row, over no glyph (a mark, not a bar)")
        rows.append(((t + b) / 2 / ds.S, text, marked, notes))
    return rows


def main():
    read_as, masks, args, i, tol = {}, [], [], 1, 0.15
    while i < len(sys.argv):
        if sys.argv[i] == "--pitch-tol":
            tol = float(sys.argv[i + 1])
            i += 2
            continue
        if sys.argv[i] == "--mask":
            masks.append([float(v) for v in sys.argv[i + 1].split(",")])
            i += 2
            continue
        if sys.argv[i] == "--read-as":
            raw, _, name = sys.argv[i + 1].partition("=")
            read_as[raw] = name
            i += 2
            continue
        args.append(sys.argv[i])
        i += 1
    if len(args) != 6:
        sys.exit(__doc__)
    pdf, page = args[0], int(args[1])
    y0, y1 = (float(v) for v in args[2].split(","))
    strips = [[float(v) for v in a.split(",")] for a in args[3:5]]
    npins = int(args[5])
    half = npins // 2
    p = fitz.open(pdf)[page - 1]
    pm = p.get_pixmap(dpi=ds.DPI, colorspace=fitz.csGRAY)
    img = np.frombuffer(pm.samples, np.uint8).reshape(pm.height, pm.width) < 128
    for mx0, my0, mx1, my1 in masks:
        r = (slice(int(my0 * ds.S), int(my1 * ds.S)), slice(int(mx0 * ds.S), int(mx1 * ds.S)))
        print(f"  mask ({mx0}, {my0})-({mx1}, {my1}) pt: {int(img[r].sum())} ink pixels blanked")
        img[r] = False
    refs = ds.references()
    px = lambda v: int(round(v * ds.S))
    rc = 0
    cols = []
    for side, (sx0, sx1) in zip("LR", strips):
        rows = read_column(img, refs, px(sx0), px(sx1), px(y0), px(y1))
        if len(rows) != half:
            print(f"  {side} column: {len(rows)} rows, expected {half}")
            rc = 1
        ys = [r[0] for r in rows]
        gaps = [b - a for a, b in zip(ys, ys[1:])]
        if gaps:
            med = sorted(gaps)[len(gaps) // 2]
            bad = [f"{g:.1f}" for g in gaps if abs(g - med) > tol * med]
            print(f"  {side} column: {len(rows)} rows, pitch {med:.2f} pt"
                  + (f", UNEVEN gaps {bad}" if bad else ", evenly spaced"))
            if bad:
                rc = 1
        cols.append(rows)
    pins, used = {}, set()
    order = [(k + 1, r) for k, r in enumerate(cols[0])]
    order += [(npins - k, r) for k, r in enumerate(cols[1])]
    for num, (yc, raw, marked, notes) in order:
        notes = list(notes)
        name = marked
        if marked in read_as:
            name = read_as[marked]
            used.add(marked)
            notes.append(f"read as {name!r} from the rendering (--read-as)")
        if not raw:
            print(f"  pin {num:2d}: unreadable at y {yc:.1f}")
            rc = 1
        pins[num] = (name, marked, notes, yc)
    for r in read_as:
        if r not in used:
            print(f"  --read-as {r!r} matched nothing")
            rc = 1
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    for q in sorted(pins):
        name, raw, notes, _ = pins[q]
        print(f"| {q} | {name} | `{raw}`" + (f" ({'; '.join(notes)})" if notes else "") + " |")
    missing = [q for q in range(1, npins + 1) if q not in pins]
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'}")
    names = [v[0] for v in pins.values()]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        print("DUPLICATE NAMES:", dup)
        rc = 1
    if missing:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
