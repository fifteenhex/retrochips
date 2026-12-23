#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a SCANNED drawing with no text
layer whose pin NUMBERS are drawn inside little boxes on the package edge.

    python3 tools/dip_boxed.py <pdf> <page> <y0,y1> <lname_x0,x1> <lnum_x0,x1>
                               <rnum_x0,x1> <rname_x0,x1> <pins> [--read-as RAW=NAME ...]
                               [--number-at SIDE:Y=N ...]

The arguments are tools/dip_scan.py's, and so is all the reading: this
is dip_scan with one step added before it. A number box's outline lies
across the number strips -- its top and bottom edges are as wide as the
strip, and its side walls as tall as the box -- and dip_scan reads those
lines as glyphs ('1' and '7') and joins the boxes into one row. So,
inside each NUMBER strip only:

1. a pixel row whose longest run of ink is at least half the strip wide
   is part of a box edge;
2. every piece of ink CONNECTED to such a row (8-neighbour) is erased:
   the edges, the side walls and the package outline they join are one
   connected drawing, and a digit, printed clear of its box, is not part
   of it.

The name strips are not touched. Every erasure is counted and printed,
per strip.

A number the glyph match misreads is corrected with --number-at
SIDE:Y=N: the number in the L(eft) or R(ight) number strip whose row
centre is within 1.5 points of Y (PDF points, as the tool prints them)
is read as N, decided by looking at the rendering.
Each is printed as a note on its pin; one that matches no row, or more
than one, is an error. Everything else -- glyph matching, overbars, --read-as, the
exit status -- is dip_scan's; see its docstring.

Needs PyMuPDF and numpy. Run with `python3 -P` from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import sys
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dip_scan  # noqa: E402
import numpy as np  # noqa: E402


def number_strips(argv):
    args, i = [], 1
    while i < len(argv):
        if argv[i] in ("--read-as", "--number-at"):
            i += 2
            continue
        args.append(argv[i])
        i += 1
    if len(args) != 8:
        sys.exit(__doc__)
    px = lambda v: int(round(float(v) * dip_scan.S))
    return {tuple(px(v) for v in args[k].split(",")): side
            for k, side in ((4, "L"), (5, "R"))}


def clean(img, x0, x1, y0, y1):
    a = img[y0:y1, x0:x1]
    h, w = a.shape
    seen = np.zeros_like(a)
    stack = []
    for r in range(h):
        lo, hi = dip_scan.longest_run(a[r])
        if hi - lo >= w / 2:
            for c in range(lo, hi):
                if not seen[r, c]:
                    seen[r, c] = True
                    stack.append((r, c))
    while stack:
        r, c = stack.pop()
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and a[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    stack.append((rr, cc))
    n = int(seen.sum())
    a[seen] = False
    return n


def main():
    strips = number_strips(sys.argv)
    fixes, argv, i = {}, [sys.argv[0]], 1
    while i < len(sys.argv):
        if sys.argv[i] == "--number-at":
            at, _, n = sys.argv[i + 1].partition("=")
            side, _, y = at.partition(":")
            fixes[(side, float(y))] = n
            i += 2
            continue
        argv.append(sys.argv[i])
        i += 1
    sys.argv = argv
    used = {y: 0 for y in fixes}
    orig_rows, orig_read = dip_scan.strip_rows, dip_scan.read_row
    queue = []   # (side, row centre) of each number, in the order main() reads them

    def strip_rows(img, x0, x1, y0, y1):
        if (x0, x1) in strips:
            n = clean(img, x0, x1, y0, y1)
            print(f"  number strip {x0 / dip_scan.S:.1f}..{x1 / dip_scan.S:.1f}: "
                  f"erased {n} pixels of box outline (400 dpi)")
            rows = orig_rows(img, x0, x1, y0, y1)
            queue.extend((strips[(x0, x1)], (t + b) / 2 / dip_scan.S) for t, b, _ in rows)
            return rows
        return orig_rows(img, x0, x1, y0, y1)

    def read_row(a, refs, alphabet):
        text, glyphs, notes = orig_read(a, refs, alphabet)
        if alphabet is dip_scan.DIGITS:
            side, yc = queue.pop(0)
            hit = [k for k in fixes if k[0] == side and abs(k[1] - yc) <= 1.5]
            for y in hit:
                used[y] += 1
            if len(hit) == 1:
                notes = notes + [f"glyphs read {text!r}; read as {fixes[hit[0]]!r} "
                                 f"from the rendering (--number-at)"]
                text = fixes[hit[0]]
        return text, glyphs, notes

    dip_scan.strip_rows = strip_rows
    dip_scan.read_row = read_row
    try:
        dip_scan.main()
    except SystemExit as e:
        rc = e.code
    bad = [y for y, n in used.items() if n != 1]
    for y in bad:
        print(f"  --number-at {y[0]}:{y[1]} matched {used[y]} rows, not one")
    sys.exit(1 if bad else rc)


if __name__ == "__main__":
    main()
