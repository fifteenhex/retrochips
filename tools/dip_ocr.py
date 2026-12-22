#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a datasheet's pin drawing.

    python3 tools/dip_ocr.py <pdf> <page> <x0,y0,x1,y1> <left_num_x0,x1> <right_num_x0,x1> <pins>
                             [--keep-case] [--face] [--read-as RAW=NAME ...]

The drawing is read from the PDF's text layer (often an OCR layer on a
scan). Pin NUMBERS are found in two columns given by x range; each one
is paired with the NAME on the same row, outside the box: to the left of
a left-hand number, to the right of a right-hand number.

An OCR layer draws the package outline as letters ("CZ", "ZD", "Z3"),
sometimes fused to a name ("Z3CA2", "VCCCZ"), and reads 0 as O. Those
repairs are made by fixed rules and EVERY ONE IS PRINTED, so the table
says what was read and what was changed. Nothing is filled in: a pin with
no name, or a number seen twice, is reported and the exit status is 1.

Three options, for drawings whose text layer is better or worse than
the R6522's, each of which is printed wherever it acts:

  --keep-case   do not raise lower case (a text layer that spells RxDA
                and TxDB correctly must keep them so)
  --face        a row whose name is present but whose pin NUMBER is
                missing from the text layer is numbered from the number
                on the same row across the package: on a DIP pin n faces
                pin N+1-n. The facing number must itself be present.
  --read-as RAW=NAME
                an explicit reading of a garbled word, decided by looking
                at the rendered drawing; the doc must say so. Applied
                before the fixed repairs, and listed in the output.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

GLYPH = re.compile(r"^(?:Z[3DJ\]]|CZ\^?;?|cz;?)$")
LEAD = re.compile(r"^Z[3DJ\]]")
TRAIL = re.compile(r"(?:CZ|cz)[\^;]?$")


def repair(raw, keep_case=False):
    notes = []
    s = raw
    if LEAD.match(s) and len(s) > 2:
        notes.append(f"outline glyph {s[:2]!r} stripped")
        s = s[2:]
    if TRAIL.search(s) and len(s) > 2:
        m = TRAIL.search(s)
        notes.append(f"outline glyph {s[m.start():]!r} stripped")
        s = s[:m.start()]
    up = s.upper()
    if up != s and not keep_case:
        notes.append("case raised")
        s = up
    # O read for a zero: only in the digit position of a name that is
    # letters followed by one digit (PA0, PB0, RS0, D0).
    m = re.match(r"^([A-Z]{1,2})O$", s)
    if m and m.group(1) in ("PA", "PB", "RS", "D"):
        notes.append("O read as 0")
        s = m.group(1) + "0"
    if s == "02":
        notes.append("'02' read as PHI2 (the phi glyph OCRs as 0)")
        s = "PHI2"
    return s, notes


def main():
    keep_case = "--keep-case" in sys.argv
    face = "--face" in sys.argv
    read_as = {}
    args = []
    i = 1
    while i < len(sys.argv):
        a = sys.argv[i]
        if a == "--read-as":
            raw, _, name = sys.argv[i + 1].partition("=")
            read_as[raw] = name
            i += 2
            continue
        if a not in ("--keep-case", "--face"):
            args.append(a)
        i += 1
    sys.argv = [sys.argv[0]] + args
    pdf, page = sys.argv[1], int(sys.argv[2])
    x0, y0, x1, y1 = map(float, sys.argv[3].split(","))
    lx0, lx1 = map(float, sys.argv[4].split(","))
    rx0, rx1 = map(float, sys.argv[5].split(","))
    npins = int(sys.argv[6])
    words = [w for w in fitz.open(pdf)[page - 1].get_text("words")
             if x0 <= w[0] <= x1 and y0 <= w[1] <= y1]
    yc = lambda w: (w[1] + w[3]) / 2
    nums = [w for w in words if w[4].isdigit()]
    pins, rc = {}, 0
    for n in nums:
        side = "L" if lx0 <= n[0] <= lx1 else "R" if rx0 <= n[0] <= rx1 else None
        if side is None:
            continue
        num = int(n[4])
        if side == "L":
            cands = [w for w in words if w[2] <= n[0] + 0.5 and w is not n
                     and (not w[4].isdigit() or w[4] in read_as)]
        else:
            cands = [w for w in words if w[0] >= n[2] - 0.5 and w is not n
                     and (not w[4].isdigit() or w[4] in read_as)]
        cands = [w for w in cands if abs(yc(w) - yc(n)) < 6
                 and not GLYPH.match(w[4])]
        if not cands:
            print(f"  pin {num:2d}: NO NAME FOUND")
            rc = 1
            continue
        # nearest in x on the facing side
        w = min(cands, key=lambda w: abs((w[0] if side == "R" else w[2]) -
                                         (n[2] if side == "R" else n[0])))
        if w[4] in read_as:
            name, notes = read_as[w[4]], [f"read as {read_as[w[4]]!r} from the rendering (--read-as)"]
        else:
            name, notes = repair(w[4], keep_case)
        if num in pins:
            print(f"  pin {num:2d}: CONFLICT {pins[num][0]} / {name}")
            rc = 1
        pins[num] = (name, w[4], notes)
    if face:
        for n in nums:
            side = "L" if lx0 <= n[0] <= lx1 else "R" if rx0 <= n[0] <= rx1 else None
            if side is None:
                continue
            other = npins + 1 - int(n[4])
            if other in pins or not 1 <= other <= npins:
                continue
            if side == "R":   # the facing name is on the left, outside the box
                cands = [w for w in words if w[2] <= lx0 and (not w[4].isdigit() or w[4] in read_as)]
            else:
                cands = [w for w in words if w[0] >= rx1 and (not w[4].isdigit() or w[4] in read_as)]
            cands = [w for w in cands if abs(yc(w) - yc(n)) < 6 and not GLYPH.match(w[4])]
            if not cands:
                continue
            w = min(cands, key=lambda w: abs((w[2] if side == "R" else w[0]) -
                                             (lx0 if side == "R" else rx1)))
            if w[4] in read_as:
                name, notes = read_as[w[4]], [f"read as {read_as[w[4]]!r} from the rendering (--read-as)"]
            else:
                name, notes = repair(w[4], keep_case)
            notes = notes + [f"number absent; faces pin {n[4]} (--face)"]
            print(f"  pin {other:2d}: number absent from the text layer, numbered from facing pin {n[4]}")
            pins[other] = (name, w[4], notes)
    missing = [p for p in range(1, npins + 1) if p not in pins]
    extra = [p for p in pins if not 1 <= p <= npins]
    print(f"| Pin | Signal | Read as |")
    print(f"|-----|--------|---------|")
    for p in sorted(pins):
        name, raw, notes = pins[p]
        print(f"| {p} | {name} | `{raw}`" + (f" ({'; '.join(notes)})" if notes else "") + " |")
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'};"
          f" out of range: {extra or 'none'}")
    names = [v[0] for v in pins.values()]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        print("DUPLICATE NAMES:", dup)
        rc = 1
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
