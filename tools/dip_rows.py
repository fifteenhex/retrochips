#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a drawing whose names are
split into several words: a subscript set as its own word (V + DD,
X + IN) and a function in parentheses after the name (P27 (KDAT)).

    python3 tools/dip_rows.py <pdf> <page> <x0,y0,x1,y1> <left_num_x0,x1> <right_num_x0,x1> <pins>

tools/dip_ocr.py pairs each pin number with the ONE word nearest to it,
which on such a drawing gives "DD" for V-DD and "IN" for X-IN. This
tool takes, for each number, EVERY word on the same row (vertical
centres within 6 points) on the number's outer side, inside the box,
and joins them left to right: words that touch (gap under 1 point) are
a name and its subscript and are joined with nothing between them;
words with a space between them are joined with a space. Every
subscript join is printed. The signal name is the first space-separated
part; the rest (a parenthesised function) is reported beside it.

Nothing is repaired or filled in: a number with no words beside it, a
number seen twice or a pin missing is reported and the exit status is 1.
Overbars are not in a text layer at all; the doc says which were read
from the rendering.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402


def main():
    if len(sys.argv) != 7:
        sys.exit(__doc__)
    pdf, page = sys.argv[1], int(sys.argv[2])
    x0, y0, x1, y1 = map(float, sys.argv[3].split(","))
    lx0, lx1 = map(float, sys.argv[4].split(","))
    rx0, rx1 = map(float, sys.argv[5].split(","))
    npins = int(sys.argv[6])
    words = [w for w in fitz.open(pdf)[page - 1].get_text("words")
             if x0 <= w[0] <= x1 and y0 <= w[1] <= y1]
    yc = lambda w: (w[1] + w[3]) / 2
    pins, rc = {}, 0
    for n in words:
        if not n[4].isdigit():
            continue
        if lx0 <= n[0] <= lx1:
            row = [w for w in words if w[2] <= n[0] + 0.5 and not w[4].isdigit()]
        elif rx0 <= n[0] <= rx1:
            row = [w for w in words if w[0] >= n[2] - 0.5 and not w[4].isdigit()]
        else:
            continue
        num = int(n[4])
        row = sorted((w for w in row if abs(yc(w) - yc(n)) < 6), key=lambda w: w[0])
        if not row:
            print(f"  pin {num:2d}: NO NAME FOUND")
            rc = 1
            continue
        text, notes = row[0][4], []
        for prev, w in zip(row, row[1:]):
            if w[0] - prev[2] < 1.0:
                notes.append(f"{prev[4]!r}+{w[4]!r} joined (subscript)")
                text += w[4]
            else:
                text += " " + w[4]
        name, _, func = text.partition(" ")
        if num in pins:
            print(f"  pin {num:2d}: CONFLICT {pins[num][0]} / {name}")
            rc = 1
        pins[num] = (name, func, " ".join(f"`{w[4]}`" for w in row), notes)
    missing = [p for p in range(1, npins + 1) if p not in pins]
    extra = [p for p in pins if not 1 <= p <= npins]
    print("| Pin | Signal | Function | Read as |")
    print("|-----|--------|----------|---------|")
    for p in sorted(pins):
        name, func, raw, notes = pins[p]
        print(f"| {p} | {name} | {func} | {raw}"
              + (f" ({'; '.join(notes)})" if notes else "") + " |")
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'};"
          f" out of range: {extra or 'none'}")
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
