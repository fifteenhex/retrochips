#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a datasheet's pin drawing, where
the same garbled word stands for different pins or a supply name repeats.

    python3 tools/dip_pins.py <pdf> <page> <x0,y0,x1,y1> <left_num_x0,x1> <right_num_x0,x1> <pins>
                              [--pin N:RAW=NAME ...] [--repeat NAME ...]

The pairing is tools/dip_ocr.py's (its repair rules are imported from
it): pin NUMBERS are found in two columns given by x range, each paired
with the word on the same row outside the box. Two things that tool
cannot do, because its readings are keyed by the raw word and every
repeated name is an error:

  --pin N:RAW=NAME   the word paired with pin N must be exactly RAW, and
                     is read as NAME (decided from the rendered drawing;
                     the doc must say so). If the word paired with pin N
                     is not RAW, that is an error: a stale reading cannot
                     hide. Applied instead of the fixed repairs.
  --repeat NAME      NAME may be on more than one pin (a supply: GND).
                     Any other name found twice is an error.

Every repair is printed. A pin with no name, a number seen twice, a
--pin that does not match, or an unexpected repeat makes the exit
status 1.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import sys
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitz  # noqa: E402
from dip_ocr import GLYPH, repair  # noqa: E402


def main():
    args, pinread, repeat = [], {}, set()
    i = 1
    while i < len(sys.argv):
        a = sys.argv[i]
        if a == "--pin":
            num, _, rest = sys.argv[i + 1].partition(":")
            raw, _, name = rest.partition("=")
            pinread[int(num)] = (raw, name)
            i += 2
        elif a == "--repeat":
            repeat.add(sys.argv[i + 1])
            i += 2
        else:
            args.append(a)
            i += 1
    pdf, page = args[0], int(args[1])
    x0, y0, x1, y1 = map(float, args[2].split(","))
    lx0, lx1 = map(float, args[3].split(","))
    rx0, rx1 = map(float, args[4].split(","))
    npins = int(args[5])
    words = [w for w in fitz.open(pdf)[page - 1].get_text("words")
             if x0 <= w[0] <= x1 and y0 <= w[1] <= y1]
    yc = lambda w: (w[1] + w[3]) / 2
    num_ws = [w for w in words if w[4].isdigit() and
              (lx0 <= w[0] <= lx1 or rx0 <= w[0] <= rx1)]
    pins, rc = {}, 0
    for n in num_ws:
        left = lx0 <= n[0] <= lx1
        num = int(n[4])
        # a name is any word outside the number columns on that side;
        # an all-digit word counts only where --pin names it
        if left:
            cands = [w for w in words if w[2] <= n[0] + 0.5 and w not in num_ws]
        else:
            cands = [w for w in words if w[0] >= n[2] - 0.5 and w not in num_ws]
        cands = [w for w in cands if abs(yc(w) - yc(n)) < 6 and not GLYPH.match(w[4])
                 and (not w[4].isdigit() or num in pinread)]
        if not cands:
            print(f"  pin {num:2d}: NO NAME FOUND")
            rc = 1
            continue
        w = min(cands, key=lambda w: abs((w[2] - n[0]) if left else (w[0] - n[2])))
        if num in pinread:
            raw, name = pinread[num]
            if w[4] != raw:
                print(f"  pin {num:2d}: --pin expects {raw!r}, the drawing has {w[4]!r}")
                rc = 1
                continue
            notes = [f"read as {name!r} from the rendering (--pin)"]
        else:
            name, notes = repair(w[4])
        if num in pins:
            print(f"  pin {num:2d}: CONFLICT {pins[num][0]} / {name}")
            rc = 1
        pins[num] = (name, w[4], notes)
    unused = sorted(p for p in pinread if p not in pins)
    if unused:
        print(f"  --pin given for pins with no number on the drawing: {unused}")
        rc = 1
    missing = [p for p in range(1, npins + 1) if p not in pins]
    extra = [p for p in pins if not 1 <= p <= npins]
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    for p in sorted(pins):
        name, raw, notes = pins[p]
        print(f"| {p} | {name} | `{raw}`" + (f" ({'; '.join(notes)})" if notes else "") + " |")
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'};"
          f" out of range: {extra or 'none'}")
    names = [v[0] for v in pins.values()]
    dup = sorted({n for n in names if names.count(n) > 1 and n not in repeat})
    if dup:
        print("DUPLICATE NAMES:", dup)
        rc = 1
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
