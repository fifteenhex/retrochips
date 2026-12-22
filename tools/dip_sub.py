#!/usr/bin/env python3
"""Extract a DIP pin table whose text layer has the pin NUMBERS and the
signal names, but has lost the SUBSCRIPTS of the names.

    python3 tools/dip_sub.py <pdf> <page> <x0,y0,x1,y1> <left_num_x0,x1> <right_num_x0,x1> <pins>
                             [--read-as RAW=NAME ...] [--pin N=NAME ...]

A drawing that prints A<sub>5</sub> and DQ<sub>0</sub> in a smaller font
comes out of an OCR layer as "As", "A,", "Ao", "OQo": the stem (A, DQ)
survives, the subscript is read as whatever letter it resembles. Pairing
a number with the name on its row is done as tools/dip_ocr.py does
(outside the box: left of a left-hand number, right of a right-hand one).

Repairs, every one of them printed beside the pin it acts on:

  fixed rules, on the SUBSCRIPT only (the characters after a stem of
  "A", "D", "DQ", or "OQ" -- the last being DQ with its D read as O):
      o O -> 0     , ' -> 1     s -> 5     g -> 9
  --read-as RAW=NAME
      a whole word read from the rendering ("Vee" for VCC); applied
      before the fixed rules. A pair that matches no word is an error.
  --pin N=NAME
      the name of pin N read from the rendering, for a subscript the
      fixed rules get wrong (one OCR glyph standing for several digits).
      NAME must keep the stem the text layer gives that pin, so this can
      correct only a subscript; a --pin naming a pin that is not found,
      or changing a stem, is an error.

Checks, each making the exit status 1: a pin with no name, a number seen
twice, a pin out of range or missing, a name used twice, and a numbered
bus (A0.., DQ0..) whose numbers are not contiguous from 0.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

STEM = re.compile(r"^(OQ|DQ|A|D)(.+)$")
SUB = {"o": "0", "O": "0", ",": "1", "'": "1", "s": "5", "g": "9"}


def stem_of(name):
    m = re.match(r"^(DQ|A|D)\d+$", name)
    return m.group(1) if m else None


def fixed(raw):
    notes = []
    m = STEM.match(raw)
    if not m:
        return raw, notes
    stem, sub = m.group(1), m.group(2)
    if stem == "OQ":
        notes.append("'OQ' read as 'DQ' (D read as O)")
        stem = "DQ"
    out = ""
    for c in sub:
        if c in SUB:
            notes.append(f"subscript {c!r} read as {SUB[c]!r}")
            out += SUB[c]
        else:
            out += c
    if not out.isdigit():
        return raw, []          # not a subscripted name after all
    return stem + out, notes


def main():
    read_as, pin_as, args = {}, {}, []
    i = 1
    while i < len(sys.argv):
        a = sys.argv[i]
        if a in ("--read-as", "--pin"):
            k, _, v = sys.argv[i + 1].partition("=")
            (read_as if a == "--read-as" else pin_as)[k if a == "--read-as" else int(k)] = v
            i += 2
            continue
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
    rc = 0
    pins = {}
    used_read_as = set()
    for n in (w for w in words if w[4].isdigit()):
        side = "L" if lx0 <= n[0] <= lx1 else "R" if rx0 <= n[0] <= rx1 else None
        if side is None:
            continue
        num = int(n[4])
        if side == "L":
            cands = [w for w in words if w[2] <= n[0] + 0.5 and w is not n]
            key = lambda w: n[0] - w[2]
        else:
            cands = [w for w in words if w[0] >= n[2] - 0.5 and w is not n]
            key = lambda w: w[0] - n[2]
        cands = [w for w in cands if abs(yc(w) - yc(n)) < 6 and not w[4].isdigit()]
        if not cands:
            print(f"  pin {num:2d}: NO NAME FOUND")
            rc = 1
            continue
        raw = min(cands, key=key)[4]
        if raw in read_as:
            name, notes = read_as[raw], [f"read as {read_as[raw]!r} from the rendering (--read-as)"]
            used_read_as.add(raw)
        else:
            name, notes = fixed(raw)
        if num in pin_as:
            want = pin_as[num]
            if stem_of(want) is None or stem_of(want) != stem_of(name):
                print(f"  pin {num:2d}: --pin {want!r} changes the stem of {name!r}: REFUSED")
                rc = 1
            else:
                notes.append(f"subscript read from the rendering (--pin {num}={want}),"
                             f" not the rules' {name!r}")
                name = want
        if num in pins:
            print(f"  pin {num:2d}: CONFLICT {pins[num][0]} / {name}")
            rc = 1
        pins[num] = (name, raw, notes)
    for k in read_as:
        if k not in used_read_as:
            print(f"  --read-as {k}={read_as[k]} matched no word: STALE")
            rc = 1
    for k in pin_as:
        if k not in pins:
            print(f"  --pin {k}={pin_as[k]}: pin not found: STALE")
            rc = 1
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    for p in sorted(pins):
        name, raw, notes = pins[p]
        print(f"| {p} | {name} | `{raw}`" + (f" ({'; '.join(notes)})" if notes else "") + " |")
    missing = [p for p in range(1, npins + 1) if p not in pins]
    extra = [p for p in pins if not 1 <= p <= npins]
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'};"
          f" out of range: {extra or 'none'}")
    names = [v[0] for v in pins.values()]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        print("DUPLICATE NAMES:", dup)
        rc = 1
    buses = {}
    for n in names:
        s = stem_of(n)
        if s:
            buses.setdefault(s, []).append(int(n[len(s):]))
    for s, nums in sorted(buses.items()):
        want = list(range(max(nums) + 1))
        if sorted(nums) != want:
            print(f"BUS {s}: numbers {sorted(nums)} are not 0..{max(nums)}")
            rc = 1
        else:
            print(f"bus {s}0..{s}{max(nums)}: complete")
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
