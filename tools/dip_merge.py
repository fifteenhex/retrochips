#!/usr/bin/env python3
"""Extract a DIP pin table from SEVERAL printings of the same drawing,
each of whose text layers has lost different words.

    python3 tools/dip_merge.py <pins> --src <pdf> <page> <y0,y1> <lname_x0,x1>
                              <lnum_x0,x1> <rnum_x0,x1> <rname_x0,x1>
                              [RAW=NAME ...] [--src ...] [--seen PIN=NAME ...]

For each --src, words are taken from the page's text layer by column:
left-hand NAMES whose right edge is in lname, left-hand pin NUMBERS whose
left edge is in lnum, right-hand numbers (left edge in rnum) and
right-hand names (left edge in rname), all with their top in y0..y1. An
empty range ("0,0") takes nothing from that column.

ROWS. Every word is placed on a ROW of the package by its height. The
rows come from the document itself, in one of two ways, and the tool
says which it used:

  * from the printed pin NUMBERS: on a DIP pin n (left side) is on row
    n-1 and pin N+1-n faces it, so each number found gives a (row, y)
    pair and a straight-line fit gives every row's height. Needs two
    numbers; every number's distance from the fit is printed and one
    more than a quarter of the row pitch is a problem.
  * from ONE printed number and the pitch: the median spacing of
    adjacent names in the longer name column. Every name's distance
    from its row then checks both.
  * when no number survives, from a COMPLETE column of
    names (N/2 of them, evenly spaced; a gap of 1.5 pitches or two
    words on one row is a problem): the n-th name from the top is on
    row n-1, which is dip_names.py's convention. Any number that did
    survive is then checked against it.

A name more than 0.3 of a pitch from its row, or two names on one row
of one column, is a problem.

REPAIRS. RAW=NAME pairs after a --src apply to that source's NAME words
only, are each printed where they act, and one that matches nothing is
a problem: these are readings of garbled words made by looking at the
rendered drawing.

MERGE. A pin named by two sources must be named the same by both (a
conflict is a problem). A pin named by none is MISSING. --seen PIN=NAME
supplies a name that is on NO text layer and was read from the
rendering; it is printed as such, it is a problem if any source does
name that pin (then it is not needed), and the summary counts it apart
from the pins the text layers gave. Missing pins, conflicts and
duplicate names (other than NC) make the exit status 1.

Needs PyMuPDF. Run with plain `python3` from outside the directory the
PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import statistics
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402


def rng(s):
    a, b = map(float, s.split(","))
    return a, b


def yc(w):
    return (w[1] + w[3]) / 2


def take(words, xr, y0, y1, edge):
    x0, x1 = xr
    if x0 == x1 == 0:
        return []
    return sorted((w for w in words
                   if x0 <= w[edge] <= x1 and y0 <= w[1] <= y1), key=yc)


def fit(pairs):
    """Least squares y = a + b*row."""
    n = len(pairs)
    mr = sum(r for r, _ in pairs) / n
    my = sum(y for _, y in pairs) / n
    sxx = sum((r - mr) ** 2 for r, _ in pairs)
    b = sum((r - mr) * (y - my) for r, y in pairs) / sxx
    return my - b * mr, b


def one_source(src, npins, probs):
    pdf, page, yr, ln, lnum, rnum, rn, fixes = src
    tag = f"{pdf.rsplit('/', 1)[-1]} p.{page}"
    y0, y1 = rng(yr)
    words = fitz.open(pdf)[page - 1].get_text("words")
    lnames = take(words, rng(ln), y0, y1, 2)
    rnames = take(words, rng(rn), y0, y1, 0)
    nums = []
    for side, col in (("L", take(words, rng(lnum), y0, y1, 0)),
                      ("R", take(words, rng(rnum), y0, y1, 0))):
        for w in col:
            if not w[4].isdigit():
                probs.append(f"{tag}: {w[4]!r} in a number column is not a number")
                continue
            n = int(w[4])
            row = n - 1 if side == "L" else npins - n
            if not 0 <= row < npins // 2:
                probs.append(f"{tag}: number {n} is not on the {side} side")
                continue
            nums.append((row, yc(w), n))
    half = npins // 2
    print(f"source {tag}: {len(lnames)} left names, {len(rnames)} right names, "
          f"{len(nums)} pin numbers")
    if len(nums) >= 2:
        a, b = fit([(r, y) for r, y, _ in nums])
        print(f"  rows from {len(nums)} printed numbers: y = {a:.1f} + {b:.2f} x row")
    elif len(nums) == 1:
        # one number anchors the rows; the pitch is the median spacing of
        # adjacent names in the longer name column
        col = max(lnames, rnames, key=len)
        gaps = [yc(q) - yc(p) for p, q in zip(col, col[1:])]
        if not gaps:
            probs.append(f"{tag}: one number and no column to measure a pitch: no rows")
            return {}
        m = statistics.median(gaps)
        b = statistics.median([g for g in gaps if g < 1.5 * m])
        r, y, n = nums[0]
        a = y - b * r
        print(f"  rows anchored on number {n}, pitch {b:.2f} pt (median name spacing): "
              f"y = {a:.1f} + {b:.2f} x row")
    else:
        ruler = None
        for side, col in (("right", rnames), ("left", lnames)):
            gaps = [yc(q) - yc(p) for p, q in zip(col, col[1:])]
            if len(col) == half and gaps:
                pitch = statistics.median(gaps)
                if all(0.5 * pitch < g < 1.5 * pitch for g in gaps):
                    ruler = (side, col)
                    break
        if ruler is None:
            probs.append(f"{tag}: fewer than two numbers and no complete column of "
                         f"names: no rows")
            return {}
        a, b = fit([(i, yc(w)) for i, w in enumerate(ruler[1])])
        print(f"  rows from the complete {ruler[0]} column of {half} names: "
              f"y = {a:.1f} + {b:.2f} x row")
    for r, y, n in nums:
        d = y - (a + b * r)
        print(f"  number {n:>2} on row {r:>2}, {d:+.1f} pt from the fit")
        if abs(d) > 0.25 * b:
            probs.append(f"{tag}: number {n} is {d:+.1f} pt off its row")
    got = {}
    used = set()
    for side, col in (("L", lnames), ("R", rnames)):
        # a printed drawing need not be evenly scaled down its whole
        # height, nor both sides alike: each column is refitted to its own
        # names (and that side's numbers) on the rows the fit above gave
        # them, and judged against that
        pts = [(round((yc(w) - a) / b), yc(w)) for w in col]
        pts += [(r, y) for r, y, n in nums if (n <= half) == (side == "L")]
        if len({r for r, _ in pts}) >= 2:
            ca, cb = fit(pts)
            print(f"  {side} column refitted to its {len(pts)} words: "
                  f"y = {ca:.1f} + {cb:.2f} x row")
        else:
            ca, cb = a, b
        seen_rows = {}
        for w in col:
            rf = (yc(w) - ca) / cb
            row = round(rf)
            if abs(rf - row) > 0.3 or not 0 <= row < half:
                probs.append(f"{tag}: {w[4]!r} at y {yc(w):.1f} is on no row")
                continue
            if row in seen_rows:
                probs.append(f"{tag}: {seen_rows[row]!r} and {w[4]!r} on one row")
                continue
            seen_rows[row] = w[4]
            pin = row + 1 if side == "L" else npins - row
            raw = w[4]
            name = fixes.get(raw, raw)
            if raw in fixes:
                used.add(raw)
            got[pin] = (name, raw)
    for raw in fixes:
        if raw not in used:
            probs.append(f"{tag}: repair {raw}={fixes[raw]} matched no word")
    return got


def main():
    args = sys.argv[1:]
    if not args or not args[0].isdigit():
        sys.exit(__doc__)
    npins = int(args.pop(0))
    srcs, seen = [], {}
    while args:
        a = args.pop(0)
        if a == "--src":
            if len(args) < 7:
                sys.exit("--src needs <pdf> <page> <y0,y1> and four column ranges")
            pdf, page = args.pop(0), int(args.pop(0))
            cols = [args.pop(0) for _ in range(5)]
            fixes = {}
            while args and not args[0].startswith("--"):
                raw, name = args.pop(0).split("=", 1)
                fixes[raw] = name
            srcs.append((pdf, page, *cols, fixes))
        elif a == "--seen":
            p, name = args.pop(0).split("=", 1)
            seen[int(p)] = name
        else:
            sys.exit(f"unknown argument {a!r}")
    probs = []
    found = [one_source(s, npins, probs) for s in srcs]
    tags = [f"{s[0].rsplit('/', 1)[-1]} p.{s[1]}" for s in srcs]
    print()
    print("| Pin | Signal | Read as (one column per source) |")
    print("|-----|--------|---------------------------------|")
    names, n_text, n_seen, missing = [], 0, 0, []
    for pin in range(1, npins + 1):
        reads = [g.get(pin) for g in found]
        named = {r[0] for r in reads if r}
        cells = []
        for r in reads:
            if r is None:
                cells.append("--")
            elif r[0] == r[1]:
                cells.append(f"`{r[1]}`")
            else:
                cells.append(f"`{r[1]}` read as {r[0]}")
        if len(named) > 1:
            probs.append(f"pin {pin}: sources disagree: {sorted(named)}")
        if named:
            name = sorted(named)[0]
            n_text += 1
            if pin in seen:
                probs.append(f"pin {pin}: --seen {seen[pin]} given but a text layer "
                             f"names it {name}")
        elif pin in seen:
            name = seen[pin]
            n_seen += 1
            cells.append("on no text layer: READ FROM THE RENDERING")
        else:
            name = "?"
            missing.append(pin)
        names.append(name)
        print(f"| {pin} | {name} | {'; '.join(cells)} |")
    print()
    for t in tags:
        print(f"source: {t}")
    print(f"\n{n_text + n_seen} of {npins} pins found: {n_text} from the text layers, "
          f"{n_seen} read from the rendering; missing: {missing or 'none'}")
    dup = sorted({n for n in names if names.count(n) > 1 and n not in ("NC", "?")})
    if dup:
        probs.append(f"duplicate names: {dup}")
    if missing:
        probs.append(f"missing pins: {missing}")
    for p in probs:
        print("PROBLEM:", p)
    sys.exit(1 if probs else 0)


if __name__ == "__main__":
    main()
