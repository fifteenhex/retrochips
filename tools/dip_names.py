#!/usr/bin/env python3
"""Extract a DIP pin table whose drawing has NAMES on the text layer but
no pin NUMBERS (the OCR dropped them).

    python3 tools/dip_names.py <pdf> <page> <y0,y1> <left_x0,x1> <right_x0,x1> <pins> [RAW=NAME ...]

The words whose left edge is in the left x range, and whose top is in
the y range, are the left-hand column of names; likewise the right. A
dual-in-line package is numbered down the left side from pin 1 and up
the right side, so the n-th left name from the top is pin n and the
n-th right name from the top is pin <pins>+1-n. That convention is the
only thing supplied; the order is the document's.

Because a dropped name would shift every pin below it by one, each
column must hold exactly <pins>/2 names AND be evenly spaced: a gap
between two rows more than 1.5 times the median row pitch is reported
as a missing name, and two words on one row as a doubled one. Either
makes the exit status 1. Confirm the numbers against a rendering of
the drawing; this tool cannot see them.

The OCR's misreadings are repaired only by the RAW=NAME pairs given on
the command line (each one confirmed against the rendering by whoever
wrote the command). Every repair is printed, and a pair that matches no
word is an error, so a stale repair cannot hide.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import statistics
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402


def column(words, x0, x1, y0, y1):
    col = sorted((w for w in words if x0 <= w[0] <= x1 and y0 <= w[1] <= y1),
                 key=lambda w: (w[1] + w[3]) / 2)
    return col


def check_rows(col, side):
    """Return a list of problems with the spacing of one column."""
    probs = []
    yc = [(w[1] + w[3]) / 2 for w in col]
    gaps = [b - a for a, b in zip(yc, yc[1:])]
    if not gaps:
        return probs
    pitch = statistics.median(gaps)
    for i, g in enumerate(gaps):
        if g > 1.5 * pitch:
            probs.append(f"{side}: gap of {g:.1f} pt (pitch {pitch:.1f}) between "
                         f"{col[i][4]!r} and {col[i + 1][4]!r}: a name is missing")
        if g < 0.5 * pitch:
            probs.append(f"{side}: {col[i][4]!r} and {col[i + 1][4]!r} on one row")
    return probs


def main():
    if len(sys.argv) < 7:
        sys.exit(__doc__)
    pdf, page = sys.argv[1], int(sys.argv[2])
    y0, y1 = map(float, sys.argv[3].split(","))
    lx0, lx1 = map(float, sys.argv[4].split(","))
    rx0, rx1 = map(float, sys.argv[5].split(","))
    npins = int(sys.argv[6])
    fixes = dict(a.split("=", 1) for a in sys.argv[7:])
    used = set()
    words = fitz.open(pdf)[page - 1].get_text("words")
    left = column(words, lx0, lx1, y0, y1)
    right = column(words, rx0, rx1, y0, y1)
    half = npins // 2
    rc = 0
    probs = check_rows(left, "left") + check_rows(right, "right")
    if len(left) != half:
        probs.append(f"left column has {len(left)} names, want {half}")
    if len(right) != half:
        probs.append(f"right column has {len(right)} names, want {half}")
    pins = {}
    for i, w in enumerate(left):
        pins[i + 1] = w[4]
    for i, w in enumerate(right):
        pins[npins - i] = w[4]
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    names = []
    for p in sorted(pins):
        raw = pins[p]
        name = fixes.get(raw, raw)
        note = ""
        if raw in fixes:
            used.add(raw)
            note = f" (repaired: {raw!r} read as {name!r})"
        names.append(name)
        print(f"| {p} | {name} | `{raw}`{note} |")
    for raw in fixes:
        if raw not in used:
            probs.append(f"repair {raw}={fixes[raw]} matched no word")
    found = len([p for p in pins if 1 <= p <= npins])
    missing = [p for p in range(1, npins + 1) if p not in pins]
    print(f"\n{found} of {npins} pins found; missing: {missing or 'none'}")
    # NC may appear more than once; any other repeated name is an error
    dup = sorted({n for n in names if names.count(n) > 1 and n != "NC"})
    if dup:
        probs.append(f"duplicate names: {dup}")
    for p in probs:
        print("PROBLEM:", p)
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
