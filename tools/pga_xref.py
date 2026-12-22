#!/usr/bin/env python3
"""Extract a PGA pin table from a "cross reference by pin name" page.

    python3 tools/pga_xref.py <pdf> <page> <npins> [options]

Intel's PGA data sheets list the package as columns of (signal, pin)
pairs -- "Signal | Pin No." under Address, Data, Control, Serial -- and
columns of bare pin positions under N/C, VCC and VSS. A PGA position is
a row letter and a column number ("N9", "A13"); the drawing of the grid
itself is a picture, so this table is the only text that numbers the
pins.

Options (x ranges are PDF points, the left edge of a word):

  --pair NX0,NX1:PX0,PX1   a column of signal names (left edge in NX)
                           with their pins (left edge in PX) on the same
                           row (vertical centres within 4 points)
  --fixed NAME:PX0,PX1     a column of pins that all carry NAME (VCC...)
  --y Y0,Y1                use only words whose top lies in this range
  --read-as [name:|pin:]OLD=NEW
                           a cell whose text is OLD is read as NEW (in
                           name cells, pin cells, or both if unqualified).
                           For an OCR text layer: every repair is printed,
                           and each must have been confirmed from the
                           rendered page. A repair that matches nothing
                           is an error.
  --positions              print the sorted list of positions at the end
                           (to compare two extractions of one package)
  --rings N                the package is a 14 x 14 grid populated in its
                           N outer rings (three rings is 132 pins); every
                           such position must be found and no other

Checks: every pin cell must be a PGA position (row A-P without I and O,
column 1-14); a position found twice, a name with no pin, a pin with no
name and a count other than <npins> are reported, and any of them makes
the exit status 1.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

POS = re.compile(r"^[A-HJ-NP]([1-9]|1[0-4])$")


def rng(s):
    a, b = s.split(",")
    return float(a), float(b)


def main():
    args = sys.argv[1:]
    if len(args) < 3:
        sys.exit(__doc__)
    pdf, page, npins = args[0], int(args[1]), int(args[2])
    pairs, fixed, yr, ras, show, rings = [], [], None, [], False, 0
    i = 3
    while i < len(args):
        a = args[i]
        if a == "--pair":
            n, p = args[i + 1].split(":")
            pairs.append((rng(n), rng(p)))
            i += 2
        elif a == "--fixed":
            n, p = args[i + 1].split(":")
            fixed.append((n, rng(p)))
            i += 2
        elif a == "--y":
            yr = rng(args[i + 1])
            i += 2
        elif a == "--read-as":
            k, _, v = args[i + 1].partition("=")
            kind = "both"
            if k.startswith("name:") or k.startswith("pin:"):
                kind, _, k = k.partition(":")
            ras.append([kind, k, v, 0])
            i += 2
        elif a == "--rings":
            rings = int(args[i + 1])
            i += 2
        elif a == "--positions":
            show = True
            i += 1
        else:
            sys.exit(f"unknown option {a}")

    words = fitz.open(pdf)[page - 1].get_text("words")
    if yr:
        words = [w for w in words if yr[0] <= w[1] <= yr[1]]
    yc = lambda w: (w[1] + w[3]) / 2
    inx = lambda w, r: r[0] <= w[0] <= r[1]

    def read(text, kind):
        for r in ras:
            if r[1] == text and r[0] in ("both", kind):
                r[3] += 1
                print(f"  read-as: {kind} cell {text!r} read as {r[2]!r}")
                return r[2]
        return text

    rc = 0
    pins = {}

    def put(pos_raw, name, how):
        nonlocal rc
        pos = read(pos_raw, "pin")
        if not POS.match(pos):
            print(f"  {how}: pin cell {pos_raw!r} is not a PGA position")
            rc = 1
            return
        if pos in pins:
            print(f"  {pos}: FOUND TWICE, {pins[pos][0]} and {name}")
            rc = 1
            return
        pins[pos] = (name, how)

    for nr, pr in pairs:
        nws = [w for w in words if inx(w, nr)]
        pws = [w for w in words if inx(w, pr)]
        used = set()
        for nw in nws:
            m = [p for p in pws if abs(yc(p) - yc(nw)) < 4]
            if len(m) != 1:
                print(f"  name {nw[4]!r} at y={yc(nw):.0f}: {len(m)} pin cells on its row")
                rc = 1
                continue
            used.add(id(m[0]))
            name = read(nw[4], "name")
            put(m[0][4], name, f"pair `{nw[4]}` `{m[0][4]}`")
        for p in pws:
            if id(p) not in used:
                print(f"  pin cell {p[4]!r} at y={yc(p):.0f} has no name on its row")
                rc = 1
    for name, pr in fixed:
        for p in sorted((w for w in words if inx(w, pr)), key=yc):
            put(p[4], name, f"{name} column `{p[4]}`")

    for r in ras:
        if r[3] == 0:
            print(f"  read-as {r[1]!r}={r[2]!r} matched nothing")
            rc = 1

    def key(p):
        return (p[0], int(p[1:]))

    print("| Pin | Signal | Read from |")
    print("|-----|--------|-----------|")
    for p in sorted(pins, key=key):
        print(f"| {p} | {pins[p][0]} | {pins[p][1]} |")
    names = [v[0] for v in pins.values() if v[0] not in [f[0] for f in fixed]]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        print(f"  signal names on more than one pin: {dup}")
        rc = 1
    if show:
        print("positions: " + " ".join(sorted(pins, key=key)))
    if rings:
        rows = "ABCDEFGHJKLMNP"
        want = {f"{r}{c}" for ri, r in enumerate(rows) for c in range(1, 15)
                if min(ri, 13 - ri, c - 1, 14 - c) < rings}
        miss = sorted(want - set(pins), key=key)
        extra = sorted(set(pins) - want, key=key)
        print(f"grid of {len(want)} positions ({rings} rings): missing {miss or 'none'};"
              f" not in the grid {extra or 'none'}")
        if miss or extra:
            rc = 1
    print(f"\n{len(pins)} of {npins} pins found" + ("" if len(pins) == npins else " -- COUNT WRONG"))
    if len(pins) != npins:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
