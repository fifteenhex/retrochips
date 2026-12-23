#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a SCANNED drawing whose glyphs
read too poorly for tools/dip_scan.py to pair names with numbers, by
numbering the rows by POSITION and naming each from a CLOSED SET.

    python3 tools/dip_scan_set.py <pdf> <page> <y0,y1> <lname_x0,x1> <lnum_x0,x1>
                                  <rnum_x0,x1> <rname_x0,x1> <pins>
                                  --names N1,N2,... [--pin N=NAME ...]

Coordinates are PDF points, the strips as for dip_scan.py (names left of
the package, numbers inside its left edge, numbers inside its right edge,
names right of it), each holding only its labels.

The 8237A's drawing (Intel 1983 handbook p. 2-88) is a JBIG2 scan in a
bold condensed face: dip_scan.py reads 35 of its 40 numbers, three of
them as 38, and most names with one or two wrong glyphs. What it does
find reliably is WHERE the rows are. So:

1. The rows of every strip are found exactly as dip_scan.py finds them
   (dip_scan.strip_rows: horizontal projection, overbars recorded). Each
   name strip must hold exactly pins/2 rows at an even pitch (every gap
   within 15% of the median). Each number strip must hold pins/2 rows
   too; its pitch is not checked, because a number squeezed beside the
   part number printed inside the package sits off its row (step 3
   bounds how far).
2. Each name row is NUMBERED BY POSITION, as a DIP is numbered: the left
   side 1..pins/2 top to bottom, the right side pins/2+1..pins bottom to
   top.
3. The printed numbers are checked against the positions: every number
   row must lie within a third of a pitch of its name row, and must cut
   into as many glyphs as the positional number has digits (two touching
   digits are split at the column of least ink in the blob's middle
   third). Both are errors. Then, as a REPORT and not a gate, the digit
   glyphs are grouped by the digit their position says each is and every
   glyph is compared with each group's mean (itself left out): the count
   that is nearest its own digit is printed, and every one that is not.
   On a clean drawing that is all of them; on this scan the 5/6/8/9 shapes
   are too close for that to decide anything, so the rendering is the
   check and the doc says so.
4. Each name row is read with dip_scan.read_row and NAMED FROM THE SET
   given by --names (the pin names the data sheet's own pin description
   table lists, typed on the command line so the command records them; a
   range like DB0-7 expands to DB0..DB7). Letters and digits only are
   compared. A reading that is exactly one name, or nearer one name (by
   edit distance) than any other by at least one edit, takes that name,
   printed with its distance when it is not exact. A reading that is
   ambiguous is an error unless --pin N=NAME names that pin, decided by
   looking at the rendering; every --pin is printed with the reading it
   replaced, and one for a pin that read unambiguously as that very name
   is reported as unneeded (an error). A name given to two pins, or to
   none, is an error.
5. Overbars found over a whole label are reported as a leading '/'.

Needs PyMuPDF and numpy. Run with `python3 -P` from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import re
import sys
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitz  # noqa: E402
import numpy as np  # noqa: E402
import dip_scan as ds  # noqa: E402


def expand(spec):
    out = []
    for item in spec.split(","):
        m = re.match(r"^(.*?)(\d+)-(\d+)$", item)
        if m:
            a, b = int(m.group(2)), int(m.group(3))
            step = 1 if b >= a else -1
            out += [f"{m.group(1)}{i}" for i in range(a, b + step, step)]
        elif item:
            out.append(item)
    return out


def norm(s):
    return re.sub(r"[^A-Z0-9]", "", s.upper())


def lev(a, b):
    d = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        prev, d[0] = d[0], i
        for j, cb in enumerate(b, 1):
            cur = min(d[j] + 1, d[j - 1] + 1, prev + (ca != cb))
            prev, d[j] = d[j], cur
    return d[-1]


def even(rows, label):
    ys = [(t + b) / 2 for t, b, _ in rows]
    gaps = np.diff(ys)
    med = float(np.median(gaps)) if len(gaps) else 0
    bad = [i for i, g in enumerate(gaps) if abs(g - med) > 0.15 * med]
    for i in bad:
        print(f"  {label}: uneven pitch between rows {i + 1} and {i + 2}"
              f" ({gaps[i] / ds.S:.1f} pt against {med / ds.S:.1f})")
    return med, not bad


def main():
    pin_as, names_spec, args = {}, None, []
    i = 1
    while i < len(sys.argv):
        if sys.argv[i] == "--pin":
            q, _, name = sys.argv[i + 1].partition("=")
            pin_as[int(q)] = name
            i += 2
        elif sys.argv[i] == "--names":
            names_spec = sys.argv[i + 1]
            i += 2
        else:
            args.append(sys.argv[i])
            i += 1
    if len(args) != 8 or names_spec is None:
        sys.exit(__doc__)
    pdf, page = args[0], int(args[1])
    ys = [float(v) for v in args[2].split(",")]
    strips = [[float(v) for v in a.split(",")] for a in args[3:7]]
    npins = int(args[7])
    half = npins // 2
    names = expand(names_spec)
    rc = 0
    if len(names) != npins or len(set(names)) != npins:
        print(f"  --names gives {len(names)} names ({len(set(names))} distinct) for {npins} pins")
        sys.exit(1)

    p = fitz.open(pdf)[page - 1]
    pm = p.get_pixmap(dpi=ds.DPI, colorspace=fitz.csGRAY)
    img = np.frombuffer(pm.samples, np.uint8).reshape(pm.height, pm.width) < 128
    px = lambda v: int(round(v * ds.S))  # noqa: E731
    y0, y1 = px(ys[0]), px(ys[1])
    rows = []
    for k, (sx0, sx1) in enumerate(strips):
        r = ds.strip_rows(img, px(sx0), px(sx1), y0, y1)
        label = ("left names", "left numbers", "right numbers", "right names")[k]
        if len(r) != half:
            print(f"  {label}: {len(r)} rows, want {half}")
            rc = 1
        if k in (0, 3):
            pitch, ok = even(r, label)
            rc |= 0 if ok else 1
        else:
            pitch = None
        rows.append((r, pitch))
    if rc:
        sys.exit(rc)

    # 2. position numbers
    pos = {}
    for side, (r, _) in ((0, rows[0]), (3, rows[3])):
        for idx, row in enumerate(r):
            num = idx + 1 if side == 0 else npins - idx
            pos[num] = (side, row)

    # 3. the printed numbers as a check
    samples = []   # (digit, grid, pin)
    for side, ns in ((1, 0), (2, 3)):
        nrows, _ = rows[side]
        nmrows, pitch = rows[ns]
        sx0, sx1 = strips[side]
        for idx, (t, b, _) in enumerate(nrows):
            num = idx + 1 if side == 1 else npins - idx
            yc = (t + b) / 2
            nt, nb, _ = nmrows[idx]
            if abs(yc - (nt + nb) / 2) > pitch / 3:
                print(f"  pin {num}: number row at y {yc / ds.S:.1f} is not beside its name row")
                rc = 1
                continue
            a = img[t:b, px(sx0):px(sx1)]
            blobs = [(g0, g1) for g0, g1 in ds.runs(a.sum(0), 1)
                     if ds.crop(a[:, g0:g1]).shape[0] >= 0.55 * a.shape[0]]
            digits = str(num)
            while len(blobs) < len(digits) and blobs:
                g0, g1 = max(blobs, key=lambda g: g[1] - g[0])
                w = g1 - g0
                if w < 0.6 * a.shape[0]:
                    break
                col = a.sum(0)
                cut = g0 + w // 3 + int(np.argmin(col[g0 + w // 3:g1 - w // 3]))
                k = blobs.index((g0, g1))
                blobs[k:k + 1] = [(g0, cut), (cut + 1, g1)]
                print(f"  pin {num}: touching digits split at column {cut - g0} of {w}")
            if len(blobs) != len(digits):
                print(f"  pin {num}: the printed number has {len(blobs)} glyphs, the position says {len(digits)}")
                rc = 1
                continue
            for (g0, g1), d in zip(blobs, digits):
                samples.append((d, ds.grid(ds.crop(a[:, g0:g1])), num))
    agree = 0
    for k, (d, g, num) in enumerate(samples):
        best, bd = -9.0, None
        for c in "0123456789":
            others = [s[1] for j, s in enumerate(samples) if s[0] == c and j != k]
            if not others:
                continue
            m = np.mean(others, axis=0)
            m = m - m.mean()
            nrm = np.linalg.norm(m)
            sc = float((g * m).sum() / nrm) if nrm else -9.0
            if sc > best:
                best, bd = sc, c
        if bd == d:
            agree += 1
        else:
            print(f"  pin {num}: its digit {d!r} is nearer the {bd!r} glyphs ({best:.2f})")
    print(f"  printed numbers: {agree} of {len(samples)} digit glyphs agree with their position")

    # 4. names from the set
    used = set()
    taken = {}
    table = []
    for num, (side, (t, b, bars)) in sorted(pos.items()):
        sx0, sx1 = strips[side]
        text, glyphs, _ = ds.read_row(img[t:b, px(sx0):px(sx1)], refs, ds.LETTERS)
        raw = text or ""
        over = any(bx0 <= px(sx0) + glyphs[0][0] + 2 and bx1 >= px(sx0) + glyphs[-1][1] - 2
                   for bx0, bx1 in bars) if glyphs else False
        dist = sorted((lev(norm(raw), norm(n)), n) for n in names)
        best, runner = dist[0], dist[1]
        clear = best[0] < runner[0]
        notes = []
        if num in pin_as:
            used.add(num)
            name = pin_as[num]
            if clear and best[1] == name:
                print(f"  --pin {num}={name}: unneeded, it reads {raw!r} unambiguously")
                rc = 1
            notes.append(f"named {name!r} from the rendering (--pin), "
                         f"the reading being nearest {best[1]!r}"
                         + ("" if clear else f" and {runner[1]!r} alike"))
        elif clear:
            name = best[1]
            if best[0]:
                notes.append(f"distance {best[0]}, runner-up {runner[1]!r} at {runner[0]}")
        else:
            print(f"  pin {num}: {raw!r} is as near {best[1]!r} as {runner[1]!r}: needs --pin")
            rc = 1
            name = "?"
        if name != "?" and name in taken:
            print(f"  pin {num}: {name!r} is already pin {taken[name]}")
            rc = 1
        taken[name] = num
        if over:
            notes.append("overbar")
        table.append(f"| {num} | {('/' if over else '') + name} | `{raw}`"
                     + (f" ({'; '.join(notes)})" if notes else "") + " |")
    for q in pin_as:
        if q not in used:
            print(f"  --pin {q} matched no pin")
            rc = 1
    unnamed = [n for n in names if n not in taken]
    if unnamed:
        print(f"  names given to no pin: {unnamed}")
        rc = 1
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    print("\n".join(table))
    print(f"\n{len(table)} of {npins} pins found; missing: "
          f"{[q for q in range(1, npins + 1) if q not in pos] or 'none'}")
    sys.exit(rc)


refs = ds.references()

if __name__ == "__main__":
    main()
