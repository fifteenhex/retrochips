#!/usr/bin/env python3
"""Extract a pin table from a document that lists pins as rows of text.

    python3 tools/pin_list.py <pdf> <pages> <npins> <name_x0,x1> <num_x0,x1> [y0,y1]

For a pin DESCRIPTION table, or a package drawing whose pins are laid
out as rows, rather than the two columns of a DIP drawing (that is
tools/dip_ocr.py). `pages` is "3" or "3-4" (1-based). On each page the
words whose left edge lies in the NUMBER column are pin numbers; each
is paired with the word in the NAME column on the same row (vertical
centres within 4 points). An optional y range limits the rows used.

A number cell may hold several numbers ("12, 13") or a range ("2-9");
then the name cell must hold the same count of names: either a list, or
a bus written as a range ("PA0-PA7" or "D7-D0"), which is expanded in
the order written. Anything else is reported, not guessed.

Nothing is repaired silently: every row that does not parse is printed,
a pin found twice or not at all is reported, and the exit status is 1
if anything is missing, doubled or out of range.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

BUS = re.compile(r"^([A-Za-z/_]*?)(\d+)\s*[-–]\s*([A-Za-z/_]*?)(\d+)$")


def numbers(cell):
    """'12' -> [12]; '2-9' -> [2..9]; '12, 13' -> [12, 13]; else None."""
    cell = cell.replace("–", "-").strip()
    m = re.fullmatch(r"(\d+)\s*-\s*(\d+)", cell)
    if m:
        a, b = int(m.group(1)), int(m.group(2))
        step = 1 if b >= a else -1
        return list(range(a, b + step, step))
    parts = [p for p in re.split(r"[,\s]+", cell) if p]
    if parts and all(p.isdigit() for p in parts):
        return [int(p) for p in parts]
    return None


def names(cell, count):
    cell = cell.strip()
    if count == 1:
        return [cell]
    m = BUS.match(cell.replace(" ", ""))
    if m and (m.group(3) in ("", m.group(1))):
        pre, a, b = m.group(1), int(m.group(2)), int(m.group(4))
        step = 1 if b >= a else -1
        out = [f"{pre}{i}" for i in range(a, b + step, step)]
        if len(out) == count:
            return out
    parts = [p for p in re.split(r"[,\s]+", cell) if p]
    if len(parts) == count:
        return parts
    return None


def rows(page, nx, ux, yr):
    words = page.get_text("words")
    if yr:
        words = [w for w in words if yr[0] <= w[1] <= yr[1]]
    yc = lambda w: (w[1] + w[3]) / 2
    out = []
    numw = [w for w in words if ux[0] <= w[0] <= ux[1]]
    used = set()
    for n in sorted(numw, key=yc):
        if id(n) in used:
            continue
        same = [w for w in numw if abs(yc(w) - yc(n)) < 4]
        for w in same:
            used.add(id(w))
        num_cell = " ".join(w[4] for w in sorted(same, key=lambda w: w[0]))
        nm = [w for w in words if nx[0] <= w[0] <= nx[1] and abs(yc(w) - yc(n)) < 4]
        name_cell = " ".join(w[4] for w in sorted(nm, key=lambda w: w[0]))
        out.append((num_cell, name_cell))
    return out


def main():
    if len(sys.argv) < 6:
        sys.exit(__doc__)
    pdf, pages, npins = sys.argv[1], sys.argv[2], int(sys.argv[3])
    nx = tuple(map(float, sys.argv[4].split(",")))
    ux = tuple(map(float, sys.argv[5].split(",")))
    yr = tuple(map(float, sys.argv[6].split(","))) if len(sys.argv) > 6 else None
    a, _, b = pages.partition("-")
    doc = fitz.open(pdf)
    pins, rc = {}, 0
    for pg in range(int(a), int(b or a) + 1):
        for num_cell, name_cell in rows(doc[pg - 1], nx, ux, yr):
            nums = numbers(num_cell)
            if nums is None:
                print(f"  p{pg}: number cell {num_cell!r} not a number list, row skipped")
                continue
            if not name_cell:
                print(f"  p{pg}: pin(s) {num_cell}: NO NAME FOUND")
                rc = 1
                continue
            nms = names(name_cell, len(nums))
            if nms is None:
                print(f"  p{pg}: pins {num_cell} vs names {name_cell!r}: counts differ, row skipped")
                rc = 1
                continue
            for p, s in zip(nums, nms):
                if p in pins and pins[p][0] != s:
                    print(f"  pin {p}: CONFLICT {pins[p][0]} / {s}")
                    rc = 1
                pins[p] = (s, name_cell, num_cell)
    print("| Pin | Signal | Name cell | Number cell |")
    print("|-----|--------|-----------|-------------|")
    for p in sorted(pins):
        s, nc, uc = pins[p]
        print(f"| {p} | {s} | `{nc}` | `{uc}` |")
    missing = [p for p in range(1, npins + 1) if p not in pins]
    extra = [p for p in pins if not 1 <= p <= npins]
    print(f"\n{len([p for p in pins if 1 <= p <= npins])} of {npins} pins found;"
          f" missing: {missing or 'none'}; out of range: {extra or 'none'}")
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
