#!/usr/bin/env python3
"""Extract a pin table from a pin DESCRIPTION table: rows of a symbol and
its pin numbers, as Intel's data sheets print them ("Symbol | DIP | PLCC |
I/O | Function").

    python3 tools/pin_desc.py <pdf> <pages> <npins> <name_x0,x1> <num_x0,x1>
                              [--read-as RAW=NAME ...] [--read-num RAW=N ...]
                              [--supply NAME ...]

On each page the words whose left edge lies in the NUMBER column are pin
numbers; each is paired with the word in the NAME column on the same row
(vertical centres within 4 points). The number cell may be one number,
a range ("6-13") or a list ("21,25").

What pin_list.py does not do, and this does, each printed where it acts:

  * a bus whose range omits the prefix on its second end, "DB0-7", is
    expanded in the order written (DB0..DB7);
  * a list sharing a prefix, "DS1,0" over "31,32", is expanded in the
    order written (DS1 = 31, DS0 = 32);
  * a name given with --supply may stand on several pins, each pin
    getting the name (a supply printed once over "21,25");
  * --read-num RAW=N replaces a number cell the text layer garbled
    ("1B" for 18), decided by looking at the rendered page; printed, and
    an error if it matches no cell;
  * a number cell with a stray trailing mark ("34." from the text layer)
    is read as the number, and the repair printed;
  * --read-as RAW=NAME replaces a garbled word by an explicit reading,
    decided by looking at the rendered page (the doc must say so); it is
    applied before anything else and listed in the output. This is also
    how an overbar the text layer dropped is restored ("RD=/RD").

Nothing else is repaired: a row that does not parse is printed, a pin
found twice or not at all is reported, and the exit status is 1 if
anything is missing, doubled or out of range.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402


def numbers(cell):
    """'12' -> [12]; '6-13' -> [6..13]; '21,25' -> [21, 25]; else None."""
    c = cell.replace("–", "-").strip()
    m = re.fullmatch(r"(\d+)\s*-\s*(\d+)", c)
    if m:
        a, b = int(m.group(1)), int(m.group(2))
        step = 1 if b >= a else -1
        return list(range(a, b + step, step)), None
    parts = [p for p in re.split(r"[,\s]+", c) if p]
    if parts and all(p.isdigit() for p in parts):
        return [int(p) for p in parts], None
    m = re.fullmatch(r"(\d+)[^\w\s,-]+", c)
    if m:
        return [int(m.group(1))], f"number cell {cell!r} read as {m.group(1)} (trailing mark dropped)"
    return None, None


def names(cell, count, supplies):
    """The signal names for `count` pins, and a note when expanded."""
    c = cell.replace(" ", "")
    if count == 1:
        return [c], None
    if c in supplies:
        return [c] * count, f"supply {c!r} on {count} pins"
    m = re.fullmatch(r"([A-Za-z/_]+?)(\d+)-(\d+)", c)
    if m:
        pre, a, b = m.group(1), int(m.group(2)), int(m.group(3))
        step = 1 if b >= a else -1
        out = [f"{pre}{i}" for i in range(a, b + step, step)]
        if len(out) == count:
            return out, f"bus {cell!r} expanded to {out[0]}..{out[-1]}"
    m = re.fullmatch(r"([A-Za-z/_]+?)(\d+(?:,\d+)+)", c)
    if m:
        out = [m.group(1) + d for d in m.group(2).split(",")]
        if len(out) == count:
            return out, f"list {cell!r} expanded to {', '.join(out)}"
    parts = [p for p in re.split(r"[,\s]+", cell) if p]
    if len(parts) == count:
        return parts, None
    return None, None


def rows(page, nx, ux):
    words = page.get_text("words")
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
    args = sys.argv[1:]
    read_as, read_num, supplies, pos = {}, {}, set(), []
    i = 0
    while i < len(args):
        if args[i] == "--read-as":
            raw, _, nm = args[i + 1].partition("=")
            read_as[raw] = nm
            i += 2
        elif args[i] == "--read-num":
            raw, _, nm = args[i + 1].partition("=")
            read_num[raw] = nm
            i += 2
        elif args[i] == "--supply":
            supplies.add(args[i + 1])
            i += 2
        else:
            pos.append(args[i])
            i += 1
    if len(pos) != 5:
        sys.exit(__doc__)
    pdf, pages, npins = pos[0], pos[1], int(pos[2])
    nx = tuple(map(float, pos[3].split(",")))
    ux = tuple(map(float, pos[4].split(",")))
    a, _, b = pages.partition("-")
    doc = fitz.open(pdf)
    pins, rc, used_ra, used_rn = {}, 0, set(), set()
    for pg in range(int(a), int(b or a) + 1):
        for num_cell, name_cell in rows(doc[pg - 1], nx, ux):
            if num_cell in read_num:
                print(f"  p{pg}: number cell {num_cell!r} read as {read_num[num_cell]!r} (--read-num)")
                used_rn.add(num_cell)
                num_cell = read_num[num_cell]
            nums, note = numbers(num_cell)
            if nums is None:
                print(f"  p{pg}: number cell {num_cell!r} not a number list, row skipped")
                continue
            if note:
                print(f"  p{pg}: {note}")
            if not name_cell:
                print(f"  p{pg}: pin(s) {num_cell}: NO NAME FOUND")
                rc = 1
                continue
            if name_cell in read_as:
                print(f"  p{pg}: {name_cell!r} read as {read_as[name_cell]!r} (--read-as)")
                used_ra.add(name_cell)
                name_cell = read_as[name_cell]
            nms, note = names(name_cell, len(nums), supplies)
            if nms is None:
                print(f"  p{pg}: pins {num_cell} vs names {name_cell!r}: counts differ, row skipped")
                rc = 1
                continue
            if note:
                print(f"  p{pg}: {note}")
            for p, s in zip(nums, nms):
                if p in pins and pins[p][0] != s:
                    print(f"  pin {p}: CONFLICT {pins[p][0]} / {s}")
                    rc = 1
                elif p in pins:
                    print(f"  pin {p}: found twice")
                    rc = 1
                pins[p] = (s, name_cell, num_cell)
    for raw in read_as:
        if raw not in used_ra:
            print(f"  --read-as {raw!r} matched nothing")
            rc = 1
    for raw in read_num:
        if raw not in used_rn:
            print(f"  --read-num {raw!r} matched nothing")
            rc = 1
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
