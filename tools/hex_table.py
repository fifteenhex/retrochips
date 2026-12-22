#!/usr/bin/env python3
"""Extract an input -> output table of hex bytes from a document's text
layer: a code-conversion table set as pairs of columns.

    python3 tools/hex_table.py <pdf> <page> <y0,y1> <in_x0,x1:out_x0,x1> [...]
                               [--read-as COL:RAWIN:RAWOUT=IN:OUT ...] [--sv]

Each `in_x0,x1:out_x0,x1` names one column pair by the x ranges in which
its words begin. Within a pair, every word in the input column is paired
with the word in the output column on the same row (vertical centres
within 4 points); rows are taken between y0 and y1.

An OCR text layer reads a scanned table imperfectly, so every cell goes
through fixed repairs, EACH OF WHICH IS PRINTED:

  * the letter O in a two-character hex cell is read as the digit 0
    (hex has no O);
  * a trailing '-' or '*' on an output is the document's footnote mark
    ("these scan codes are reserved") and is taken off and reported;
  * an output that is a dash alone ('-', '--', an em dash) or the
    double footnote mark '**' means the document gives NO value: the
    input is listed as having none.

And `--read-as COL:RAWIN:RAWOUT=IN:OUT` replaces one pair read from the
rendered page, for a cell the OCR got wrong in a way no fixed rule can
see (a D read as 0 makes another valid hex byte). Column numbers start
at 1. Every one is printed, and the doc must say they were read by eye.

Nothing is filled in. A cell that is still not two hex digits, an input
seen twice or an output with no input are reported, and the exit status
is 1. With --sv the table is also printed as SystemVerilog case items.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

HEX = re.compile(r"^[0-9A-F]{2}$")


def fix(raw, notes, is_out):
    s = raw
    mark = False
    if is_out and s in ("-", "--", "—", "–", "**"):
        return None, False
    if is_out and len(s) > 1 and s[-1] in "-*":
        s, mark = s.rstrip("-*"), True
    if len(s) == 2 and "O" in s:
        notes.append(f"{raw!r}: O read as 0")
        s = s.replace("O", "0")
    return s, mark


def main():
    args, read_as, sv = [], {}, False
    i = 1
    while i < len(sys.argv):
        a = sys.argv[i]
        if a == "--read-as":
            raw, _, new = sys.argv[i + 1].partition("=")
            col, rin, rout = raw.split(":")
            nin, nout = new.split(":")
            read_as[(int(col), rin, rout)] = (nin, nout)
            i += 2
            continue
        if a == "--sv":
            sv = True
        else:
            args.append(a)
        i += 1
    if len(args) < 4:
        sys.exit(__doc__)
    pdf, page = args[0], int(args[1])
    y0, y1 = map(float, args[2].split(","))
    cols = []
    for c in args[3:]:
        a, b = c.split(":")
        cols.append((tuple(map(float, a.split(","))), tuple(map(float, b.split(",")))))
    words = [w for w in fitz.open(pdf)[page - 1].get_text("words") if y0 <= w[1] <= y1]
    yc = lambda w: (w[1] + w[3]) / 2
    table, marks, rc, used = {}, set(), 0, set()
    for k, ((ix0, ix1), (ox0, ox1)) in enumerate(cols, 1):
        ins = [w for w in words if ix0 <= w[0] <= ix1]
        outs = [w for w in words if ox0 <= w[0] <= ox1]
        paired = set()
        for wi in sorted(ins, key=yc):
            row = [w for w in outs if abs(yc(w) - yc(wi)) < 4]
            if len(row) != 1:
                print(f"  col {k}: input {wi[4]!r} has {len(row)} outputs on its row")
                rc = 1
                continue
            wo = row[0]
            paired.add(id(wo))
            notes = []
            key = (k, wi[4], wo[4])
            if key in read_as:
                used.add(key)
                rin, rout = read_as[key]
                print(f"  col {k}: {wi[4]} {wo[4]} read as {rin} {rout} from the rendering (--read-as)")
                rout_s, mark = fix(rout, notes, True)
                rin_s = rin
            else:
                rin_s, _ = fix(wi[4], notes, False)
                rout_s, mark = fix(wo[4], notes, True)
            for n in notes:
                print(f"  col {k}: {n}")
            if not HEX.match(rin_s) or (rout_s is not None and not HEX.match(rout_s)):
                print(f"  col {k}: NOT HEX: {wi[4]!r} {wo[4]!r}")
                rc = 1
                continue
            v = int(rin_s, 16)
            if v in table:
                print(f"  col {k}: INPUT {rin_s} SEEN TWICE")
                rc = 1
            table[v] = None if rout_s is None else int(rout_s, 16)
            if mark:
                marks.add(v)
        for wo in outs:
            if id(wo) not in paired:
                print(f"  col {k}: output {wo[4]!r} has no input")
                rc = 1
    for key in read_as:
        if key not in used:
            print(f"  --read-as {key} MATCHED NOTHING")
            rc = 1
    print("| In | Out | Note |")
    print("|----|-----|------|")
    for v in sorted(table):
        o = table[v]
        print(f"| {v:02X} | {'--' if o is None else f'{o:02X}'} |"
              f" {'reserved (footnote mark)' if v in marks else ''} |")
    none = [f"{v:02X}" for v in sorted(table) if table[v] is None]
    print(f"\n{len(table)} inputs read; {len(table) - len(none)} with an output;"
          f" no output given for: {', '.join(none) or 'none'}")
    if sv:
        for v in sorted(table):
            if table[v] is not None:
                print(f"            8'h{v:02X}: x = 8'h{table[v]:02X};")
    sys.exit(rc)


if __name__ == "__main__":
    main()
