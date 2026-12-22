#!/usr/bin/env python3
"""Extract a three-row connector table from a text-layer document.

    python3 tools/til_rows.py <pdf> <rows> <first_col_name> [...]

Reads every page's text, finds lines of the form

    <pin number>  <row A signal>  <row B signal>  <row C signal>

(any number of signal columns, given by the column names), and prints a
Markdown table with one line per connector pin, e.g. A5, B5, C5. It does
not repair anything: a signal is printed exactly as the document spells
it. It reports pin numbers missing from 1..<rows> or seen twice, and the
exit status is 1 if there are any.

Needs PyMuPDF; run with plain python3 from outside the PDF's directory.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402


def main():
    pdf, rows, cols = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
    text = "\n".join(p.get_text() for p in fitz.open(pdf))
    pat = re.compile(r"^\s*(\d+)" + r"\s+(\S+)" * len(cols) + r"\s*$")
    seen = {}
    rc = 0
    for line in text.splitlines():
        m = pat.match(line)
        if not m:
            continue
        n = int(m.group(1))
        if not 1 <= n <= rows:
            continue
        if n in seen:
            print(f"pin row {n} seen twice: {seen[n]} / {m.groups()[1:]}")
            rc = 1
        seen[n] = m.groups()[1:]
    print("| Pin | Signal |")
    print("|---|---|")
    for c, name in enumerate(cols):
        for n in range(1, rows + 1):
            if n in seen:
                print(f"| {name}{n} | {seen[n][c]} |")
    missing = [n for n in range(1, rows + 1) if n not in seen]
    print(f"\n{len(seen)} of {rows} rows found ({len(seen) * len(cols)} pins); missing rows: {missing or 'none'}")
    if missing:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
