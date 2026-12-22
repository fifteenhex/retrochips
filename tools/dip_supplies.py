#!/usr/bin/env python3
"""Run tools/dip_ocr.py, allowing named supply pins to appear more than once.

    python3 tools/dip_supplies.py VSS[,VCC...] <dip_ocr.py arguments...>

dip_ocr.py fails a table in which a name appears twice, which is right
for signals and wrong for a package with two ground pins (the Am7990's
VSS on pins 1 and 24). This runs it unchanged, prints its output as it
is, and then judges the result again: every other failure dip_ocr.py
reports (a pin missing, out of range, without a name, or read twice)
still fails, and a duplicate name fails unless it is one of the supply
names given. What was allowed is printed.

Needs PyMuPDF (through dip_ocr.py). Run with plain `python3` from outside
the directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import ast
import os
import re
import subprocess
import sys


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    allowed = set(sys.argv[1].split(","))
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dip_ocr.py")
    r = subprocess.run([sys.executable, tool] + sys.argv[2:], capture_output=True, text=True)
    out = r.stdout
    sys.stdout.write(out)
    sys.stderr.write(r.stderr)
    rc = 0
    if "NO NAME FOUND" in out or "CONFLICT" in out:
        rc = 1
    m = re.search(r"(\d+) of (\d+) pins found; missing: (.*?); out of range: (.*)$", out, re.M)
    if not m or m.group(3) != "none" or m.group(4) != "none":
        rc = 1
    d = re.search(r"^DUPLICATE NAMES: (.*)$", out, re.M)
    if d:
        dups = set(ast.literal_eval(d.group(1)))
        bad = sorted(dups - allowed)
        if bad:
            print("duplicate names that are not supplies:", bad)
            rc = 1
        else:
            print("duplicate names allowed as supplies:", sorted(dups))
    elif r.returncode != 0 and rc == 0:
        rc = r.returncode
    print("dip_supplies:", "table complete" if rc == 0 else "TABLE INCOMPLETE")
    sys.exit(rc)


if __name__ == "__main__":
    main()
