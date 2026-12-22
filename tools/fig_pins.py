#!/usr/bin/env python3
"""Extract a pin table from a block diagram whose signals are labelled
"name number" or "number name" (a data sheet's expanded block diagram).

    python3 tools/fig_pins.py <pdf> <page> <npins> <x0,y0,x1,y1> [RAW=NAME ...]
                              [--dip <page> <y0,y1> <lx0,lx1> <rx0,rx1>]

For a part whose package drawing is damaged on the text layer but whose
block diagram carries every pin number beside its signal. Words inside
the rectangle are grouped into rows (vertical centres within 2 points)
and each row into runs (a horizontal gap of more than 12 points starts
a new run). Tokens without a letter or a digit (the arrows and leader
lines) are dropped. A run whose last token is a number is "name
number"; a run whose first token is a number is "number name"; a run
reading "name=Pin N" is a supply. Any other run is a label of the
diagram, not a pin, and is ignored.

The OCR's misreadings are repaired only by the RAW=NAME pairs on the
command line, matched against a single token or a whole run's name. A
token in which the OCR glued the name to the number ("D121") is split
by a pair whose NAME is "name/number" ("D121=D1/21"). Every repair is
printed, and a pair that matches nothing is an error.

--dip reads the package drawing as a second, independent witness of
the numbering. Its text layer has the names but not the numbers; each
name's pin number is worked out from its row position, the topmost and
bottommost rows of each column being taken as pins 1 and npins/2 (left)
and npins and npins/2+1 (right). A name off the row grid by more than a
third of the pitch is reported (a scanned text layer is not evenly
spaced; a third still leaves no doubt which row). The drawing's names
are printed beside the diagram's for the reader to compare against the
rendering; names the text layer lacks are listed.

A pin found twice or not at all, a number out of range or a repeated
name makes the exit status 1.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re
import statistics
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

SUPPLY = re.compile(r"^(?P<name>[A-Za-z]+)\s*=\s*Pin\s*(?P<n>\d+)$")


def rows(words, gap=12.0):
    """Group words into rows by vertical centre, then into runs by x gap."""
    words = sorted(words, key=lambda w: ((w[1] + w[3]) / 2, w[0]))
    out = []
    for w in words:
        yc = (w[1] + w[3]) / 2
        if out and abs(out[-1][0] - yc) <= 2.0:
            out[-1][1].append(w)
        else:
            out.append([yc, [w]])
    runs = []
    for yc, ws in out:
        ws.sort(key=lambda w: w[0])
        cur = [ws[0]]
        for w in ws[1:]:
            if w[0] - cur[-1][2] > gap:
                runs.append((yc, cur))
                cur = [w]
            else:
                cur.append(w)
        runs.append((yc, cur))
    return runs


def main():
    args = sys.argv[1:]
    dip = None
    if "--dip" in args:
        i = args.index("--dip")
        dip = args[i + 1:i + 5]
        args = args[:i] + args[i + 5:]
    if len(args) < 4:
        sys.exit(__doc__)
    pdf, page, npins = args[0], int(args[1]), int(args[2])
    x0, y0, x1, y1 = map(float, args[3].split(","))
    fixes = dict(a.split("=", 1) for a in args[4:])
    used = set()
    probs = []
    doc = fitz.open(pdf)
    words = [w for w in doc[page - 1].get_text("words")
             if x0 <= w[0] <= x1 and y0 <= w[1] <= y1]

    pins = {}       # number -> list of (name, raw, notes)
    for _, run in rows(words):
        toks, notes = [], []
        for w in run:
            t = w[4]
            if not re.search(r"[A-Za-z0-9]", t):
                continue
            if t in fixes:
                used.add(t)
                rep = fixes[t]
                notes.append(f"{t!r} read as {rep!r}")
                toks.extend(rep.split("/") if "/" in rep and
                            re.fullmatch(r".+/\d+", rep) else [rep])
            else:
                toks.append(t)
        if not toks:
            continue
        raw = " ".join(w[4] for w in run if re.search(r"[A-Za-z0-9]", w[4]))
        text = " ".join(toks)
        m = SUPPLY.match(text)
        if m:
            name, num = m.group("name"), int(m.group("n"))
        elif toks[-1].isdigit() and len(toks) > 1:
            name, num = " ".join(toks[:-1]), int(toks[-1])
        elif toks[0].isdigit() and len(toks) > 1:
            name, num = " ".join(toks[1:]), int(toks[0])
        else:
            continue
        if name in fixes:
            used.add(name)
            notes.append(f"{name!r} read as {fixes[name]!r}")
            name = fixes[name]
        if not 1 <= num <= npins:
            probs.append(f"{raw!r}: pin {num} out of range")
            continue
        pins.setdefault(num, []).append((name, raw, notes))

    witness = {}
    if dip:
        dpage = int(dip[0])
        dy0, dy1 = map(float, dip[1].split(","))
        half = npins // 2
        dwords = doc[dpage - 1].get_text("words")
        for side, xr in (("left", dip[2]), ("right", dip[3])):
            cx0, cx1 = map(float, xr.split(","))
            col = [w for w in dwords if cx0 <= w[0] <= cx1 and dy0 <= w[1] <= dy1]
            rws = [(yc, " ".join(w[4] for w in run)) for yc, run in rows(col, 6.0)]
            if len(rws) < 2:
                probs.append(f"drawing {side}: fewer than two rows")
                continue
            top, bot = rws[0][0], rws[-1][0]
            pitch = (bot - top) / (half - 1)
            gaps = [b[0] - a[0] for a, b in zip(rws, rws[1:])]
            print(f"drawing {side}: {len(rws)} rows, pitch {pitch:.2f} pt "
                  f"(median gap {statistics.median(gaps):.2f})")
            for yc, text in rws:
                k = (yc - top) / pitch
                if abs(k - round(k)) > 0.33:
                    probs.append(f"drawing {side}: {text!r} is off the row grid ({k:.2f})")
                n = round(k) + 1 if side == "left" else npins - round(k)
                if n in witness:
                    probs.append(f"drawing: {text!r} and {witness[n]!r} both at pin {n}")
                witness[n] = text

    print("| Pin | Signal | Read as | Drawing |")
    print("|-----|--------|---------|---------|")
    names = []
    for n in sorted(pins):
        for name, raw, notes in pins[n]:
            names.append(name)
            note = f" (repaired: {'; '.join(notes)})" if notes else ""
            wit = f"`{witness[n]}`" if n in witness else ("absent" if dip else "")
            print(f"| {n} | {name} | `{raw}`{note} | {wit} |")
    for raw in fixes:
        if raw not in used:
            probs.append(f"repair {raw}={fixes[raw]} matched nothing")
    doubled = [n for n in pins if len(pins[n]) > 1]
    missing = [n for n in range(1, npins + 1) if n not in pins]
    if doubled:
        probs.append(f"pins found more than once: {doubled}")
    dup = sorted({x for x in names if names.count(x) > 1 and x != "NC"})
    if dup:
        probs.append(f"duplicate names: {dup}")
    if dip:
        lack = [n for n in range(1, npins + 1) if n not in witness]
        print(f"\ndrawing: {len(witness)} of {npins} names on its text layer; "
              f"absent at pins {lack or 'none'}")
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'}")
    for p in probs:
        print("PROBLEM:", p)
    sys.exit(1 if probs or missing else 0)


if __name__ == "__main__":
    main()
