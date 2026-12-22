#!/usr/bin/env python3
"""Extract a quad package's pin table from a drawing that prints a pin
NUMBER beside only some of the pins (every other one, say), reading every
label from its glyphs.

    python3 tools/qfp_seq.py <pdf> <page> <npins> <names-train> SIDE... [--read-as RAW=NAME ...]

    <names-train> = box[;box...], each box x0,y0,x1,y1: text-layer words
                    inside are the training samples for the glyph reader
    SIDE = <h|v>:<names box>:<numbers box>:<step>[:<slots>]
           h: labels in rows (a left or right side), read top to bottom
           v: labels in columns, printed rotated (a top or bottom side),
              read left to right
           step: +1 or -1, how the pin number changes from one label to
              the next in that reading order
           slots: optional; the names box holds exactly this many labels
              at an even pitch. The box is divided into that many slots
              and every piece of ink goes to the slot its centre is in,
              instead of cutting the labels apart where the ink has gaps
              (needed where subscripted labels touch: the QFP's VDD/VSS
              rows). The box must then run from half a pitch before the
              first label to half a pitch after the last; the printed
              numbers check that it does, as below.

The 53C90's 68-pin PLCC drawing (figure 2 of the 1991 53C90A/B data sheet)
labels every pin but numbers only every other one, and its text layer has
the left and right sides' labels but nothing for the top and bottom,
whose labels are printed rotated. tools/qfp_glyphs.py reads every label
from its glyphs, but pairs each with the number beside it and so drops the
unnumbered half. This tool reads the labels the same way (it imports
qfp_glyphs and uses its trained reader unchanged) and numbers them by
POSITION, with the printed numbers as the check:

1. Each side's labels are cut out and read in order (qfp_glyphs.items and
   read_label; the training, relabellings and the low-score notes are
   qfp_glyphs').
2. The printed pin numbers are taken from the page's text layer: every
   all-digit word inside the side's numbers box. Each is paired with the
   label whose centre is nearest (row centre for h, column centre for v),
   within half the label pitch; a number with no label that near is an
   error.
3. Every paired number gives the side a base: number - step x index
   (mod npins). ALL of a side's numbers must give the same base, so each
   printed number checks every other; one that disagrees is printed and
   is an error, and so is a side with fewer than two numbers.
4. Each label is numbered base + step x index; the table is printed with
   how each number was obtained ("printed" or "between printed").

--read-as RAW=NAME is an explicit reading of a garbled label, decided by
looking at the rendering; it is applied after the glyph reading and every
use is printed. The exit status is 1 if a number is missing, doubled or
out of range, if any side's numbers disagree, or if a printed number has
no label beside it.

Needs PyMuPDF and numpy. Run with plain `python3` (not -I) from outside
the directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import sys
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitz  # noqa: E402
import numpy as np  # noqa: E402
import qfp_glyphs as qg  # noqa: E402


def slot_items(ink, box, orient, n):
    """The box as n even slots along the reading direction; each slot's
    label is the ink whose 8-connected pieces have their centre in it."""
    S = qg.S
    x0, y0, x1, y1 = [int(round(v * S)) for v in box]
    sub = ink[y0:y1, x0:x1]
    span = (y1 - y0) if orient == "h" else (x1 - x0)
    masks = [np.zeros_like(sub) for _ in range(n)]
    for cy0, cy1, cx0, cx1, pix in qg.components(sub):
        c = (cy0 + cy1) / 2 if orient == "h" else (cx0 + cx1) / 2
        k = min(n - 1, max(0, int(c * n / span)))
        for py, px in pix:
            masks[k][py, px] = True
    out = []
    for k, m in enumerate(masks):
        if not m.any():
            print(f"  slot {k}: no ink")
            continue
        a, b = k * span / n, (k + 1) * span / n
        if orient == "h":
            out.append(((y0 + (a + b) / 2) / S, m, (x0 / S, (y0 + a) / S, x1 / S, (y0 + b) / S)))
        else:
            out.append(((x0 + (a + b) / 2) / S, np.rot90(m, k=-1), ((x0 + a) / S, y0 / S, (x0 + b) / S, y1 / S)))
    return out


def main():
    args = [a for a in sys.argv[1:]]
    reads = {}
    while "--read-as" in args:
        i = args.index("--read-as")
        raw, name = args[i + 1].split("=", 1)
        reads[raw] = name
        del args[i:i + 2]
    if len(args) < 5:
        sys.exit(__doc__)
    pdf, page, npins = args[0], int(args[1]), int(args[2])
    ntrain = qg.boxes(args[3])
    sides = []
    for spec in args[4:]:
        f = spec.split(":")
        o, nb, mb, step = f[:4]
        slots = int(f[4]) if len(f) > 4 else 0
        sides.append((o, qg.boxes(nb)[0], qg.boxes(mb)[0], int(step), slots))

    pg = fitz.open(pdf)[page - 1]
    pix = pg.get_pixmap(dpi=qg.DPI, colorspace=fitz.csGRAY)
    ink = np.frombuffer(pix.samples, np.uint8).reshape(pix.h, pix.w) < 128
    words = pg.get_text("words")
    log = []
    names = qg.train(ink, words, ntrain, log)
    print("relabelled: '!' as '/', 's' as 'S'; not used: glyphs read as 'l', 't', 'O'")
    print("label classes: " + " ".join(f"{k}:{len(v)}" for k, v in sorted(names.items())))
    for line in log:
        print(line)

    pins, bad, used = {}, 0, set()
    for o, nbox, mbox, step, slots in sides:
        labs = slot_items(ink, nbox, o, slots) if slots else qg.items(ink, nbox, o)
        cs = [it[0] for it in labs]
        pitch = float(np.median(np.diff(cs))) if len(cs) > 1 else 10.0
        nums = []
        for w in words:
            if not w[4].isdigit():
                continue
            cx, cy = (w[0] + w[2]) / 2, (w[1] + w[3]) / 2
            if mbox[0] <= cx <= mbox[2] and mbox[1] <= cy <= mbox[3]:
                nums.append((cy if o == "h" else cx, int(w[4])))
        print(f"side {o} {nbox}: {len(labs)} labels, pitch {pitch:.1f}, "
              f"{len(nums)} printed numbers, step {step:+d}")
        bases = {}
        for c, n in sorted(nums):
            k = int(np.argmin([abs(x - c) for x in cs])) if cs else -1
            if k < 0 or abs(cs[k] - c) > 0.5 * pitch:
                print(f"  number {n} at {c:.1f}: no label beside it")
                bad += 1
                continue
            base = (n - 1 - step * k) % npins
            bases.setdefault(base, []).append((n, k))
            print(f"  number {n} beside label {k} (at {cs[k]:.1f}): first label is pin {base + 1}")
        if len(bases) != 1 or sum(len(v) for v in bases.values()) < 2:
            print(f"  the printed numbers do not agree on one numbering: {bases}")
            bad += 1
            continue
        base = next(iter(bases))
        printed = {k for n, k in bases[base]}
        for k, (c, m, box) in enumerate(labs):
            n = (base + step * k) % npins + 1
            name, notes, _ = qg.read_label(m, names, True)
            raw = name
            if name in reads:
                notes = notes + [f"read as {reads[name]!r} (--read-as {name}={reads[name]})"]
                used.add(name)
                name = reads[name]
            how = "printed" if k in printed else "between printed"
            pins.setdefault(n, []).append((name, raw, qg.text_layer(words, box), how, notes))

    print()
    print("| Pin | Read | Glyphs | Text layer | Number | Notes |")
    for n in sorted(pins):
        for name, raw, tl, how, notes in pins[n]:
            print(f"| {n} | {name} | {raw} | {tl} | {how} | {'; '.join(notes)} |")
    for raw in reads:
        if raw not in used:
            print(f"--read-as {raw}={reads[raw]}: not used")
    missing = [n for n in range(1, npins + 1) if n not in pins]
    dup = [n for n in pins if len(pins[n]) > 1]
    print()
    if missing:
        print(f"missing pins: {missing}")
    if dup:
        print(f"pins found more than once: {dup}")
    found = len([n for n in pins if 1 <= n <= npins])
    print(f"{found} of {npins} pins found")
    sys.exit(1 if missing or dup or bad else 0)


if __name__ == "__main__":
    main()
