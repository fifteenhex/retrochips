#!/usr/bin/env python3
"""Extract a dual-in-line pin table from a SCANNED drawing that has no text
layer at all, reading every label from its glyphs.

    python3 tools/dip_scan.py <pdf> <page> <y0,y1> <lname_x0,x1> <lnum_x0,x1>
                              <rnum_x0,x1> <rname_x0,x1> <pins> [--read-as RAW=NAME ...]

All coordinates are PDF points on the page. The four x ranges are strips
of the drawing: the names left of the package, the pin numbers inside its
left edge, the numbers inside its right edge, the names right of it.
Each strip must hold only its labels (not the package outline or the pin
stubs); <y0,y1> bounds every strip.

How the labels are read, with no OCR engine and nothing learned from the
document itself:

1. The page is rendered at 400 dpi and thresholded. In each strip the
   rows of ink are found by horizontal projection. A row much thinner
   than a text row, lying just above one, is an OVERBAR: its horizontal
   extent is compared with the glyphs below it and the glyphs it spans
   are reported, so active-low names are read from the picture rather
   than assumed. A bar over the whole label is written as a leading '/'
   (the repository's spelling of active low); a bar over part of one
   (the W of R/W) is reported in the notes only.
2. Reference glyphs are drawn by PyMuPDF from its built-in Helvetica
   ('helv') -- the A-Z, 0-9 and '/' a pin name uses, digits only in a
   number strip -- rendered and cropped the same way.
3. A text row is cut into glyphs by choosing the cuts that score best
   together (cuts at blank columns and, inside a wide run of ink, at
   columns of least ink). A glyph's score is its correlation with the
   reference resized to the same grid, less a penalty for a different
   aspect ratio. A blob under a third of the row's height is a dot (the
   pin 1 mark) and is dropped, and reported.
4. A name and a number are paired by row centre.

Every glyph read with a low score, or with a runner-up close behind, is
printed with both candidates. A garbled reading is corrected only by
--read-as RAW=NAME, decided by looking at the rendering; each is printed
and one that matches nothing is an error. The exit status is 1 if any
number in 1..pins is missing or doubled, a number has no name, a name is
found twice, or a --read-as was unused.

Needs PyMuPDF and numpy. Run with `python3 -P` from outside the
directory the PDF is in (PyMuPDF is a user-site package here, so not -I).

SPDX-License-Identifier: GPL-2.0-or-later
"""
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402
import numpy as np  # noqa: E402

DPI = 400
S = DPI / 72.0
GW, GH = 16, 22
LOW = 0.70
CLOSE = 0.04
BIAS = 0.62          # a piece must score above this to be worth a cut
LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/"
DIGITS = "0123456789"


def runs(profile, mingap=1):
    out, start, gap, end = [], None, 0, 0
    for i, v in enumerate(profile):
        if v > 0:
            if start is None:
                start = i
            gap, end = 0, i + 1
        elif start is not None:
            gap += 1
            if gap >= mingap:
                out.append((start, end))
                start = None
    if start is not None:
        out.append((start, end))
    return out


def crop(a):
    ys = np.nonzero(a.any(1))[0]
    xs = np.nonzero(a.any(0))[0]
    if len(ys) == 0:
        return a[:0, :0]
    return a[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]


def grid(a):
    """Area-resample a boolean glyph to GH x GW floats. A glyph narrower
    than half its height is centred in a box that wide first, so a
    vertical bar keeps its shape instead of filling the grid."""
    h, w = a.shape
    if w < h // 2:
        pad = h // 2 - w
        a = np.pad(a, ((0, 0), (pad // 2, pad - pad // 2)))
        h, w = a.shape
    f = a.astype(np.float32)
    yi = (np.arange(GH + 1) * h / GH).astype(int)
    xi = (np.arange(GW + 1) * w / GW).astype(int)
    g = np.zeros((GH, GW), np.float32)
    for j in range(GH):
        y0, y1 = yi[j], max(yi[j + 1], yi[j] + 1)
        for i in range(GW):
            x0, x1 = xi[i], max(xi[i + 1], xi[i] + 1)
            g[j, i] = f[y0:y1, x0:x1].mean()
    g -= g.mean()
    n = np.linalg.norm(g)
    return g / n if n else g


def references():
    """{char: [(grid, aspect, height / cap height), ...]}, one entry per
    font: Helvetica and Helvetica-Bold, as the scan's stroke weight lies
    between them."""
    out = {c: [] for c in LETTERS}
    for font in ("helv", "hebo"):
        doc = fitz.open()
        page = doc.new_page(width=60 * len(LETTERS), height=80)
        for i, c in enumerate(LETTERS):
            page.insert_text((10 + 60 * i, 50), c, fontname=font, fontsize=36)
        pm = page.get_pixmap(dpi=200, colorspace=fitz.csGRAY)
        a = np.frombuffer(pm.samples, np.uint8).reshape(pm.height, pm.width) < 128
        k = 200 / 72.0
        refs = {}
        for i, c in enumerate(LETTERS):
            g = crop(a[:, int((5 + 60 * i) * k):int((65 + 60 * i) * k)])
            refs[c] = (grid(g), g.shape[1] / g.shape[0], g.shape[0])
        capref = refs["H"][2]
        for c, (g, asp, h) in refs.items():
            out[c].append((g, asp, h / capref))
    return out


def score(piece, cap, refs, alphabet):
    g = crop(piece)
    if g.size == 0:
        return []
    asp = g.shape[1] / g.shape[0]
    hr = g.shape[0] / cap
    gg = grid(g)
    out = []
    for c in alphabet:
        best = -9.0
        for r, rasp, rh in refs[c]:
            s = float((gg * r).sum())
            s -= 0.35 * abs(np.log(max(asp, 0.05) / max(rasp, 0.05)))
            s -= 0.5 * abs(hr - rh) if hr < 0.9 * rh or hr > 1.1 * rh else 0
            best = max(best, s)
        out.append((best, c))
    out.sort(reverse=True)
    return out


def read_row(a, refs, alphabet):
    """a: boolean rows x cols of one text row. Returns (text, glyphs, notes)
    where glyphs is a list of (x0, x1) in row pixels."""
    h = a.shape[0]
    col = a.sum(0)
    blobs = runs(col, 1)
    notes = []
    # drop dots: blobs whose ink is short
    keep = []
    for x0, x1 in blobs:
        g = crop(a[:, x0:x1])
        if g.shape[0] < 0.55 * h:
            notes.append(f"dot of {x1 - x0} px dropped")
            continue
        keep.append((x0, x1))
    cap = max(crop(a[:, x0:x1]).shape[0] for x0, x1 in keep) if keep else h
    # candidate cuts: blob edges, plus least-ink columns inside wide blobs
    pieces = []
    for x0, x1 in keep:
        # candidate cuts inside a blob wide enough to be several glyphs
        cuts = [x0]
        if x1 - x0 > 1.05 * cap:
            inner = col[x0:x1]
            lim = np.percentile(inner, 35)
            for x in range(x0 + 2, x1 - 2):
                if col[x] <= col[x - 1] and col[x] <= col[x + 1] and col[x] <= lim:
                    cuts.append(x)
        cuts.append(x1)
        n = len(cuts)
        best = [(-1e9, None, None)] * n
        best[0] = (0.0, None, None)
        for j in range(1, n):
            for i in range(j):
                if best[i][0] <= -1e9 or cuts[j] - cuts[i] > 1.6 * cap:
                    continue
                sc = score(a[:, cuts[i]:cuts[j]], cap, refs, alphabet)
                if not sc:
                    continue
                v = best[i][0] + sc[0][0] - BIAS
                if v > best[j][0]:
                    best[j] = (v, i, sc)
        j, mine = n - 1, []
        while j > 0:
            _, i, sc = best[j]
            if i is None:
                return None, [], notes + ["no reading"]
            mine.append((cuts[i], cuts[j], sc))
            j = i
        pieces += reversed(mine)
    text = "".join(sc[0][1] for _, _, sc in pieces)
    for x0, x1, sc in pieces:
        (s1, c1), (s2, c2) = sc[0], sc[1]
        if s1 < LOW or s1 - s2 < CLOSE:
            notes.append(f"glyph {c1!r} scored {s1:.2f} (runner-up {c2!r} {s2:.2f})")
    return text, [(x0, x1) for x0, x1, _ in pieces], notes


def strip_rows(img, x0, x1, y0, y1):
    """Rows of a strip: list of (top, bottom, bars) in page pixels, where
    bars are (x0, x1) overbar extents found just above the row."""
    a = img[y0:y1, x0:x1]
    bands = runs(a.sum(1), 2)
    if not bands:
        return []
    heights = sorted(b1 - b0 for b0, b1 in bands)
    text_h = heights[len(heights) // 2]
    out, pending = [], []
    for b0, b1 in bands:
        if b1 - b0 < 0.3 * text_h:
            pending.append((b0, b1))
            continue
        bars = []
        for p0, p1 in pending:
            if b0 - p1 < 0.6 * text_h:
                cols = np.nonzero(a[p0:p1].any(0))[0]
                bars.append((x0 + cols[0], x0 + cols[-1] + 1))
        pending = []
        if b1 - b0 > 1.15 * text_h:
            # a band taller than a text row: an overbar joined to the row
            # by a glyph that reaches up to it (the slash of R/W). Its rows
            # are the top ones that hold a run of ink at least a third of
            # a row high in length; they are erased once recorded.
            r, span = b0, None
            while r < b0 + 0.35 * text_h:
                lo, hi = longest_run(a[r])
                if hi - lo < text_h / 3:
                    break
                span = (lo, hi) if span is None else (min(span[0], lo), max(span[1], hi))
                a[r, lo:hi] = False
                r += 1
            if span is not None:
                bars.append((x0 + span[0], x0 + span[1]))
                rows = np.nonzero(a[b0:b1].any(1))[0]
                b0, b1 = b0 + rows[0], b0 + rows[-1] + 1
        out.append((y0 + b0, y0 + b1, bars))
    return out


def longest_run(row):
    best, start = (0, 0), None
    for i, v in enumerate(list(row) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    return best


def main():
    read_as = {}
    args = []
    i = 1
    while i < len(sys.argv):
        if sys.argv[i] == "--read-as":
            raw, _, name = sys.argv[i + 1].partition("=")
            read_as[raw] = name
            i += 2
            continue
        args.append(sys.argv[i])
        i += 1
    if len(args) != 8:
        sys.exit(__doc__)
    pdf, page = args[0], int(args[1])
    ys = [float(v) for v in args[2].split(",")]
    strips = [[float(v) for v in a.split(",")] for a in args[3:7]]
    npins = int(args[7])
    p = fitz.open(pdf)[page - 1]
    pm = p.get_pixmap(dpi=DPI, colorspace=fitz.csGRAY)
    img = np.frombuffer(pm.samples, np.uint8).reshape(pm.height, pm.width) < 128
    refs = references()
    px = lambda v: int(round(v * S))
    y0, y1 = px(ys[0]), px(ys[1])
    side_rows = []
    for k, (sx0, sx1) in enumerate(strips):
        isnum = k in (1, 2)
        rows = []
        for t, b, bars in strip_rows(img, px(sx0), px(sx1), y0, y1):
            row = img[t:b, px(sx0):px(sx1)]
            text, glyphs, notes = read_row(row, refs, DIGITS if isnum else LETTERS)
            marked = text
            if bars and text:
                cover = []
                for bx0, bx1 in bars:
                    for gi, (g0, g1) in enumerate(glyphs):
                        gx0, gx1 = px(sx0) + g0, px(sx0) + g1
                        ov = min(bx1, gx1) - max(bx0, gx0)
                        if ov > 0.5 * (gx1 - gx0):
                            cover.append(gi)
                if cover:
                    c0, c1 = min(cover), max(cover)
                    if c0 == 0 and c1 == len(text) - 1:
                        marked = "/" + text
                    notes.append(f"overbar over {text[c0:c1 + 1]!r}")
            rows.append(((t + b) / 2 / S, text, marked, notes))
        side_rows.append(rows)
    pins, rc = {}, 0
    used = set()
    for names, nums, side in ((side_rows[0], side_rows[1], "L"), (side_rows[3], side_rows[2], "R")):
        for yc, ntext, _, nnotes in nums:
            for n in nnotes:
                print(f"  number {ntext!r} at y {yc:.1f}: {n}")
            if not ntext or not ntext.isdigit():
                print(f"  number unreadable at y {yc:.1f} ({side})")
                rc = 1
                continue
            num = int(ntext)
            cands = [r for r in names if abs(r[0] - yc) < 4]
            if not cands:
                print(f"  pin {num:2d}: NO NAME FOUND")
                rc = 1
                continue
            _, raw, marked, notes = min(cands, key=lambda r: abs(r[0] - yc))
            notes = list(notes)
            name = marked
            if marked in read_as:
                name = read_as[marked]
                used.add(marked)
                notes.append(f"read as {name!r} from the rendering (--read-as)")
            if num in pins:
                print(f"  pin {num:2d}: CONFLICT {pins[num][0]} / {name}")
                rc = 1
            pins[num] = (name, marked, notes)
    for r in read_as:
        if r not in used:
            print(f"  --read-as {r!r} matched nothing")
            rc = 1
    missing = [q for q in range(1, npins + 1) if q not in pins]
    extra = [q for q in pins if not 1 <= q <= npins]
    print("| Pin | Signal | Read as |")
    print("|-----|--------|---------|")
    for q in sorted(pins):
        name, raw, notes = pins[q]
        print(f"| {q} | {name} | `{raw}`" + (f" ({'; '.join(notes)})" if notes else "") + " |")
    print(f"\n{len(pins)} of {npins} pins found; missing: {missing or 'none'};"
          f" out of range: {extra or 'none'}")
    names = [v[0] for v in pins.values()]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        print("DUPLICATE NAMES:", dup)
        rc = 1
    if missing or extra:
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
