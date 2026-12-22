#!/usr/bin/env python3
"""Extract a quad flat pack pin table from a scanned package drawing,
reading every label from its glyphs.

    python3 tools/qfp_glyphs.py <pdf> <page> <npins> <names-train> <numbers-train> SIDE...

    <names-train>, <numbers-train> = box[;box...], each box x0,y0,x1,y1
    SIDE = <h|v>:<names box>:<numbers box>

A scanned drawing's OCR text layer may hold only part of the drawing:
the 53C710's has the left side's names and numbers and the right side's
names, and nothing for the top and bottom, whose labels are printed
rotated. This tool reads EVERY label from the page's own glyphs, so all
four sides are read the same way, and uses the text layer only to learn
what the glyphs look like:

1. The page is rendered at 400 dpi. Every text-layer word inside the
   training boxes is cut from the rendering into as many glyphs as the
   word has characters (at the columns of least ink), and each glyph
   becomes a sample of its character. Two fixed relabellings are made and
   printed: '!' is the OCR's reading of '/', and a lower-case 's' (the
   subscript of VSS) is an 'S'. Glyphs the OCR reads as 'l', 't' or 'O'
   are not used: on this drawing they stand for '1', '/' or '0' as often
   as not.
2. A class whose samples disagree keeps the ones that agree with its
   most typical sample; every sample dropped is printed. That is what
   removes, for instance, a '/' the OCR read as 'I'.
3. Each label in a SIDE's boxes is cut out (`h`: rows; `v`: columns,
   turned upright as text that reads upward) and read by choosing the
   cuts and characters that score best together. A glyph's score is its
   best correlation with a sample of the class, less penalties for a
   different aspect ratio and a different height relative to the label.
   A flat stroke is a hyphen, or an underscore when on the baseline.
4. A label and a pin number are paired by row (h) or column (v) centre.

Every glyph read with a low score, or with a runner-up close behind, is
printed; so is every pin number missing or found twice. Where the text
layer has a word over a label it is printed beside the reading as a
cross-check. The exit status is 1 if any number in 1..npins is missing
or doubled, or a number could not be read.

Needs PyMuPDF and numpy. Run with plain `python3` (not -I) from outside
the directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402
import numpy as np  # noqa: E402

DPI = 400
S = DPI / 72.0
GW, GH = 12, 18
LOW = 0.60
CLOSE = 0.03
SKIP = set("ltO")
FLAT = set("-_")             # found by shape, not learned
RELABEL = {"!": "/", "s": "S"}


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


def bbox(m):
    ys = np.where(m.any(axis=1))[0]
    xs = np.where(m.any(axis=0))[0]
    if len(ys) == 0:
        return None
    return ys[0], ys[-1] + 1, xs[0], xs[-1] + 1


def feat(m, cap, base):
    """Normalised ink grid, aspect, height relative to the label, and how
    far above the label's baseline the glyph sits (all as fractions)."""
    y0, y1, x0, x1 = bbox(m)
    g = m[y0:y1, x0:x1].astype(float)
    h, w = g.shape
    yi = (np.arange(GH + 1) * h / GH).astype(int)
    xi = (np.arange(GW + 1) * w / GW).astype(int)
    c = np.zeros((h + 1, w + 1))
    c[1:, 1:] = g.cumsum(0).cumsum(1)
    out = np.zeros((GH, GW))
    for i in range(GH):
        a0, a1 = yi[i], max(yi[i + 1], yi[i] + 1)
        for j in range(GW):
            b0, b1 = xi[j], max(xi[j + 1], xi[j] + 1)
            out[i, j] = (c[a1, b1] - c[a0, b1] - c[a1, b0] + c[a0, b0]) / ((a1 - a0) * (b1 - b0))
    v = out.flatten()
    v = v - v.mean()
    n = np.linalg.norm(v)
    return (v / n if n else v), w / h, h / cap, (base - y1) / cap


def score(f, s):
    v, a, rh, up = f
    sv, sa, srh, sup = s
    return float(v @ sv) - 0.3 * abs(np.log(a / sa)) - 0.3 * abs(rh - srh)


def label_metrics(m):
    b = bbox(m)
    return b[1] - b[0], b[1]


def cut_points(m):
    """Candidate cut columns: every blank run's middle, and the local
    minima inside a stretch of ink too wide for one glyph (touching
    glyphs); a narrow glyph is never cut."""
    p = m.sum(axis=0)
    w = len(p)
    cap, _ = label_metrics(m)
    cands = {0, w}
    for a, b in runs((p == 0).astype(int)):
        cands.add((a + b) // 2)
    for a, b in runs((p > 0).astype(int)):
        g = m[:, a:b]
        gb = bbox(g)
        if b - a <= 0.8 * (gb[1] - gb[0]):
            continue
        for x in range(a + 1, b - 1):
            if p[x] <= p[x - 1] and p[x] <= p[x + 1] and p[x] < 0.5 * p.max():
                cands.add(x)
    return sorted(cands), p


def split_n(m, n):
    """Cut a word into exactly n glyphs at the columns of least ink."""
    cands, p = cut_points(m)
    cap, _ = label_metrics(m)
    minw = max(2, int(0.12 * cap))
    INF = float("inf")
    C = len(cands)
    best = [[INF] * (n + 1) for _ in range(C)]
    prev = [[None] * (n + 1) for _ in range(C)]
    best[0][0] = 0.0
    for i in range(1, C):
        for k in range(1, n + 1):
            for j in range(i):
                if best[j][k - 1] == INF or cands[i] - cands[j] < minw:
                    continue
                seg = m[:, cands[j]:cands[i]]
                if not seg.any():
                    continue
                cost = best[j][k - 1] + (p[cands[i]] if cands[i] < len(p) else 0)
                if cost < best[i][k]:
                    best[i][k], prev[i][k] = cost, j
    if best[C - 1][n] == INF:
        return None
    out, i, k = [], C - 1, n
    while k > 0:
        j = prev[i][k]
        out.append((cands[j], cands[i]))
        i, k = j, k - 1
    return out[::-1]


def train(ink, words, boxes, log):
    """Samples from the labels in the training boxes (rows), each labelled
    with the text-layer word over it."""
    samples = {}
    for box in boxes:
        for c, m, ibox in items(ink, box, "h"):
            hit = [w for w in words if w[0] < ibox[2] and w[2] > ibox[0] and ibox[1] <= (w[1] + w[3]) / 2 <= ibox[3]]
            if len(hit) != 1:
                continue
            text = hit[0][4]
            b = bbox(m)
            m, _ = take_flats(m[b[0]:b[1], b[2]:b[3]].copy())
            text = "".join(c for c in text if c not in FLAT)
            if bbox(m) is None or not text:
                continue
            b = bbox(m)
            m = m[b[0]:b[1], b[2]:b[3]]
            cuts = split_n(m, len(text))
            if cuts is None:
                log.append(f"  word {text!r}: cannot cut into {len(text)} glyphs, not used")
                continue
            cap, base = label_metrics(m)
            for ch, (a, z) in zip(text, cuts):
                if ch in SKIP:
                    continue
                lab = RELABEL.get(ch, ch)
                g = m[:, a:z]
                if bbox(g) is None:
                    continue
                samples.setdefault(lab, []).append((feat(g, cap, base), text))
    # keep the samples that agree with each class's medoid
    clean = {}
    for ch, lst in samples.items():
        if len(lst) < 3:
            clean[ch] = lst
            continue
        sims = np.array([[float(a[0][0] @ b[0][0]) for b in lst] for a in lst])
        med = int(np.argmax(sims.sum(axis=1)))
        keep = [s for s, k in zip(lst, sims[med]) if k > 0.45]
        for s, k in zip(lst, sims[med]):
            if k <= 0.45:
                log.append(f"  sample of {ch!r} from {s[1]!r} unlike the others ({k:.2f}), dropped")
        clean[ch] = keep
    # a sample more like another class's typical sample than its own
    # class's is moved there (the OCR's 'I' for a '1' or a '/')
    med = {}
    for ch, lst in clean.items():
        if lst:
            sims = np.array([[float(a[0][0] @ b[0][0]) for b in lst] for a in lst])
            med[ch] = lst[int(np.argmax(sims.sum(axis=1)))][0]
    moved = {}
    for ch, lst in clean.items():
        stay = []
        for smp in lst:
            sc = {k: score(smp[0], m) for k, m in med.items()}
            best = max(sc, key=sc.get)
            if best != ch and sc[best] - sc[ch] > 0.05:
                log.append(f"  sample of {ch!r} from {smp[1]!r} is more like {best!r} "
                           f"({sc[best]:.2f} vs {sc[ch]:.2f}), moved")
                moved.setdefault(best, []).append(smp)
            else:
                stay.append(smp)
        clean[ch] = stay
    for ch, lst in moved.items():
        clean.setdefault(ch, []).extend(lst)
    return clean


def classify(f, classes):
    best = []
    for ch, lst in classes.items():
        if lst:
            best.append((max(score(f, s[0]) for s in lst), ch))
    best.sort(reverse=True)
    return best[0][1], best[0][0], best[1][0] if len(best) > 1 else -9


def components(m):
    """8-connected components: list of (y0, y1, x0, x1, pixel list)."""
    lab = np.zeros(m.shape, dtype=int)
    out = []
    ys, xs = np.nonzero(m)
    for y, x in zip(ys, xs):
        if lab[y, x]:
            continue
        lab[y, x] = len(out) + 1
        stack, pix = [(y, x)], []
        while stack:
            cy, cx = stack.pop()
            pix.append((cy, cx))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < m.shape[0] and 0 <= nx < m.shape[1] and m[ny, nx] and not lab[ny, nx]:
                        lab[ny, nx] = len(out) + 1
                        stack.append((ny, nx))
        py = [p[0] for p in pix]
        px = [p[1] for p in pix]
        out.append((min(py), max(py) + 1, min(px), max(px) + 1, pix))
    return out


def take_flats(m):
    """Hyphens and underscores: flat components, taken out of m. Returns
    m and the marks as (x centre, '-' or '_')."""
    cap, base = label_metrics(m)
    flats = []
    for y0, y1, x0, x1, pix in components(m):
        h, w = y1 - y0, x1 - x0
        if h < 0.25 * cap and w > 1.5 * h:
            flats.append(((x0 + x1) / 2, "_" if base - y1 < 0.15 * cap else "-"))
            for py, px in pix:
                m[py, px] = False
    return m, flats


def read_label(m, classes, flat_ok):
    """Best-scoring cut of a label into glyphs; returns text, notes, worst."""
    b = bbox(m)
    m = m[b[0]:b[1], b[2]:b[3]].copy()
    cap, base = label_metrics(m)
    flats = []
    if flat_ok:
        m, flats = take_flats(m)
        if bbox(m) is None:
            return "".join(f[1] for f in flats), [], 1.0
        b2 = bbox(m)
        off = b2[2]
        m = m[:, b2[2]:b2[3]]
        flats = [(x - off, t) for x, t in flats]
    cands, p = cut_points(m)
    C = len(cands)
    best = [(-1e9, None, None)] * C
    best[0] = (0.0, None, None)
    for i in range(1, C):
        for j in range(i):
            if best[j][0] <= -1e9:
                continue
            seg = m[:, cands[j]:cands[i]]
            sb = bbox(seg)
            if sb is None:
                continue
            # a cut may not pass through ink that a blank run separates
            if any((p[cands[j] + 1:cands[i] - 1] == 0)) and (cands[i] - cands[j]) > 1.6 * cap:
                continue
            if (cands[i] - cands[j]) > 1.4 * cap:
                continue
            # a piece cut out of touching ink is at least a third of a
            # glyph wide; only a blank gap delimits a narrower one
            inner = (cands[j] > 0 and p[cands[j]] > 0) or (cands[i] < len(p) and p[cands[i]] > 0)
            if inner and (sb[3] - sb[2]) < 0.25 * cap:
                continue
            ch, sc, sc2 = classify(feat(seg, cap, base), classes)
            tot = best[j][0] + sc - 0.5           # a glyph has to earn its place
            if tot > best[i][0]:
                best[i] = (tot, j, (ch, sc, sc2, (cands[j] + cands[i]) / 2))
    text, notes, worst = "", [], 1.0
    i = C - 1
    path = []
    while i:
        _, j, g = best[i]
        if j is None:
            return "?", ["no reading"], -1
        path.append(g)
        i = j
    glyphs = sorted([(x, ch, sc, sc2) for ch, sc, sc2, x in path] +
                    [(x, t, 1.0, 0.0) for x, t in flats])
    for _, ch, sc, sc2 in glyphs:
        text += ch
        worst = min(worst, sc)
        if sc < LOW:
            notes.append(f"{ch!r} scores only {sc:.2f}")
        elif sc - sc2 < CLOSE:
            notes.append(f"{ch!r} barely ahead ({sc:.2f} vs {sc2:.2f})")
    return text, notes, worst


def items(ink, box, orient):
    x0, y0, x1, y1 = [int(round(v * S)) for v in box]
    sub = ink[y0:y1, x0:x1]
    out = []
    if orient == "h":
        rr = runs(sub.any(axis=1).astype(int), mingap=6)
        hs = sorted(b - a for a, b in rr)
        med = hs[len(hs) // 2] if hs else 1
        split = []
        for a, b in rr:
            n = int(round((b - a) / (med * 1.1)))
            if n > 1:
                # rows that touch: cut where the fewest pixels are
                cuts = split_n(sub[a:b, :].T, n)
                if cuts:
                    print(f"  rows {a / S + y0 / S:.1f}..{b / S + y0 / S:.1f} touch: cut into {n}")
                    split += [(a + c0, a + c1) for c0, c1 in cuts]
                    continue
            split.append((a, b))
        for a, b in split:
            out.append(((y0 + (a + b) / 2) / S, sub[a:b, :],
                        (x0 / S, (y0 + a) / S, x1 / S, (y0 + b) / S)))
    else:
        for a, b in runs(sub.any(axis=0).astype(int), mingap=2):
            out.append(((x0 + (a + b) / 2) / S, np.rot90(sub[:, a:b], k=-1),
                        ((x0 + a) / S, y0 / S, (x0 + b) / S, y1 / S)))
    return out


def text_layer(words, box):
    x0, y0, x1, y1 = box
    cy = (y0 + y1) / 2
    hit = [w for w in words if w[0] < x1 and w[2] > x0 and w[1] < cy < w[3]]
    return " ".join(w[4] for w in sorted(hit, key=lambda w: w[0])) or "-"


def boxes(arg):
    return [[float(v) for v in b.split(",")] for b in arg.split(";")]


def main():
    if len(sys.argv) < 7:
        sys.exit(__doc__)
    pdf, page, npins = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    ntrain, mtrain = boxes(sys.argv[4]), boxes(sys.argv[5])
    sides = []
    for spec in sys.argv[6:]:
        o, nb, mb = spec.split(":")
        sides.append((o, boxes(nb)[0], boxes(mb)[0]))
    pg = fitz.open(pdf)[page - 1]
    pix = pg.get_pixmap(dpi=DPI, colorspace=fitz.csGRAY)
    ink = np.frombuffer(pix.samples, np.uint8).reshape(pix.h, pix.w) < 128
    words = pg.get_text("words")
    log = []
    names = train(ink, words, ntrain, log)
    nums = train(ink, [w for w in words if w[4].isdigit()], mtrain, log)
    print("relabelled: '!' as '/', 's' as 'S'; not used: glyphs read as 'l', 't', 'O'")
    print("label classes: " + " ".join(f"{k}:{len(v)}" for k, v in sorted(names.items())))
    print("digit classes: " + " ".join(f"{k}:{len(v)}" for k, v in sorted(nums.items())))
    for line in log:
        print(line)

    pins, bad = {}, 0
    for o, nbox, mbox in sides:
        labs = items(ink, nbox, o)
        if o == "h":
            # the number beside each label row: the same rows of the
            # number box (numbers touch each other more than labels do)
            nitems = []
            pitch = np.median(np.diff([it[0] for it in labs])) if len(labs) > 1 else 8.0
            for c, m, box in labs:
                y0, y1 = int(round((c - 0.47 * pitch) * S)), int(round((c + 0.47 * pitch) * S))
                x0, x1 = int(round(mbox[0] * S)), int(round(mbox[2] * S))
                sub = ink[y0:y1, x0:x1].copy()
                # only the ink of this row: pieces of the rows above and
                # below that reach into the window are dropped
                mid = (y1 - y0) / 2
                for cy0, cy1, _, _, pix in components(sub):
                    if abs((cy0 + cy1) / 2 - mid) > 0.3 * pitch * S:
                        for py, px in pix:
                            sub[py, px] = False
                if sub.any():
                    nitems.append((c, sub, (mbox[0], box[1], mbox[2], box[3])))
        else:
            nitems = items(ink, mbox, o)
        print(f"side {o} {nbox}: {len(labs)} labels, {len(nitems)} numbers")
        for c, m, box in nitems:
            num, nnotes, _ = read_label(m, nums, False)
            near = min(labs, key=lambda it: abs(it[0] - c)) if labs else None
            if near is None or abs(near[0] - c) > 4 or not num.isdigit():
                print(f"  number {num!r} at {c:.1f}: unread or no label beside it")
                bad += 1
                continue
            name, notes, _ = read_label(near[1], names, True)
            pins.setdefault(int(num), []).append(
                (name, text_layer(words, near[2]), [f"number: {x}" for x in nnotes] + notes))

    print()
    print("| Pin | Read | Text layer | Notes |")
    for n in sorted(pins):
        for name, tl, notes in pins[n]:
            print(f"| {n} | {name} | {tl} | {'; '.join(notes)} |")
    missing = [n for n in range(1, npins + 1) if n not in pins]
    dup = [n for n in pins if len(pins[n]) > 1]
    extra = [n for n in pins if n < 1 or n > npins]
    print()
    if missing:
        print(f"missing pins: {missing}")
    if dup:
        print(f"pins found more than once: {dup}")
    if extra:
        print(f"numbers out of range: {extra}")
    found = len([n for n in pins if 1 <= n <= npins])
    print(f"{found} of {npins} pins found")
    sys.exit(1 if missing or dup or extra or bad else 0)


if __name__ == "__main__":
    main()
