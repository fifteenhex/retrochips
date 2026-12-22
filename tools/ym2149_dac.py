#!/usr/bin/env python3
"""Digitise the D/A converter curve, Fig. 1 of the Yamaha YM2149 data sheet.

    python3 tools/ym2149_dac.py <YM2149_199209.pdf>

Fig. 1 (page 8) draws the converter's output for one pattern of a
triangle envelope: 32 levels down (31..0) and 32 up (0..31), as equal-width
steps between the y axis and the right-hand riser. Its axis labels are
only partly legible in the scan, so this reads the staircase itself: the
page is rendered at 400 dpi in grey, and for each of the 64 steps the
curve's height (the lowest pixel darker than THR in a column, above the
x axis) is taken at three points across the step and the median kept.
Heights are printed as a fraction of the top step, next to
2^((e - 31) / 4) (1.5 dB a level) for comparison.

Only the left (decay) half is printed. Read on the same grid, the right
(attack) half comes out one level late at every step (its last step
reads .835, the level-30 height): the drawing's attack half is not on
equal steps from the axis, so it is not used.

The geometry (the crop, the axis column, the right-hand riser, the x axis
row) was measured on this scan and is fixed below; a different scan
needs new numbers. A step whose columns have no dark pixel is printed as
"none", not guessed.

Needs PyMuPDF. Run with plain `python3` (not -I) from outside the
directory the PDF is in.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import sys
import warnings

warnings.filterwarnings("ignore")
import fitz  # noqa: E402

PAGE = 8                     # printed and PDF page
CROP = (0.10, 0.50, 0.55, 0.92)  # fractions of the page: x0, y0, x1, y1
DPI = 400
THR = 245                    # grey level counted as ink (the scan is faint)
X_AXIS_COL, X_RISER = 449, 1372  # y axis and the final riser, pixels
Y_TOP, Y_BASE = 150, 1368    # search from Y_TOP down to the x axis row


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    d = fitz.open(sys.argv[1])
    p = d[PAGE - 1]
    r = p.rect
    clip = fitz.Rect(r.width * CROP[0], r.height * CROP[1], r.width * CROP[2], r.height * CROP[3])
    pm = p.get_pixmap(dpi=DPI, clip=clip, colorspace=fitz.csGRAY)
    w, s = pm.width, pm.samples

    def curve(x):
        ys = [y for y in range(Y_TOP, Y_BASE + 2) if s[y * w + x] < THR]
        return max(ys) if ys else None

    step = (X_RISER - X_AXIS_COL) / 64
    rows = []
    for k in range(32):
        ys = [curve(int(X_AXIS_COL + step * k + step * f)) for f in (0.35, 0.5, 0.65)]
        ys = sorted(y for y in ys if y is not None)
        e = 31 - k
        rows.append((k, e, ys[len(ys) // 2] if ys else None))
    tops = [y for k, e, y in rows if e == 31 and y is not None]
    if not tops:
        sys.exit("no curve found at level 31: the geometry does not fit this scan")
    top = min(tops)
    print("| step | level | y (px) | fraction of full scale | 2^((e-31)/4) |")
    print("|------|-------|--------|------------------------|--------------|")
    for k, e, y in rows:
        if y is None:
            print(f"| {k:4d} | {e:5d} | none   |                        | {2 ** ((e - 31) / 4):.4f} |")
        else:
            print(f"| {k:4d} | {e:5d} | {y:6d} | {(Y_BASE - y) / (Y_BASE - top):22.4f} | {2 ** ((e - 31) / 4):12.4f} |")


if __name__ == "__main__":
    main()
