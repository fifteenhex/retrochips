#!/usr/bin/env bash
# The CL-GD5446's 208-pin PQFP: Tables 1-1 to 1-8 of the Preliminary Data
# Book v2.0 (pages 8-17 of the PDF; doc/gd5446.md "Pin table"). Each table
# lists a pin as number, type and name, but the name column moves from
# table to table and the pages are mirrored, so pin_list.py runs once per
# table region (page, y range) with that region's columns. Tables 1-4,
# 1-5 and 1-9 repeat pins under their alternative functions and are not
# used. The rows are merged below; what the text layer does not give is
# reported, not invented, and the four OCR repairs are printed.
# SPDX-License-Identifier: GPL-2.0-or-later
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
PDF=/workspace/files/rtg-refs/CL-GD5446_Preliminary_Data_Book_199611.pdf
[ -r "$PDF" ] || PDF=/tmp/rtg-refs/CL-GD5446_Preliminary_Data_Book_199611.pdf
T=tools/pin_list.py
OUT=$(mktemp)
trap 'rm -f "$OUT"' EXIT
run() { (cd /tmp && python3 "$OLDPWD/$T" "$PDF" "$@" 2>/dev/null) | grep -E '^\| *[0-9]+ \|' >> "$OUT"; }
#   page npins name_x      num_x   y range
run 8  208 325,345 50,65            # 1-1 Host Interface
run 9  208 365,385 85,100           # 1-1 cont.
run 10 208 325,345 50,65  100,417   # 1-1 cont.
run 10 208 390,410 50,65  417,800   # 1-2 Video Interface
run 11 208 425,450 85,100 100,479   # 1-2 cont.
run 11 208 515,530 85,110 479,800   # 1-3 Display Memory Interface
run 12 208 483,500 58,72            # 1-3 cont.
run 13 208 517,535 95,108           # 1-3 cont.
run 14 208 465,500 58,80  100,455   # 1-3 cont. (MD7-MD0 share their cell with BIOSD7-0)
run 16 208 390,405 60,80  284,497   # 1-6 Miscellaneous Pins
run 16 208 480,495 60,80  497,800   # 1-7 Clock Synthesizer Interface
run 17 208 255,275 100,120          # 1-8 Power and Ground
python3 -I - "$OUT" <<'PY'
import sys, re, collections
pins = collections.OrderedDict()
dups = []
for line in open(sys.argv[1]):
    f = [x.strip() for x in line.split('|')]
    n, name = int(f[1]), f[2]
    if n in pins:
        dups.append((n, pins[n], name)); continue     # a later table's alternative function
    pins[n] = name
# OCR of the scan: O for 0, ? for 7, a footnote letter glued to a name,
# and the MD7-MD0 cells that carry their BIOSD alias. Each repair printed.
fixes = {'AD?': 'AD7', 'MA?': 'MA7', 'PO': 'P0', 'BIOSAO': 'BIOSA0', 'RASO#': 'RAS0#', 'CASO#': 'CAS0#',
         'PIXDO': 'PIXD0', 'MCLKa': 'MCLK', 'MDO/BIOSDQd': 'MD0', 'VGLKVDD': 'VCLKVDD', 'VGLKVSS': 'VCLKVSS',
         'MGLKVDD': 'MCLKVDD', 'MGLKVSS': 'MCLKVSS', 'DAGVDD': 'DACVDD', 'DAGVSS': 'DACVSS', 'TROY#': 'TRDY#', 'MAS': 'MA8', 'osc': 'OSC', 'C/BE#O': 'C/BE#0', 'ADS': 'AD8', 'ADO': 'AD0', 'MAO': 'MA0'}
for n, name in list(pins.items()):
    new = fixes.get(name, name)
    m = re.match(r'^(MD\d)/BIOSD\dd?$', new)
    if m: new = m.group(1)
    if new != name:
        print('repair pin %d: %r -> %r' % (n, name, new)); pins[n] = new
missing = [n for n in range(1, 209) if n not in pins]
print('| Pin | Name |'); print('| --- | ---- |')
for n in sorted(pins): print('| %3d | %-8s |' % (n, pins[n]))
print('%d of 208 pins found; missing: %s' % (len(pins), missing or 'none'))
if dups: print('also listed under another function (Table 1-2 pixel bus extension):', dups)
sys.exit(1 if missing else 0)
PY
