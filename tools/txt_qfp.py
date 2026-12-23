#!/usr/bin/env python3
# txt_qfp.py - a QFP pin table from a data sheet's TEXT, where the package
# drawing survives as runs of pin numbers and runs of pin names, one per
# line, but the text does not say which run of names goes with which run
# of numbers.
#
#   txt_qfp.py FILE --pins N --names A-B [--names ...] --numbers A-B [...]
#              [--check NAME=PIN ...] [--table]
#
# A-B are line numbers of FILE (1-based, inclusive). A names run is every
# non-blank line in its range; a numbers run must be consecutive integers
# (ascending or descending), one per non-blank line. Each names run is
# paired with a numbers run of the same length; where several pairings
# are possible, the one that agrees with the most --check readings is
# taken, and it must be the only one with that score. The checks are
# readings of a second part of the document (a pin description table);
# every disagreement with the chosen pairing is printed, and does not
# change it. Every pin 1..N must be found exactly once, or the exit
# status is 1.
#
# Nothing is repaired: a name is printed as the text has it.
#
# SPDX-License-Identifier: GPL-2.0-or-later
import argparse
import itertools
import sys


def rng(s):
    a, b = s.split('-')
    return int(a), int(b)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('file')
    ap.add_argument('--pins', type=int, required=True)
    ap.add_argument('--names', action='append', type=rng, default=[])
    ap.add_argument('--numbers', action='append', type=rng, default=[])
    ap.add_argument('--check', action='append', default=[])
    ap.add_argument('--table', action='store_true')
    o = ap.parse_args()
    lines = open(o.file, encoding='utf-8', errors='replace').read().split('\n')

    def run(r):
        return [l.strip() for l in lines[r[0] - 1:r[1]] if l.strip()]

    names = [run(r) for r in o.names]
    nums = []
    for r in o.numbers:
        v = [int(x) for x in run(r)]
        d = v[1] - v[0]
        if d not in (1, -1) or any(v[i + 1] - v[i] != d for i in range(len(v) - 1)):
            sys.exit('numbers %d-%d are not a consecutive run' % r)
        nums.append(v)
    if len(names) != len(nums):
        sys.exit('%d names runs, %d numbers runs' % (len(names), len(nums)))
    checks = []
    for c in o.check:
        n, p = c.rsplit('=', 1)
        checks.append((n, int(p)))

    best = None
    scores = []
    for perm in itertools.permutations(range(len(nums))):
        if any(len(names[i]) != len(nums[perm[i]]) for i in range(len(names))):
            continue
        pin = {}
        for i, j in enumerate(perm):
            for n, p in zip(names[i], nums[j]):
                pin.setdefault(p, []).append(n)
        score = sum(1 for n, p in checks if n in pin.get(p, []))
        scores.append(score)
        if best is None or score > best[0]:
            best = (score, perm, pin)
    if best is None:
        sys.exit('no pairing of runs with equal lengths')
    if scores.count(best[0]) != 1:
        sys.exit('%d pairings agree with %d checks: ambiguous' % (scores.count(best[0]), best[0]))
    score, perm, pin = best
    for i, j in enumerate(perm):
        print('names %d-%d -> pins %d..%d' % (o.names[i] + (nums[j][0], nums[j][-1])))
    bad = 0
    for n, p in checks:
        if n not in pin.get(p, []):
            where = [q for q, v in pin.items() if n in v]
            print('check DISAGREES: %s=%d, the drawing has %s at %s' %
                  (n, p, n, where if where else 'no pin'))
    print('%d of %d checks agree' % (score, len(checks)))
    for p in range(1, o.pins + 1):
        v = pin.get(p, [])
        if len(v) != 1:
            print('pin %d: %s' % (p, v if v else 'missing'))
            bad = 1
    extra = [p for p in pin if p < 1 or p > o.pins]
    if extra:
        print('pins outside 1..%d: %s' % (o.pins, extra))
        bad = 1
    found = sum(1 for p in range(1, o.pins + 1) if len(pin.get(p, [])) == 1)
    if o.table:
        w = max(len(pin[p][0]) for p in pin)
        w = max(w, len('Signal'))
        print('| Pin | %s |' % 'Signal'.ljust(w))
        print('| --- | %s |' % ('-' * w))
        for p in range(1, o.pins + 1):
            if len(pin.get(p, [])) == 1:
                print('| %s | %s |' % (str(p).ljust(3), pin[p][0].ljust(w)))
    print('%d of %d pins found' % (found, o.pins))
    sys.exit(bad)


if __name__ == '__main__':
    main()
