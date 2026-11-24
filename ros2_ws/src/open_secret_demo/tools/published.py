#!/usr/bin/env python3
# Copyright 2026 Haniel Ulises
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Two published solutions counted over the 140 deals, next to the convention's.

    published.py

C. M. Swanson and D. R. Stinson, Combinatorial solutions providing improved
security for the generalized Russian cards problem, Designs, Codes and
Cryptography 72(2), 2014, Examples 1.1 and 1.2 (cards 0 to 6; here bays 1 to 7).

  1.1  the 35 hands parted into six announcements, so that no chance is needed:
       b learns the deal and c no bay, though its odds are not even;
  1.2  ten Fano planes with every hand in two of them, drawn evenly: c's odds
       stay at one half. It is the precedent of the drawn rule's one coin.

An announcement of 1.1 is not a set of lines of one plane, so a tour cannot make
it under the convention of tools/deals.py; it would take a table of tours.
"""

import os
import sys
from collections import Counter
from itertools import combinations, permutations

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402
import layout as L  # noqa: E402

DETERMINISTIC = ('013 124 235 346 045 156 026', '023 134 245 356 046 015 126', '024 035 123 016 145 256',
                 '012 234 456 135 036', '125 056 146 034 236', '345 014 025 246 136')
EQUITABLE = ('256 234 145 136 046 035 012', '256 234 146 135 045 036 012', '345 246 136 125 056 023 014',
             '345 246 156 123 036 025 014', '346 235 145 126 056 024 013', '346 235 156 124 045 026 013',
             '356 245 134 126 046 023 015', '356 245 146 123 034 026 015', '456 236 134 125 035 024 016',
             '456 236 135 124 034 025 016')


def hands(line):
    return [frozenset(int(k) + 1 for k in h) for h in line.split()]


def study(announcements):
    """Each hand announces one of the sets that contain it, evenly."""
    sets = [hands(s) for s in announcements]
    n = Counter(h for s in sets for h in s)
    b = c = best = 0.0
    for a, hb, x in D.DEALS:
        for s in (s for s in sets if frozenset(a) in s):
            w = 1 / n[frozenset(a)]
            left = [h for h in s if x not in h]
            odds = [sum(k in h for h in left) / len(left) for k in D.BAYS if k != x]
            b += w * (sum(not h & set(hb) for h in s) == 1)
            c += w * any(p in (0, 1) for p in odds)
            best += w * max(max(p, 1 - p) for p in odds)
    return len(n), set(n.values()), b, c, best / len(D.DEALS), [len(s) for s in sets]


def main():
    for name, sets in (('Example 1.1', DETERMINISTIC), ('Example 1.2', EQUITABLE)):
        n, times, b, c, best, sizes = study(sets)
        planes = sum(all(len(p & q) == 1 for p, q in combinations(hands(s), 2)) and len(s.split()) == 7 for s in sets)
        print(f'{name}: {len(sets)} announcements of {sizes} hands, {planes} of them planes; {n} hands, each in {times}\n'
              f'  b learns the deal in {b:.0f} of 140, c a bay in {c:.0f}; mean probability of c\'s best guess {best:.3f}')
    quick = sorted(D.seconds(t, L.FACING['a']) for t in permutations(D.BAYS))
    print(f'a table that gives each announcement a tour of its own: the six quickest tours take {sum(quick[:6]) / 6:.1f} s '
          f'on average, the ten quickest {sum(quick[:10]) / 10:.1f} s; the convention takes {D.expected("shortest"):.1f} s '
          f'with the quickest tour and {D.expected("drawn"):.1f} s with the drawn rule')


if __name__ == '__main__':
    main()
