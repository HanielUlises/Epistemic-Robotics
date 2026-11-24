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
c's probabilities in the runs of a batch, worked out a second time.

    posterior_check.py BATCH

The node on the robot and tools/analyse.py share tools/deals.py. Here the
probabilities come from the definition alone: the 140 deals written out, each
equally likely, the ones that agree with c's own bay kept, each weighted by the
probability with which the rule drives a tour that begins with the stops c's
laser had registered, in fractions. The rule is read from rule/drawn.json for
`drawn`; for `shortest` and `direct` the tour of each hand is found again among
the tours that carry it. Every line that c published during a tour, and the one
at its end, is compared with the result, to the four decimals of the line.
"""

import csv
import glob
import json
import os
import re
import sys
from fractions import Fraction
from itertools import combinations, permutations

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from deals import seconds  # noqa: E402  the duration of a tour, and nothing else
from layout import FACING  # noqa: E402

BAYS = range(1, 8)
DEALS = [(a, b, c) for a in combinations(BAYS, 3) for b in combinations([k for k in BAYS if k not in a], 3)
         for c in BAYS if c not in a + b]


def rules():
    """formulation -> {hand: {tour: probability}}."""
    at = {'direct': {}, 'shortest': {}}
    for tour in permutations(BAYS):
        t = (round(seconds(tour, FACING['a']), 6), tour)
        for i in range(7):
            h = tuple(sorted((tour[i], tour[(i + 1) % 7], tour[(i + 3) % 7])))
            at['shortest'][h] = min(t, at['shortest'].get(h, t))
    for h in combinations(BAYS, 3):
        at['direct'][h] = min((round(seconds(o, FACING['a']), 6), o) for o in permutations(h))
    out = {f: {h: {t: Fraction(1)} for h, (_, t) in r.items()} for f, r in at.items()}
    out['drawn'] = {tuple(map(int, h)): {tuple(map(int, t)): Fraction(p) for t, p in d.items()}
                    for h, d in json.load(open(os.path.join(HERE, '..', 'rule', 'drawn.json')))['rule'].items()}
    return out


def posterior(rule, own, stops, done):
    """bay -> the probability that it is a's, for a robot that holds `own` and saw `stops`."""
    w = {}
    for a, b, c in DEALS:
        if c == own:
            w[a, b] = sum(p for t, p in rule[a].items() if (t == stops if done else t[:len(stops)] == stops))
    total = sum(w.values())
    return {k: sum(p for (a, _), p in w.items() if k in a) / total for k in BAYS if k != own}


def main():
    rule, worst, lines, runs = rules(), 0.0, 0, 0
    for d in sorted(os.path.dirname(p) for p in glob.glob(os.path.join(sys.argv[1], '*', 'views.csv'))):
        l = json.load(open(os.path.join(d, 'launch.json')))
        runs += 1
        for row in csv.DictReader(open(os.path.join(d, 'views.csv'))):
            v = dict(re.findall(r'(\w+)=(\S*)', row['view']))
            if row['robot'] != 'c' or not v['stops']:
                continue
            said = {int(e[0]): float(e[2:]) for e in v['odds'].split(',')}
            want = posterior(rule[l['formulation']], l['c'], tuple(map(int, v['stops'])), v['done'] == '1')
            assert set(said) == set(want), (d, row['view'])
            worst = max(worst, max(abs(said[k] - want[k]) for k in want))
            lines += 1
    print(f'{runs} runs, {lines} lines of c: largest difference {float(worst):.6f}')
    sys.exit(worst > 6e-5)


if __name__ == '__main__':
    main()
