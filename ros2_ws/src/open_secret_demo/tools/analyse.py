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
What a batch of runs shows.

    analyse.py --jobs            the runs a batch makes: DEAL FORMULATION DRAW
    analyse.py BATCH             BATCH/runs.csv and BATCH/analysis.json

Under `drawn` every one of the 140 deals is run. Under `shortest` a deal's run is
settled by a's tour and c's bay until the crates are taken, and each such pair is
run once, standing for the deals that share it; under `direct` each of a's 35
hands is run once.

Of each run: its duration, from the first move to the last crate; whether each
laser read the tour a drove and the bay b stopped at; whether b knew the deal, and
drove to c's bay; the bays c knew, and c's odds, from its own laser, against
tools/deals.py; whether each crate ended on the robot that was to take it; and what
the epistemic state held at the end.
"""

import argparse
import csv
import json
import math
import os
import random
import re
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402
import plan as P  # noqa: E402


def name(deal):
    return f'{D.hand_name(deal[0])}-{deal[2]}'


def jobs():
    out = [(name(d), 'drawn', i) for i, d in enumerate(D.DEALS)]
    for i, h in enumerate(D.HANDS):
        ds = [d for d in D.DEALS if d[0] == h]
        out.append((name(ds[i % len(ds)]), 'direct', i))
    pairs = {}
    for i, d in enumerate(D.DEALS):
        pairs.setdefault((P.message(d[0], 'shortest', 0), d[2]), (name(d), 'shortest', i))
    return out + list(pairs.values())


def stands_for(deal, formulation):
    """The deals a run of this deal stands for."""
    a, _, x = deal
    if formulation == 'drawn':
        return 1
    if formulation == 'direct':
        return 4
    m = P.message(a, 'shortest', 0)
    return sum(P.message(d[0], 'shortest', 0) == m and d[2] == x for d in D.DEALS)


def field(view, key):
    m = re.search(rf'\b{key}=(\S*)', view)
    return m.group(1) if m else ''


def views(path):
    out = defaultdict(list)
    for row in csv.DictReader(open(path)):
        out[row['robot']].append(row['view'])
    return out


def odds_of(view):
    s = field(view, 'odds')
    return {int(e.split(':')[0]): float(e.split(':')[1]) for e in s.split(',') if e}


def run(d):
    l, m = (json.load(open(os.path.join(d, f))) for f in ('launch.json', 'mission.json'))
    a, b, x = tuple(l['a']), tuple(l['b']), l['c']
    f = l['formulation']
    r = {'deal': l['deal'], 'formulation': f, 'draw': l['draw'], 'result': m.get('result'),
         'stands_for': stands_for((a, b, x), f)}
    if m.get('result') != 'SUCCESS':
        return r
    msg = P.message(a, f, l['draw'])
    tour = D.hand_name(D.route(msg))
    v = views(os.path.join(d, 'views.csv'))
    first = {q: [w for w in v[q] if field(w, 'done') == '1'] for q in 'abc'}
    end_b, end_c = first['b'][-1], first['c'][-1]
    weights = D.heard(f)[msg]
    want = D.odds(weights, (x,))
    got = odds_of(end_c)
    # c's odds at every stop of the tour, not only at its end
    span = [p for w in v['c'] for p in odds_of(w).values()]
    times = {}
    for row in csv.DictReader(open(os.path.join(d, 'actions.csv'))):
        k = (row['action'], row['arguments'])
        if row['status'] == 'EXECUTING':
            times[k] = [float(row['t_sim']), None]
        elif row['status'] == 'SUCCEEDED' and k in times:
            times[k][1] = float(row['t_sim'])
    took = {k: t[1] - t[0] for k, t in times.items() if t[1] is not None}
    crates = [row['what'].split() for row in csv.DictReader(open(os.path.join(d, 'crates.csv')))]
    taken = {int(c[0]): c[1] for c in crates if len(c) == 2}
    best = max(got.values())
    r.update({
        'tour': tour, 'tour_s': round(next(s for k, s in took.items() if k[0] == 'tour'), 1),
        'planned_s': round(D.seconds(D.route(msg), P.L.FACING['a']), 1),
        'metres': round(D.metres(D.route(msg)), 2),
        'b_read': field(end_b, 'stops') == tour, 'c_read': field(end_c, 'stops') == tour,
        'b_knew': field(end_b, 'hands') == '1' and int(field(end_b, 'c')) == x,
        'a_saw_reply': any(int(field(w, 'reply') or 0) == x for w in v['a']),
        'c_saw_reply': any(int(field(w, 'reply') or 0) == x for w in v['c']),
        'c_knows': len(field(end_c, 'certain')), 'c_should_know': len(D.certain(weights, (x,))),
        'c_best': round(best, 4), 'odds_error': round(max(abs(got[k] - want[k]) for k in want), 4),
        'c_low': round(min(span), 4), 'c_high': round(max(span), 4),
        'crates_right': taken == {**{k: 'b' for k in a}, **{k: 'a' for k in b}, x: 'c'},
        'state_ab': all(len(m['known'][q]) == 7 for q in 'ab'), 'state_c': len(m['known']['c']),
        'mission_s': round(max(t[1] for t in times.values() if t[1] is not None) - min(t[0] for t in times.values()), 1)})
    return r


def leave_one_out(batch, runs, shuffles=2000):
    """Could c read more in how a drove than in where it stopped? For each pair of runs of one
    tour, the root mean square distance between a's tracks at equal times, the tracks being the
    simulator's odometry and so better than c's laser would have them; c, holding x, takes the
    nearest other run whose hand it cannot rule out and guesses that hand. p is the part of
    all exchanges of the tracks between the runs of one tour that do as well, and `needed` the
    fewest right guesses with a p of at most 0.05."""
    tracks = {}
    for r in runs:
        if r['formulation'] != 'drawn' or r['result'] != 'SUCCESS':
            continue
        d = os.path.join(batch, f"{r['deal']}-drawn")
        t0 = next(float(w['t_sim']) for w in csv.DictReader(open(os.path.join(d, 'actions.csv')))
                  if w['action'] == 'tour' and w['status'] == 'EXECUTING')
        p = [(float(w['t_sim']) - t0, float(w['x']), float(w['y']))
             for w in csv.DictReader(open(os.path.join(d, 'pose.csv'))) if w['robot'] == 'a']
        p = [q for q in p if 0 <= q[0] <= r['tour_s']]
        out, i = [], 0
        for s in range(int(r['tour_s'])):
            while i + 1 < len(p) and p[i + 1][0] <= s:
                i += 1
            out.append(p[i][1:])
        tracks[r['deal']] = (r['tour'], out)
    groups = {}
    for deal, (tour, tr) in tracks.items():
        groups.setdefault(tour, []).append((tuple(int(k) for k in deal[:3]), int(deal[4]), tr))
    apart = {t: [[math.sqrt(sum(math.dist(p, q) ** 2 for p, q in zip(u, v)) / min(len(u), len(v)))
                  for _, _, v in g] for _, _, u in g] for t, g in groups.items()}

    def score(order):
        """order[t][i] is the track that run i of tour t is taken to have driven."""
        right = n = 0
        chance = 0.0
        for t, g in groups.items():
            o, d = order[t], apart[t]
            for i, (a, x, _) in enumerate(g):
                near = [(d[o[i]][o[j]], h) for j, (h, _, _) in enumerate(g) if j != i and x not in h]
                if near:
                    n += 1
                    right += min(near)[1] == a
                    chance += sum(h == a for _, h in near) / len(near)
        return right, n, chance
    right, n, chance = score({t: list(range(len(g))) for t, g in groups.items()})
    # if the hand left no trace, the tracks of one tour could be exchanged between its runs
    rng = random.Random(1)
    null = [score({t: rng.sample(range(len(g)), len(g)) for t, g in groups.items()})[0] for _ in range(shuffles)]

    def p(k):
        return (sum(s >= k for s in null) + 1) / (shuffles + 1)
    return {'runs': n, 'right': right, 'by_chance': round(chance, 2), 'p': round(p(right), 3),
            'needed': next(k for k in range(n + 1) if p(k) <= 0.05)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('batch', nargs='?')
    ap.add_argument('--jobs', action='store_true')
    a = ap.parse_args()
    if a.jobs:
        for j in jobs():
            print(*j)
        return
    ds = sorted(d for d in os.listdir(a.batch) if os.path.exists(os.path.join(a.batch, d, 'mission.json')))
    rows = [run(os.path.join(a.batch, d)) for d in ds]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    w = csv.DictWriter(open(os.path.join(a.batch, 'runs.csv'), 'w', newline=''), keys)
    w.writeheader()
    w.writerows(rows)
    out = {}
    for f in D.FORMULATIONS:
        rs = [r for r in rows if r['formulation'] == f]
        ok = [r for r in rs if r['result'] == 'SUCCESS']
        n = sum(r['stands_for'] for r in ok)
        if not n:
            continue

        def mean(key):
            return sum(r['stands_for'] * r[key] for r in ok) / n
        out[f] = {
            'runs': len(rs), 'success': len(ok), 'deals': n,
            'read_right': sum(r['b_read'] and r['c_read'] and r['a_saw_reply'] and r['c_saw_reply'] for r in ok),
            'b_knew': sum(r['b_knew'] for r in ok), 'crates_right': sum(r['crates_right'] for r in ok),
            'c_knew_deals': sum(r['stands_for'] for r in ok if r['c_knows']),
            'c_as_predicted': sum(r['c_knows'] == r['c_should_know'] and r['odds_error'] < 1e-3 for r in ok),
            'c_best': round(mean('c_best'), 4), 'c_low': min(r['c_low'] for r in ok), 'c_high': max(r['c_high'] for r in ok),
            'state_ab': sum(r['state_ab'] for r in ok), 'state_c_one': sum(r['state_c'] == 1 for r in ok),
            'tour_s': round(mean('tour_s'), 1), 'planned_s': round(mean('planned_s'), 1),
            'mission_s': round(mean('mission_s'), 1)}
        print(f'{f}: {out[f]}')
    out['tracks'] = leave_one_out(a.batch, rows)
    print('tracks:', out['tracks'])
    json.dump(out, open(os.path.join(a.batch, 'analysis.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
