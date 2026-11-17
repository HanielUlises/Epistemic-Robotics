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
Robot a's plan for telling b its bays in front of c.

    plan.py --hand 1 2 4 --formulation drawn --draw 7 [--show]
    plan.py --task T.json --plan P.json --hand ... --formulation ... --draw ...

a plans from its own hand and nothing else. It picks a message by the
formulation's rule (tools/deals.py), a tour of the seven bays or, under
`direct`, a visit to its own three; `drawn` draws it, seeded by --draw. The
policy then branches on where b drives in reply, one branch for each bay that
may be c's as far as a knows; c leaves with its crate; and a and b take each
other's crates in three rounds, one each at a time, in the order that is
soonest done among those that keep the two robots apart.

The policy is written in Aletheia's format with plank's grounded names. This
script is the planner the AletheiaPlanSolver plugin calls, and the plugin
validates the policy against the grounded task before handing it over.
"""

import argparse
import functools
import itertools
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402
import layout as L  # noqa: E402
import model as M  # noqa: E402

APART = 1.0          # m between a and b while they take the crates
TAKE = 4.0           # s at a crate
REPLY_STOP = 4.0     # s b stands at c's bay


def message(hand, formulation, draw):
    """The message a sends of its hand: ('tour', plane) or ('show', hand)."""
    ps = sorted(D.rule(formulation)[tuple(hand)].items())
    u, acc = random.Random(f'{D.hand_name(hand)}-{draw}').random(), 0.0
    for m, p in ps:
        acc += p
        if u < acc:
            return m
    return ps[-1][0]


def leg(p, q, h):
    g = math.atan2(q[1] - p[1], q[0] - p[0])
    return math.dist(p, q) / D.SPEED + abs(L.wrap(g - h)) / D.TURN + D.LEG, g


def reply_seconds(k):
    t, h, p = REPLY_STOP + math.pi / D.TURN, L.FACING['b'], L.DOCK['b']
    for q in L.path([L.DOCK['b'], L.MARK[k], L.DOCK['b']])[1:]:
        s, h = leg(p, q, h)
        t, p = t + s, q
    return t


def leave_seconds(k):
    pts = [L.DOCK['c'], L.MARK[k], (0.0, -2.4), (0.0, L.OUT_Y)]
    return sum(math.dist(p, q) / D.SPEED + D.LEG for p, q in zip(pts, pts[1:])) + TAKE + 4.0


def closest(p, q, u, v):
    """The least distance between two robots that set out together, p to q and u to v."""
    d1, d2 = math.dist(p, q), math.dist(u, v)
    n = 60
    T = max(d1, d2) / D.SPEED
    best = 1e9
    for i in range(n + 1):
        s = i / n * T * D.SPEED
        f, g = min(1, s / max(d1, 1e-9)), min(1, s / max(d2, 1e-9))
        best = min(best, math.hypot(p[0] + f * (q[0] - p[0]) - u[0] - g * (v[0] - u[0]),
                                    p[1] + f * (q[1] - p[1]) - u[1] - g * (v[1] - u[1])))
    return best


@functools.lru_cache(None)
def rounds(for_a, for_b):
    """The order in which a takes the bays for_a and b the bays for_b."""
    best = None
    for oa in itertools.permutations(for_a):
        for ob in itertools.permutations(for_b):
            p, u, ha, hb = L.DOCK['a'], L.DOCK['b'], L.FACING['a'], L.FACING['b']
            t, near = 0.0, 1e9
            for x, y in zip(oa, ob):
                ta, ha = leg(p, L.MARK[x], ha)
                tb, hb = leg(u, L.MARK[y], hb)
                near = min(near, closest(p, L.MARK[x], u, L.MARK[y]))
                p, u, t = L.MARK[x], L.MARK[y], t + max(ta, tb) + TAKE
            key = (-min(near, APART), t, oa, ob)
            if best is None or key < best:
                best = key
    return best[2], best[3], best[1], -best[0]


def steps(hand, formulation, draw):
    """[(action, duration)], a branch as ('branch', action, duration, {bay: steps})."""
    hand = tuple(hand)
    m = message(hand, formulation, draw)
    out = [(f'{M.tour_action(m)}_a', D.seconds(D.route(m), L.FACING['a']))]
    branches = {}
    for x in D.BAYS:
        if x in hand:
            continue
        hers = tuple(k for k in D.BAYS if k not in hand and k != x)
        oa, ob, _, _ = rounds(hers, hand)
        sub = [('leave_b_c', leave_seconds(x))]
        for p, q in zip(oa, ob):
            sub += [(f'fetch-{p}_a', 30.0), (f'fetch-{q}_b', 30.0)]
        branches[x] = sub
    return out + [('branch', 'reply_b_c', max(reply_seconds(x) for x in branches), branches)]


def to_policy(sts):
    node = None
    for st in reversed(sts):
        if st[0] == 'branch':
            node = {'action': st[1], 'branches': [{'event': x - 1, 'subtree': to_policy(sub)}
                                                  for x, sub in st[3].items()]}
        else:
            node = {'action': st[0], 'branches': [{'event': 0, 'subtree': node}]}
    return node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task')
    ap.add_argument('--plan')
    ap.add_argument('--hand', type=int, nargs=3, required=True)
    ap.add_argument('--formulation', required=True, choices=D.FORMULATIONS)
    ap.add_argument('--draw', type=int, default=0)
    ap.add_argument('--timeout', type=float)
    ap.add_argument('--show', action='store_true')
    a, _ = ap.parse_known_args()
    hand = tuple(sorted(a.hand))
    sts = steps(hand, a.formulation, a.draw)
    if a.show or not a.plan:
        m = message(hand, a.formulation, a.draw)
        print(f'a holds {hand}: {m[0]} {D.route(m)}, {sts[0][1]:.0f} s')
        for x, sub in sts[1][3].items():
            print(f'  b stops at {x}: ' + ', '.join(n for n, _ in sub))
    if a.plan:
        json.dump(to_policy(sts), open(a.plan, 'w'))
        print(f'[plan] {a.formulation} hand {D.hand_name(hand)}: policy written to {a.plan}')
        print('Solution found')


if __name__ == '__main__':
    main()
