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
Deals, tours, conventions and what an onlooker makes of a tour.

A deal gives robot a three of the seven bays, robot b three and robot c one:
140 deals. A tour is an order of the seven bays, each visited once. A
convention is a set D of three steps, known to everybody, c included: the
tour x_0 .. x_6 says that a's bays are {x_(i+d) : d in D} for some i, indices
modulo 7. What a tour says is therefore a family of seven hands.

With D = {0, 1, 3}, a perfect difference set, the seven hands of a tour are the
lines of a Fano plane: any two bays lie in exactly one of them and any two of
them share exactly one bay. There are 30 such planes on seven bays; a hand lies
in 6 of them.

    direct      a visits its own three bays and nothing else
    shortest    of all the tours that carry its hand, a drives the quickest
    drawn       a draws a plane that carries its hand, with the probabilities
                of the linear programme below, and drives the quickest tour of it

The programme's solution is written to rule/drawn.json, which every robot reads:
the rule is as public as the convention. `deals.py --write` solves and writes it.

A rule gives, for a hand, the probability of each message. An onlooker who
knows the rule and holds bay x keeps, of a message, the hands without x and
weighs each by the probability the rule gives the message under it.
"""

import argparse
import functools
import itertools
import json
import math
import os
import sys
from collections import defaultdict
from fractions import Fraction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402

BAYS = L.BAYS
HANDS = tuple(itertools.combinations(BAYS, 3))
DEALS = tuple((a, b, c) for a in HANDS for b in HANDS if not set(a) & set(b)
              for c in BAYS if c not in a and c not in b)
CONVENTION = (0, 1, 3)
# every set of three steps up to rotation of the tour
CONVENTIONS = ((0, 1, 2), (0, 1, 3), (0, 1, 4), (0, 1, 5), (0, 2, 4))
FORMULATIONS = ('direct', 'shortest', 'drawn')

# what a tour takes: the drive's speed along a leg, its turning rate, what a leg
# costs beyond those (speeding up and slowing down), and the stop at a mark
SPEED, TURN, LEG, STOP = 0.24, 1.0, 1.2, 2.5


def hand_name(h):
    return ''.join(str(k) for k in h)


def says(tour, steps=CONVENTION):
    """The hands a tour leaves possible, under a convention."""
    n = len(tour)
    return frozenset(tuple(sorted(tour[(i + d) % n] for d in steps)) for i in range(n))


def seconds(places, heading, home=True):
    """What driving the marks of `places` in order takes a, from its dock and back."""
    pts = L.path([L.DOCK['a']] + [L.MARK[k] for k in places] + ([L.DOCK['a']] if home else []))
    t, h = STOP * len(places), heading
    for p, q in zip(pts, pts[1:]):
        g = math.atan2(q[1] - p[1], q[0] - p[0])
        t += math.dist(p, q) / SPEED + abs(L.wrap(g - h)) / TURN + LEG
        h = g
    return t


def metres(places):
    pts = L.path([L.DOCK['a']] + [L.MARK[k] for k in places] + [L.DOCK['a']])
    return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))


@functools.lru_cache(None)
def planes():
    """The 30 planes, each with its quickest tour: ((lines, tour, seconds), ...), quickest first."""
    best = {}
    for tour in itertools.permutations(BAYS):
        f = says(tour)
        t = round(seconds(tour, L.FACING['a']), 6)
        if f not in best or (t, tour) < best[f]:
            best[f] = (t, tour)
    return tuple((f, tour, t) for f, (t, tour) in sorted(best.items(), key=lambda e: e[1]))


@functools.lru_cache(None)
def adjacent():
    """The quickest tour of each hand under the convention that a's bays are next to one another."""
    best = {}
    for tour in itertools.permutations(BAYS):
        t = (round(seconds(tour, L.FACING['a']), 6), tour)
        for h in says(tour, (0, 1, 2)):
            if h not in best or t < best[h]:
                best[h] = t
    return tuple(sorted({tour for _, tour in best.values()}))


def carrying(hand):
    return [i for i, (f, _, _) in enumerate(planes()) if hand in f]


@functools.lru_cache(None)
def programme(cap=None):
    """p[hand][plane]: the rule of least expected time under which c never holds a bay to be
    a's, or not to be, with more than probability `cap`; None asks for exactly 1/2.

    Variables p(plane | hand). With c holding x and seeing plane f, the weight of
    a bay y is the sum of p over the lines of f with y and without x, against the
    sum over all lines of f without x; the cap is linear in p."""
    import numpy as np
    from scipy.optimize import linprog
    var = {}
    for h in HANDS:
        for i in carrying(h):
            var[(h, i)] = len(var)
    cost = np.zeros(len(var))
    for (h, i), v in var.items():
        cost[v] = planes()[i][2] / len(HANDS)
    aeq, beq, aub, bub = [], [], [], []
    for h in HANDS:
        row = np.zeros(len(var))
        for i in carrying(h):
            row[var[(h, i)]] = 1
        aeq.append(row)
        beq.append(1)
    for i, (f, _, _) in enumerate(planes()):
        if cap is None:
            lines = sorted(f)
            for g in lines[1:]:
                row = np.zeros(len(var))
                row[var[(lines[0], i)]], row[var[(g, i)]] = 1, -1
                aeq.append(row)
                beq.append(0)
            continue
        for x in BAYS:
            free = [h for h in f if x not in h]
            for y in BAYS:
                if y == x:
                    continue
                for sign in (1, -1):        # weight(y) <= cap * all, and all - weight(y) <= cap * all
                    row = np.zeros(len(var))
                    for h in free:
                        w = (y in h) if sign > 0 else (y not in h)
                        row[var[(h, i)]] = w - cap
                    aub.append(row)
                    bub.append(0)
    r = linprog(cost, A_eq=np.array(aeq), b_eq=beq, A_ub=np.array(aub) if aub else None, b_ub=bub or None,
                bounds=(0, 1), method='highs')
    if r.status != 0:
        return None
    p = {h: {i: r.x[var[(h, i)]] for i in carrying(h) if r.x[var[(h, i)]] > 1e-9} for h in HANDS}
    return p, r.fun


def told(hands):
    """Of the deals in which a holds one of these hands and drives the one tour they share:
    in how many c, knowing that, knows whose a bay is that is not its own, and the sum of
    its best odds."""
    know, guess = 0, 0.0
    for x in BAYS:
        left = [h for h in hands if x not in h]
        if left:
            n = [sum(y in h for h in left) for y in BAYS if y != x]
            know += len(left) * any(k in (0, len(left)) for k in n)
            guess += max(max(k, len(left) - k) for k in n)
    return know, guess


def fixed(several=False):
    """The best a can do without chance under the convention: each hand always drives the
    same tour. Returns the fewest deals in which c knows a bay, and c's mean best odds and
    the mean seconds of the quickest rule that attains it. An integer programme over the sets
    of hands that share a tour; with `several`, a plane may be driven by more than one tour,
    each counted at the seconds of the quickest, which bounds every fixed rule from below."""
    import numpy as np
    from scipy.optimize import Bounds, LinearConstraint, milp
    from scipy.sparse import lil_matrix
    sets = [(i, g) + told(g) for i, (f, _, _) in enumerate(planes())
            for n in range(1, 8) for g in itertools.combinations(sorted(f), n)]
    a = lil_matrix((len(HANDS) + len(planes()), len(sets)))
    for k, (i, g, _, _) in enumerate(sets):
        for h in g:
            a[HANDS.index(h), k] = 1
        a[len(HANDS) + i, k] = 1
    most = np.r_[np.ones(len(HANDS)), np.full(len(planes()), 7 if several else 1)]
    cost = np.array([know + 1e-4 * len(g) * planes()[i][2] for i, g, know, _ in sets])
    r = milp(cost, constraints=LinearConstraint(a.tocsr(), np.r_[np.ones(len(HANDS)), np.zeros(len(planes()))], most),
             integrality=np.ones(len(sets)), bounds=Bounds(0, 1))
    used = [sets[k] for k in np.flatnonzero(r.x > 0.5)]
    return {'optimal': r.status == 0, 'c_knows': sum(u[2] for u in used), 'guess': sum(u[3] for u in used) / len(DEALS),
            'seconds': sum(len(u[1]) * planes()[u[0]][2] for u in used) / len(HANDS),
            'shared': sorted((len(u[1]) for u in used), reverse=True)}


def safe_shares():
    """The numbers of hands that can share a tour without c ever knowing a bay by it, and
    the most planes no two of which have a hand in common."""
    f = sorted(planes()[0][0])
    safe = {n for n in range(1, 8) for g in itertools.combinations(f, n) if told(g)[0] == 0}
    sets = [frozenset(p) for p, _, _ in planes()]

    def most(rest):
        return max((1 + most([q for q in rest[i + 1:] if not q & p]) for i, p in enumerate(rest)), default=0)
    return sorted(safe), most(sets)


RULE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'rule', 'drawn.json')


def solved():
    p, _ = programme()
    return {h: {('tour', i): v for i, v in p[h].items()} for h in HANDS}


def agreed():
    """The drawn rule as written in rule/drawn.json: hand -> {tour: probability}."""
    of = {''.join(map(str, tour)): i for i, (_, tour, _) in enumerate(planes())}
    return {tuple(int(k) for k in h): {('tour', of[t]): float(Fraction(p)) for t, p in d.items()}
            for h, d in json.load(open(RULE))['rule'].items()}


def write_rule():
    r = {hand_name(h): {hand_name(route(m)): str(frac(p)) for m, p in sorted(d.items())} for h, d in solved().items()}
    os.makedirs(os.path.dirname(RULE), exist_ok=True)
    json.dump({'convention': CONVENTION, 'seconds': round(programme()[1], 2), 'rule': r}, open(RULE, 'w'), indent=1)


@functools.lru_cache(None)
def rule(formulation):
    """hand -> {message: probability}. A message is ('show', hand) or ('tour', plane)."""
    if formulation == 'direct':
        return {h: {('show', h): 1.0} for h in HANDS}
    if formulation == 'shortest':
        return {h: {('tour', min(carrying(h), key=lambda i: planes()[i][2])): 1.0} for h in HANDS}
    return agreed()


def route(message):
    kind, what = message
    if kind == 'show':
        return show_route(what)
    return planes()[what][1]


@functools.lru_cache(None)
def show_route(hand):
    return min(itertools.permutations(hand), key=lambda o: (round(seconds(o, L.FACING['a']), 6), o))


@functools.lru_cache(None)
def heard(formulation):
    """message -> {hand: probability of the message under the hand}."""
    out = defaultdict(dict)
    for h, d in rule(formulation).items():
        for m, p in d.items():
            out[m][h] = p
    return dict(out)


def at_face_value(message):
    """What the convention says of a message, and nothing of how it was chosen."""
    kind, what = message
    return {what: 1.0} if kind == 'show' else {h: 1.0 for h in planes()[what][0]}


def candidates(weights, own):
    """The hands of a an onlooker holding the bays `own` keeps, normalised."""
    w = {h: p for h, p in weights.items() if not set(h) & set(own)}
    s = sum(w.values())
    return {h: p / s for h, p in w.items()}


def odds(weights, own):
    """For each bay the onlooker does not hold, the probability that it is a's."""
    c = candidates(weights, own)
    return {k: sum(p for h, p in c.items() if k in h) for k in BAYS if k not in own}


def certain(weights, own):
    """The bays whose holder the onlooker knows, its own aside. Possibility, not weight."""
    c = list(candidates(weights, own))
    return [k for k in BAYS if k not in own and len({k in h for h in c}) == 1]


def expected(formulation):
    r = rule(formulation)
    return sum(p * seconds(route(m), L.FACING['a']) for h in HANDS for m, p in r[h].items()) / len(HANDS)


def summary(formulation, face=False):
    """Over the 140 deals and the rule's draws: how often b knows the deal, how often c knows a
    bay that is not its own, the probability c's best guess at a bay of a's is right."""
    b = c = guess = 0.0
    r = rule(formulation)
    for a, bh, x in DEALS:
        for m, p in r[a].items():
            w = at_face_value(m) if face else heard(formulation)[m]
            b += p * (len(candidates(w, bh)) == 1)
            c += p * bool(certain(w, (x,)))
            guess += p * max(odds(w, (x,)).values())
    n = len(DEALS)
    return {'b_knows': b, 'c_knows': c, 'guess': guess / n, 'deals': n, 'seconds': expected(formulation)}


def convention_table():
    """For each convention, over one tour's seven hands and c's four bays: how often b learns the
    deal, how often c learns a bay, and c's best odds, at face value."""
    out = []
    for d in CONVENTIONS:
        f = says(BAYS, d)
        w = {h: 1.0 for h in f}
        n = b = c = 0
        g = 0.0
        for a in sorted(f):
            for x in BAYS:
                if x in a:
                    continue
                own = tuple(k for k in BAYS if k not in a and k != x)
                n += 1
                b += len(candidates(w, own)) == 1
                c += bool(certain(w, (x,)))
                g += max(odds(w, (x,)).values())
        out.append((d, n, b, c, g / n))
    return out


def frac(p, limit=1000):
    return Fraction(p).limit_denominator(limit)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--fixed', choices=('one', 'several'), help='only the best rule without chance under the convention')
    a = ap.parse_args()
    if a.fixed:
        safe, apart = safe_shares()
        r = fixed(a.fixed == 'several')
        print(f'tours of a plane: {a.fixed}; c never knows a bay by a tour shared by {safe} hands; at most {apart} planes '
              f'share no hand\n  the best rule of the convention without chance: c knows a bay in {r["c_knows"]} of {len(DEALS)} deals, its best '
              f'guess {r["guess"]:.3f}, {r["seconds"]:.1f} s; hands per tour {r["shared"]}; optimal: {r["optimal"]}')
        return
    if a.write:
        write_rule()
    print(f'{len(DEALS)} deals, {len(HANDS)} hands, {len(planes())} planes; tours of '
          f'{planes()[0][2]:.0f} to {planes()[-1][2]:.0f} s')
    for d, n, b, c, g in convention_table():
        print(f'  convention {d}: b learns the deal in {b} of {n}, c a bay in {c}, c\'s best odds {g:.3f}')
    for f in FORMULATIONS:
        s = summary(f)
        print(f'  {f:9s} b knows {s["b_knows"]:.0f}, c knows a bay {s["c_knows"]:.1f} of {s["deals"]}, '
              f'c\'s best guess {s["guess"]:.3f}, {s["seconds"]:.1f} s; messages {len(heard(f))}')
    print('  shortest at face value:', summary('shortest', face=True))
    u = sum(planes()[i][2] / 6 for h in HANDS for i in carrying(h)) / len(HANDS)
    print(f'  drawn evenly from the six planes: {u:.1f} s; the programme: {programme()[1]:.1f} s, '
          f'{len(heard("drawn"))} planes in use, probabilities '
          f'{sorted({str(frac(p)) for d in rule("drawn").values() for p in d.values()})}')
    for cap in (0.5, 0.55, 0.6, 2 / 3, 0.7, 0.75, 0.8, 0.9, 0.99, 1.0):
        q = programme(cap)
        print(f'    cap {cap:.2f}: ' + (f'{q[1]:.2f} s' if q else 'infeasible'))


if __name__ == '__main__':
    main()
