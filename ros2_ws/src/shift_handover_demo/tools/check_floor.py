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
The hall holds what the domain says of it.

    check_floor.py

  1. every leg a robot drives keeps 0.34 m from everything that stands;
  2. from the mark behind a standby pump the laser has at least twice the returns
     scripts/percept_node.py asks for, on the relief valve if it is fitted and on the
     plinth if it is off;
  3. from no place on n's way under `silent`, `note` and `handover`, the start panels
     included, does a ray reach either valve: to know that one is off n must read a card,
     be told, or go behind the pump;
  4. at the meeting place the robots are within the link's reach, and from the desk, the
     bench and the rack they are not.
"""

import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layout as L  # noqa: E402
import shift as S  # noqa: E402
import steps as T  # noqa: E402

LASER = -0.064


def hit(p, a, boxes, far=10.0):
    """The nearest box on the ray from p along a: (range, name)."""
    best, who = far, None
    ca, sa = math.cos(a), math.sin(a)
    for name, x, y, sx, sy, _ in boxes:
        lo, hi = 0.0, best
        for o, c, m, s in ((p[0], ca, x, sx / 2), (p[1], sa, y, sy / 2)):
            if abs(c) < 1e-12:
                if abs(o - m) > s:
                    lo = hi + 1
                    break
                continue
            u, v = sorted(((m - s - o) / c, (m + s - o) / c))
            lo, hi = max(lo, u), min(hi, v)
        if lo <= hi and lo < best:
            best, who = lo, name
    return best, who


def scan(x, y, h, boxes):
    p = (x + LASER * math.cos(h), y + LASER * math.sin(h))
    return [hit(p, 2 * math.pi * i / 720, boxes)[1] for i in range(720)]


def places(steps, at):
    """The points of a script's legs, 0.2 m apart."""
    out = []
    for s in steps:
        w = s.split()
        if w[0] != 'go':
            continue
        to = (float(w[1]), float(w[2]))
        n = max(1, int(math.dist(at, to) / 0.2))
        out += [(at[0] + (to[0] - at[0]) * i / n, at[1] + (to[1] - at[1]) * i / n) for i in range(n + 1)]
        at = to
    return out, at


def main():
    errors = []
    legs, near = set(), 9.0
    for f in S.FORMULATIONS:
        for case in S.cases(f):
            sc = T.scripts(f, case[0], case[1])
            at = {r: T.origin(r, case[0])[:2] for r in 'dn'}
            for a, _ in S.path(case, f):
                r = 'd' if a in ('stow', 'write', 'leave', 'meet_d', 'tell') else 'n'
                for s in sc[a]:
                    w = s.split()
                    if w[0] == 'go':
                        to = (float(w[1]), float(w[2]))
                        if (at[r], to) not in legs:
                            legs.add((at[r], to))
                            c = L.clearance(at[r], to)
                            near = min(near, c)
                            if c < L.KEEP - 0.005:
                                errors.append(f'{f} {case} {a}: {c:.2f} m on the leg {at[r]} to {to}')
                        at[r] = to
    print(f'  {len(legs)} legs, {near:.2f} m from anything at the nearest')

    fixed = L.boxes()
    wanted = int(re.search(r'WANTED = [\d.]+, (\d+)', open(os.path.join(HERE, '..', 'scripts', 'percept_node.py')).read()).group(1))
    for k in 'ac':
        for off in (False, True):
            seen = scan(*L.MARK[f'rear_{k}'], fixed + ([] if off else [L.valve_box(k)]))
            n = sum(1 for w in seen if w == (f'plinth_{k}' if off else f'valve_{k}'))
            print(f'  from rear_{k}, valve {"off" if off else "fitted"}: {n} returns, {wanted} wanted')
            if n < 2 * wanted:
                errors.append(f'rear_{k}: {n} returns')

    valves = [L.valve_box(k) for k in 'ac']
    seen = set()
    for f in ('silent', 'note', 'handover'):
        for case in S.cases(f):
            sc, at, pts = T.scripts(f, case[0], case[1]), T.origin('n', case[0])[:2], []
            for a, _ in S.path(case, f):
                if a not in ('stow', 'write', 'leave', 'meet_d', 'tell'):
                    p, at = places(sc[a], at)
                    pts += p
            for x, y in pts:
                if (round(x, 2), round(y, 2)) in seen:
                    continue
                seen.add((round(x, 2), round(y, 2)))
                for v in valves:
                    corners = [(v[1] + i * v[3] / 2, v[2] + j * v[4] / 2) for i in (-1, 1) for j in (-1, 1)]
                    toward = math.atan2(v[2] - y, v[1] - x)
                    span = [L.wrap(math.atan2(q - y, p - x) - toward) for p, q in corners]
                    for i in range(9):
                        a = toward + min(span) + (max(span) - min(span)) * i / 8
                        if hit((x, y), a, fixed + valves, far=20.0)[1] == v[0]:
                            errors.append(f'{f} {case}: {v[0]} is in sight from ({x:.1f}, {y:.1f})')
                            break
    print(f'  {len(seen)} distinct places on n\'s way, {sum("in sight" in e for e in errors)} with a valve in sight')

    reach = float(re.search(r'REACH = ([\d.]+)', open(os.path.join(HERE, '..', 'scripts', 'link_node.py')).read()).group(1))
    d = math.dist(L.MARK['meet_d'][:2], L.MARK['meet_n'][:2])
    far = min(math.dist(L.MARK[u][:2], L.MARK[v][:2]) for u in ('bench', 'rack') for v in ('desk', 'meet_n'))
    print(f'  {d:.1f} m apart at the meeting place, {far:.1f} m at least from the bench or the rack; the link reaches {reach} m')
    if not d + 0.3 < reach < far:
        errors.append('the link reaches what it should not, or not what it should')
    for e in errors[:12]:
        print('  ' + e)
    print(f'  {len(errors)} errors')
    sys.exit(bool(errors))


if __name__ == '__main__':
    main()
