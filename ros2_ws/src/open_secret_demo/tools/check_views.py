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
The floor checked against what the domain takes for granted.

    check_views.py

  1. Every robot that watches sees every mark. A robot watches while it stands
     at its own post and one other robot drives: with a robot standing at a mark,
     at least three rays of the watcher's laser fall on it past the pallets and
     past the third robot at its post.
  2. No leg of a tour comes nearer to c, or to a pallet, than a robot needs.
  3. The two robots that take the crates keep apart in every round of every
     policy.
"""

import itertools
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402
import layout as L  # noqa: E402
import plan as P  # noqa: E402

BODY = 0.15               # half a waffle's side, as a laser sees it
RAY = 2 * math.pi / 720


def rays_on(eye, mark, blockers):
    """How many rays from eye fall on a robot at mark with no blocker, a (centre, radius), before it."""
    d = math.dist(eye, mark)
    g = math.atan2(mark[1] - eye[1], mark[0] - eye[0])
    half = math.atan2(BODY, d)
    n = 0
    for i in range(720):
        t = i * RAY
        if abs(L.wrap(t - g)) > half:
            continue
        ux, uy = math.cos(t), math.sin(t)
        for (x, y), r in blockers:
            s = (x - eye[0]) * ux + (y - eye[1]) * uy
            if 0 < s < d - 0.3 and abs((x - eye[0]) * uy - (y - eye[1]) * ux) < r:
                break
        else:
            n += 1
    return n


def main():
    bad = 0
    pallets = [(L.CRATES[k], L.PALLET / math.sqrt(2)) for k in L.BAYS]
    for r, drives in (('b', 'a'), ('c', 'a'), ('a', 'b'), ('c', 'b')):
        third = next(q for q in L.ROBOTS if q not in (r, drives))
        seen = {k: rays_on(L.DOCK[r], L.MARK[k], pallets + [(L.DOCK[third], 0.20)]) for k in L.BAYS}
        bad += min(seen.values()) < 3
        print(f'  {r} sees {drives} at every mark with at least {min(seen.values())} rays: {seen}')
    pts = {**{k: L.MARK[k] for k in L.BAYS}, 'a': L.DOCK['a'], 'b': L.DOCK['b']}
    legs = [e for e in itertools.combinations(pts, 2) if e != ('a', 'b')]        # nobody drives from dock to dock
    c = min((min(L.segment_distance((0, 0), p, q) for p, q in zip(w, w[1:])), u, v)
            for u, v in legs for w in [L.path([pts[u], pts[v]])])
    p = min((min(L.segment_distance(L.CRATES[k], p, q) for p, q in zip(w, w[1:])), u, v, k)
            for u, v in legs for k in L.BAYS for w in [L.path([pts[u], pts[v]])])
    print(f'  nearest leg to c: {c[0]:.2f} m ({c[1]} to {c[2]}); to a pallet\'s middle: {p[0]:.2f} m')
    # the sides of c and of a pallet that face the leg
    bad += c[0] < 0.55
    bad += p[0] - L.PALLET / 2 < 0.34
    near = {}
    for a, b, x in D.DEALS:
        near[(a, b)] = P.rounds(b, a)[3]
    w = min(near, key=near.get)
    print(f'  a and b keep at least {near[w]:.2f} m apart in the rounds of {len(near)} deals; '
          f'{sum(v < P.APART - 1e-9 for v in near.values())} below {P.APART:.1f} m')
    bad += near[w] < 0.7
    print('  errors:', bad)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
