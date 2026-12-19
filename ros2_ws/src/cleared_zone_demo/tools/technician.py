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
Where the technician is and how they move.

    technician.py [--runs N] [--jobs J]    how each formulation fares against walkers and
                                           against the evader, on the courses as planned
    technician.py --tables                 only writes the evader's tables, for the runs

Four technicians:

  still    works in one service bay and does not leave it
  walk     goes about their work: from bay to bay in any order, at 0.6 to 0.9 m/s, 4 to 15 s in each
  evader   the worst case: always moves where nobody will look, at up to 1 m/s
  gone     is not in the hall

The evader knows the robots' course beforehand and sees where they are. From the course as
planned, backwards in time, it is worked out for every place how long somebody there can
stay out of sight, and by how much; the evader goes where both are greatest. It stands
for the person who by chance is always elsewhere: a guarantee has to hold against it. The
tables this takes are kept in the directory CLEARED_ZONE_TABLES names, if it is set.
"""

import argparse
import concurrent.futures
import functools
import heapq
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import area as A  # noqa: E402
import course as C  # noqa: E402
import layout as L  # noqa: E402

BEHAVIOURS = ('still', 'walk', 'evader', 'gone')
BODY = 0.25                 # m a person's middle keeps from a wall
DT = 0.2                    # s, a step of the evader's reckoning: two cells at 1 m/s
WALK, WORK = (0.6, 0.9), (4.0, 15.0)
MARGIN = 3                  # cells the evader keeps from what is in sight, for their body and the robots' timing
LAST = 6.0                  # s before being seen in which the clearance does not count
FAR = 3.0                   # m: being further than this from what is in sight counts no more


@functools.lru_cache(None)
def room(doors=False):
    """Where a person's middle can be."""
    n = int(BODY / A.RES) + 1
    wall = np.pad(~A.floor(doors), n, constant_values=True)
    near = np.zeros_like(A.floor(doors))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            if math.hypot(i, j) * A.RES <= BODY:
                near |= wall[n + i:wall.shape[0] - n + i, n + j:wall.shape[1] - n + j]
    return ~near


def cell(x, y):
    return min(A.NY - 1, max(0, int((y + L.HALF_Y) / A.RES))), min(A.NX - 1, max(0, int((x + L.HALF_X) / A.RES)))


def middle(c):
    return float(A.X[c]), float(A.Y[c])


def bay_places():
    """The place of work in each service bay."""
    out = {}
    for k, (x, y, (dx, dy)) in L.BAYS.items():
        out[k] = (x + 0.45 * dx, y + 0.45 * dy)
    return out


@functools.lru_cache(None)
def views(f):
    """What is in sight at every step of the course as planned, packed."""
    d = C.doors(f)
    known, out = {}, []
    for _, pose, _ in C.timeline(f, DT):
        ks = tuple(sorted((round(x, 2), round(y, 2)) for x, y, _ in pose.values()))
        if ks not in known:
            seen = np.zeros_like(A.floor(d))
            for k in ks:
                seen |= A.in_sight(k, d)
            known[ks] = seen
        out.append(known[ks])
    return out


def spread(v, free):
    """The greatest value within one step, two cells, not going through a wall."""
    from scipy import ndimage
    up = np.pad(v, 1)
    v = np.where(free, np.maximum.reduce([v, up[:-2, 1:-1], up[2:, 1:-1], up[1:-1, :-2], up[1:-1, 2:]]), 0.0)
    return np.where(free, ndimage.maximum_filter(v, size=3, mode='constant', cval=0.0), 0.0)


@functools.lru_cache(1)
def evasion(f):
    """(T, W): for each step and place, how many steps on somebody there can be first seen at the
    latest, and the greatest clearance from what is in sight they can keep until then, in 1/80 m."""
    kept = os.path.join(os.environ['CLEARED_ZONE_TABLES'], f'{f}.npz') if os.environ.get('CLEARED_ZONE_TABLES') else None
    if kept and os.path.exists(kept):
        z = np.load(kept)
        return z['late'], z['wide']
    from scipy import ndimage
    free, look = room(C.doors(f)), views(f)
    n = len(look)
    late = np.zeros((n, *free.shape), np.uint16)
    wide = np.zeros((n, *free.shape), np.uint8)
    t, w = np.where(free, float(n), 0.0), np.where(free, 255.0, 0.0)
    clears = {}
    for i in range(n - 1, -1, -1):
        seen = look[i]
        if id(seen) not in clears:
            near = seen
            for _ in range(MARGIN):
                near = A.widen(near) & A.floor(C.doors(f))
            clears[id(seen)] = near, np.minimum(ndimage.distance_transform_edt(~seen) * A.RES, FAR) * 80.0
        near, clear = clears[id(seen)]
        if i < n - 1:
            # one key for both: of the ways that last longest, the widest
            key = spread(t * 256.0 + w, free)
            t = np.floor(key / 256.0)
            w = key - t * 256.0
        t = np.where(near & free, i, t)
        # just before somebody is seen what is in sight is near, whatever they do: that does not count
        w = np.where(free, np.where(t - i <= LAST / DT, 255.0, np.minimum(w, clear)), 0.0)
        late[i], wide[i] = t, w
    if kept:
        os.makedirs(os.path.dirname(kept), exist_ok=True)
        part = f'{kept}.{os.getpid()}.npz'
        np.savez_compressed(part, late=late, wide=wide)
        os.replace(part, kept)
    return late, wide


def start(f, behaviour, seed):
    """Where the technician is when the run begins, or None if they are not in."""
    rng = random.Random(f'{behaviour}-{seed}')
    if behaviour == 'gone':
        return None
    if behaviour in ('still', 'walk'):
        return bay_places()[rng.choice(sorted(L.BAYS))]
    late, wide = evasion(f)
    best = late[0].max()
    # a place from which it can be done without haste: also by one who stands still for the first 3 s
    calm = (late[:round(3.0 / DT)] == best).all(axis=0)
    good = np.argwhere(calm & (wide[0] >= 0.6 * wide[0][calm].max()))
    return middle(tuple(good[rng.randrange(len(good))]))


def path(p, q, doors=False, blocked=(), keep=0.45):
    """The shortest way over the floor, as points: Dijkstra over the cells, then straightened."""
    free = room(doors).copy()
    for x, y in blocked:
        free &= (A.X - x) ** 2 + (A.Y - y) ** 2 > keep ** 2
    a, b = cell(*p), cell(*q)
    free[a] = True
    dist, back, heap = {a: 0.0}, {}, [(0.0, a)]
    while heap:
        d, c = heapq.heappop(heap)
        if c == b:
            break
        if d > dist[c]:
            continue
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                n = (c[0] + i, c[1] + j)
                if (i or j) and 0 <= n[0] < A.NY and 0 <= n[1] < A.NX and free[n]:
                    e = d + math.hypot(i, j)
                    if e < dist.get(n, 1e9):
                        dist[n], back[n] = e, c
                        heapq.heappush(heap, (e, n))
    if b not in dist:
        return None
    cells = [b]
    while cells[-1] in back:
        cells.append(back[cells[-1]])
    pts = [p] + [middle(c) for c in cells[::-1][1:-1]] + [q]

    def straight(u, v):
        n = max(1, int(math.dist(u, v) / 0.05))
        return all(free[cell(u[0] + (v[0] - u[0]) * i / n, u[1] + (v[1] - u[1]) * i / n)] for i in range(n + 1))
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = next((j for j in range(len(pts) - 1, i, -1) if straight(pts[i], pts[j])), i + 1)
        out.append(pts[j])
        i = j
    return out


class Walker:
    """The technician at work: asked at any time where to go next, and at what speed."""

    def __init__(self, f, seed, at):
        self.doors, self.rng, self.at = C.doors(f), random.Random(f'walk-{seed}-on'), tuple(at)
        self.bay = min(L.BAYS, key=lambda k: math.dist(bay_places()[k], at))
        self.until, self.way, self.speed = self.rng.uniform(0.0, WORK[1] / 2), [], 0.0

    def go(self, t, at):
        if self.way and math.dist(at, self.way[0]) < 0.06:
            self.way.pop(0)
            if not self.way:
                self.until = t + self.rng.uniform(*WORK)
        if not self.way:
            if t < self.until:
                return (*at, 0.0)
            self.bay = self.rng.choice([k for k in sorted(L.BAYS) if k != self.bay])
            self.way = path(at, bay_places()[self.bay], self.doors)[1:]
            self.speed = self.rng.uniform(*WALK)
        return (*self.way[0], self.speed)


class Evader:
    """The worst case, on the course as planned and where the robots are."""

    def __init__(self, f):
        self.f, self.free = f, room(C.doors(f))
        self.late, self.wide = evasion(f)
        self.line, self.i = C.timeline(f, DT), 0

    def when(self, robots):
        """How far the robots are in the course: the step near the last one at which they are planned nearest."""
        def off(i):
            pose = self.line[i][1]
            return sum(math.dist(pose[r][:2], robots[r][:2]) + 0.15 * abs(L.wrap(pose[r][2] - robots[r][2])) for r in pose)
        span = range(self.i, min(len(self.line), self.i + 40))
        self.i = min(span, key=lambda i: (round(off(i), 2), i))
        return self.i

    def go(self, robots, at):
        """Where to be a step from now."""
        i = min(self.when(robots) + 1, len(self.line) - 1)
        c = cell(*at)
        best, to = None, at
        near = reachable(self.free, c)
        for n in near:
            p = middle(n)
            score = (int(self.late[i][n]), min(int(self.wide[i][n]), 120), -round(math.dist(p, at), 2))
            if best is None or score > best:
                best, to = score, p
        return (*to, L.PERSON_V)


def reachable(free, c, steps=3):
    """The places within three cells, by way of free ones."""
    out, edge = {c}, {c}
    for _ in range(steps):
        edge = {(a + i, b + j) for a, b in edge for i in (-1, 0, 1) for j in (-1, 0, 1)
                if 0 <= a + i < A.NY and 0 <= b + j < A.NX and free[a + i, b + j]} - out
        out |= edge
    return sorted(out)


def against(f, behaviour, seed, dt=DT):
    """One run on the course as planned: (when seen or None, where at the end)."""
    at, look = start(f, behaviour, seed), views(f)
    if at is None:
        return None, None
    who = Walker(f, seed, at) if behaviour == 'walk' else Evader(f) if behaviour == 'evader' else None
    for i, ((t, pose, _), seen) in enumerate(zip(C.timeline(f, dt), look)):
        if seen[cell(*at)]:
            return t, at
        if who:
            x, y, v = who.go(t, at) if behaviour == 'walk' else who.go(pose, at)
            d = math.dist(at, (x, y))
            k = min(1.0, v * dt / d) if d > 1e-6 else 0.0
            at = (at[0] + (x - at[0]) * k, at[1] + (y - at[1]) * k)
    return None, at


def many(job):
    f, behaviour, seeds = job
    return [against(f, behaviour, s) for s in seeds]


def wilson(k, n, z=1.96):
    if not n:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    m, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, m - h), min(1.0, m + h)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=1000)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--tables', action='store_true')
    a = ap.parse_args()
    bad = 0
    if a.tables:
        with concurrent.futures.ProcessPoolExecutor(a.jobs) as pool:
            list(pool.map(evasion, C.FORMULATIONS))
        return
    with concurrent.futures.ProcessPoolExecutor(a.jobs) as pool:
        for f in C.FORMULATIONS:
            parts = [(f, 'walk', range(i, a.runs, a.jobs)) for i in range(a.jobs)]
            walk = [x for p in pool.map(many, parts) for x in p]
            miss = sum(t is None for t, _ in walk)
            lo, hi = wilson(miss, len(walk))
            ev = many((f, 'evader', range(8)))
            missed = sum(t is None for t, _ in ev)
            seen = sorted(t for t, _ in ev if t is not None)
            ok = (miss == 0 and missed == 0) if f in ('pair', 'doors') else missed == len(ev)
            bad += not ok
            print(f'  {f:9s}: of {len(walk)} walkers {miss} not seen by the end, {miss / len(walk):.3f} ({lo:.3f} to {hi:.3f}); '
                  f'of 8 evaders {missed} not seen' + (f', the others seen after {seen[0]:.0f} to {seen[-1]:.0f} s' if seen else '')
                  + f' of {C.seconds(f):.0f} s' + ('' if ok else ': NOT AS EXPECTED'))
    sys.exit(bad > 0)


if __name__ == '__main__':
    main()
