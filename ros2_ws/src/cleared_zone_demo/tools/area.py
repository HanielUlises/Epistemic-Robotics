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
The contaminated area on the hall's floor, in cells of 0.1 m.

    area.py                 tools/search.py's zones held against the floor

The area is every place where, for all that has been seen, a person could still be. At
each step it grows over the floor by what a person can cover in it, at the speed they are
reckoned to move, and then loses what a robot has in sight; in this order, since a person
may leave a cell just before it comes into sight. The check takes the speed as unbounded,
as the planner does: for every leg, every place of the other robot and every zone, a
person who starts in that zone when the leg begins is followed over the floor, and the
zones they can be in when it ends must be among those tools/search.py gives. A bounded
speed can only make them fewer.
"""

import functools
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402
import search as R  # noqa: E402

RES = 0.1
NX, NY = round(2 * L.HALF_X / RES), round(2 * L.HALF_Y / RES)
X, Y = np.meshgrid((np.arange(NX) + 0.5) * RES - L.HALF_X, (np.arange(NY) + 0.5) * RES - L.HALF_Y)
EIGHT = np.ones((3, 3), bool)


@functools.lru_cache(None)
def floor(doors=False):
    ok = np.array([[L.is_open(x, y) for x, y in zip(*row)] for row in zip(X, Y)])
    if doors:
        for k, (x, y) in L.DOOR_AT.items():
            ok &= ~((np.abs(X - x) < 0.11) & (np.abs(Y - y) < (L.HALF_Y - L.CELL[2]) / 2))
    return ok


ZONE = np.array([[L.ZONES.index(L.zone(x, y)) for x, y in zip(*row)] for row in zip(X, Y)])


def in_sight(p, doors=False, far=L.RANGE):
    """The cells a watcher at p has in sight: within range and behind nothing."""
    dx, dy = X - p[0], Y - p[1]
    ok = floor(doors) & (dx * dx + dy * dy <= far * far)
    with np.errstate(divide='ignore', invalid='ignore'):
        for _, x, y, sx, sy in L.boxes(doors):
            u0, u1 = (x - sx / 2 - p[0]) / dx, (x + sx / 2 - p[0]) / dx
            v0, v1 = (y - sy / 2 - p[1]) / dy, (y + sy / 2 - p[1]) / dy
            lo = np.maximum(np.fmin(u0, u1), np.fmin(v0, v1))
            hi = np.minimum(np.fmax(u0, u1), np.fmax(v0, v1))
            ok &= ~((lo < hi) & (hi > 0) & (lo < 1 - 1e-9))
    return ok


def widen(a):
    """The cells of a and the eight round each of them."""
    up = np.pad(a, 1)
    up = up[:, :-2] | up[:, 1:-1] | up[:, 2:]
    return up[:-2] | up[1:-1] | up[2:]


def flood(dirty, free, lab=None):
    """Everything joined over free cells to the dirty ones or to a cell beside one."""
    if lab is None:
        from scipy import ndimage
        lab, _ = ndimage.label(free, structure=EIGHT)
    ks = np.unique(lab[widen(dirty) & free])
    return np.isin(lab, ks[ks > 0])


class Area:
    """The area as it is kept in a run, for a person of bounded speed."""

    def __init__(self, doors=False, speed=L.PERSON_V):
        self.doors, self.speed, self.dirty = doors, speed, floor(doors).copy()

    def step(self, dt, seen):
        """What was dirty spreads over the floor for dt, and then what is in sight is taken away. Who
        moves at most n cells' lengths ends at most n cells away, counted in eight directions, so the
        number of cells is rounded up and the area is never smaller than the exact one."""
        for _ in range(math.ceil(self.speed * dt / RES - 1e-9)):
            self.dirty = widen(self.dirty) & floor(self.doors)
        self.dirty = self.dirty & ~seen
        return self.dirty

    def square_metres(self):
        return float(self.dirty.sum()) * RES * RES

    def zones(self):
        return frozenset(L.ZONES[i] for i in np.unique(ZONE[self.dirty]))


def way(u, v, step=0.1):
    p, q = L.STATION[u], L.STATION[v]
    n = max(1, round(math.dist(p, q) / step))
    return [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n) for i in range(n + 1)]


def course(f, speed=None):
    """The area along a course as planned, for a person of this speed or of any: [(t, m2, dirty cells)]."""
    import course as C
    d = C.doors(f)
    keep = Area(d, speed or L.PERSON_V)
    out, views, last = [], {}, 0.0
    for t, pose, _ in C.timeline(f):
        seen = np.zeros_like(floor(d))
        for x, y, _ in pose.values():
            k = (round(x, 2), round(y, 2))
            if k not in views:
                views[k] = in_sight(k, d)
            seen |= views[k]
        if speed:
            keep.step(t - last, seen)
        else:
            free = floor(d) & ~seen
            keep.dirty = flood(keep.dirty, free)
        last = t
        out.append((t, keep.square_metres(), keep.dirty.copy()))
    return out


def check(doors):
    """Every leg beside every place of the other robot, or none."""
    from scipy import ndimage
    errors, legs, tight = [], 0, 0
    still = {s: in_sight(L.STATION[s], doors) for s in R.stations(doors)}
    ways = {}
    for u, v in L.legs(doors):
        ways[(u, v)] = ways[(v, u)][::-1] if (v, u) in ways else [in_sight(p, doors) for p in way(u, v)]
    for (u, v), views in ways.items():
        for o in [None, *R.stations(doors)]:
            others = (o,) if o else ()
            legs += 1
            base = still[o] if o else np.zeros_like(views[0])
            free = floor(doors) & ~(views[0] | base)
            lab, _ = ndimage.label(free, structure=EIGHT)
            sets = {z: np.isin(lab, [k for k in np.unique(lab[(ZONE == i) & free]) if k]) for i, z in enumerate(L.ZONES)}
            for s in views[1:]:
                free = floor(doors) & ~(s | base)
                lab, _ = ndimage.label(free, structure=EIGHT)
                sets = {z: flood(a, free, lab) for z, a in sets.items()}
            for z in L.ZONES:
                fine = {L.ZONES[i] for i in np.unique(ZONE[sets[z]])}
                coarse, _ = R.leg(R.settle(frozenset({z}), (u, *others), doors), (u, *others), 0, v, doors)
                tight += fine == set(coarse)
                if not fine <= coarse:
                    errors.append(f'{u} to {v}, other at {o}, from {z}: on the floor {sorted(fine)}, by zones {sorted(coarse)}')
    return legs, tight, errors


def main():
    from concurrent.futures import ProcessPoolExecutor
    t = time.time()
    bad = 0
    with ProcessPoolExecutor(4) as pool:
        for doors, (legs, tight, errors) in zip((False, True), pool.map(check, (False, True))):
            print(f'  {"doors shut" if doors else "circuits open"}: {legs} legs beside the other robot, {9 * legs} starts; the zones contain '
                  f'the floor\'s area in all but {len(errors)}, and are the same in {tight}')
            for e in errors[:14]:
                print('    ' + e)
            bad += len(errors)
        import course as C
        names = [(f, v) for f in C.FORMULATIONS for v in (None, L.PERSON_V)]
        for (f, v), run in zip(names, pool.map(course, *zip(*names))):
            left = run[-1][1]
            ok = (left == 0) == (f in ('pair', 'doors'))
            bad += not ok
            print(f'  {f}, a person of {f"{v} m/s" if v else "any speed"}: at the end of the course as planned {left:.1f} m2 of '
                  f'{floor(C.doors(f)).sum() * RES * RES:.1f} may still hold somebody, at the least {min(r[1] for r in run):.1f}'
                  + ('' if ok else ': NOT AS EXPECTED'))
    print(f'  {time.time() - t:.0f} s')
    sys.exit(bad > 0)


if __name__ == '__main__':
    main()
