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
Who drives where: the course of each formulation, its steps and its times.

    course.py               each course, its legs and what it takes

A course is a list of groups of legs; the legs of a group are driven side by side, one by
each robot, and a group begins when the one before it has ended.

  checklist   two robots share the aisles out and look at each of them once
  one         a single robot goes round both circuits twice
  pair        two robots, by the plan tools/search.py finds with the circuits open
  doors       a single robot, by the plan it finds with the two fire doors shut
"""

import bisect
import functools
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402
import search as R  # noqa: E402

FORMULATIONS = ('checklist', 'one', 'pair', 'doors')
TEAM = {'checklist': 'ab', 'one': 'a', 'pair': 'ab', 'doors': 'a'}
SPEED = 0.26                 # m/s, a Waffle's
TURN, LEG = 1.0, 1.4         # rad/s of a turn on the spot, s that starting and stopping add to a leg
LOOK = 0.4                   # s a robot stands at the end of a leg before it says what it saw


def doors(f):
    return f == 'doors'


def _chain(stops):
    return [[('a', u, v)] for u, v in zip(stops, stops[1:])]


@functools.lru_cache(None)
def groups(f):
    if f == 'checklist':
        a, b = ('s', 'se', 'ne', 'n'), ('s', 'sw', 'nw', 'n')
        return tuple(tuple((r, p[i], p[i + 1]) for r, p in (('a', a), ('b', b))) for i in range(3)) + ((('b', 'n', 'c'),),)
    if f == 'one':
        once = ['s', 'se', 'ne', 'n', 'c', 's', 'sw', 'nw', 'n', 'c']
        return tuple(tuple(g) for g in _chain(once + once + ['s']))
    team = TEAM[f]
    steps, _ = R.plan(('s',) * len(team), doors(f))
    return tuple(((team[i], u, v),) for i, u, v in steps)


def dock(f, r):
    """Where a robot stands when the run begins: two of them share the south crossing."""
    x, y = L.STATION['s']
    if len(TEAM[f]) == 1:
        return (x, y)
    return (x + (0.45 if r == 'a' else -0.45), y)          # b sets out to the west


def place(f, r, u, first=False):
    """A station as robot r takes it."""
    if first:
        return dock(f, r)
    x, y = L.STATION[u]
    if f == 'checklist' and u == 'n':
        return (x + (0.45 if r == 'a' else -0.45), y)
    return (x, y)


def legs(f):
    """[(group, robot, u, v, from, to)] in the order of the course."""
    out, seen = [], set()
    where = {r: dock(f, r) for r in TEAM[f]}
    for g, group in enumerate(groups(f)):
        for r, u, v in group:
            q = place(f, r, v)
            out.append((g, r, u, v, where[r], q))
            where[r] = q
            seen.add(r)
    return out


def leg_seconds(p, q, yaw):
    g = math.atan2(q[1] - p[1], q[0] - p[0])
    return abs(L.wrap(g - yaw)) / TURN, math.dist(p, q) / SPEED + LEG, g


@functools.lru_cache(None)
def timeline(f, dt=0.2):
    """Where the robots are at every dt of the course as planned: [(t, {robot: (x, y, yaw)}, group)]."""
    pose = {r: (*dock(f, r), math.pi / 2) for r in TEAM[f]}
    out, t = [(0.0, dict(pose), 0)], 0.0
    all_legs = legs(f)
    for g in range(len(groups(f))):
        mine = [x for x in all_legs if x[0] == g]
        plan = {}
        for _, r, u, v, p, q in mine:
            turn, drive, yaw = leg_seconds(p, q, pose[r][2])
            plan[r] = (turn, drive, pose[r][2], yaw, p, q)
        end = max(a + b for a, b, *_ in plan.values()) + LOOK
        n = max(1, round(end / dt))
        for i in range(1, n + 1):
            s = i * dt
            now = dict(pose)
            for r, (turn, drive, y0, y1, p, q) in plan.items():
                if s < turn:
                    now[r] = (*p, L.wrap(y0 + L.wrap(y1 - y0) * s / turn))
                else:
                    k = min(1.0, max(0.0, (s - turn) / drive))
                    now[r] = (p[0] + (q[0] - p[0]) * k, p[1] + (q[1] - p[1]) * k, y1)
            out.append((t + s, now, g))
        t += n * dt
        for r, (_, _, _, y1, _, q) in plan.items():
            pose[r] = (*q, y1)
    return tuple(out)


def seconds(f):
    return timeline(f)[-1][0]


def leg_name(f, r, u, v):
    """The grounded epistemic action of a leg."""
    kind = 'check' if f == 'checklist' else 'sweep'
    other = '_' + ('b' if r == 'a' else 'a') if len(TEAM[f]) == 2 and kind == 'sweep' else ''
    return f'{kind}-{u}-{v}_{r}{other}'


def script(f, p, q):
    """The steps of a leg. Where the robots' knowledge is one, a sight by either ends the leg; on the
    checklist each robot answers for its own part."""
    key = 'found' if f == 'checklist' else 'seen'
    return [f'watch {key}=yes', f'go {q[0]:.3f} {q[1]:.3f}', f'wait {LOOK}', f'await {key} 0.0 no']


def at(f, t):
    """The robots' places at time t of the course."""
    tl = timeline(f)
    i = min(len(tl) - 1, bisect.bisect_left([x[0] for x in tl], t))
    return tl[i][1]


if __name__ == '__main__':
    for name in FORMULATIONS:
        print(f'{name}: {len(legs(name))} legs in {len(groups(name))} groups, {seconds(name):.0f} s')
        print('   ', ' '.join('+'.join(f'{r}:{u}-{v}' for r, u, v in g) for g in groups(name)))
