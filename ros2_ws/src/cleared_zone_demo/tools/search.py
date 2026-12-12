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
Who can clear the hall: the contaminated set, and the plans over it.

    search.py              what one robot and what two can do, circuits open and doors shut

What the robots know at any time is a set of zones: those where, for all that has been
seen, a person could still be. Seen from the outside it is a contaminated set. A robot
that drives a leg between two stations has the whole width of the corridor in sight all
the way, so nobody passes it; what is ahead of it is pushed on, and what is behind it
is as clean as what it left behind. A person is reckoned to move as fast as they like:
from a contaminated zone every zone they could reach without passing a robot becomes
contaminated. A robot standing at a corner shuts the corridor there; one at a crossing
sees the crossing whole; one in the middle of the cross aisle sees the aisle and both
crossings; before the bay of a dead end it sees the dead end whole. tools/area.py holds this against the hall's floor.
"""

import argparse
import collections
import functools
import itertools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402

ALL = frozenset(L.ZONES)
SEES = {'c': {'n', 'x', 's'}, 'n': {'n'}, 's': {'s'}, 'dw': {'w3'}, 'de': {'e3'}}                 # zones in sight whole from a station
SHUTS = {'nw': ('w2', 'w3'), 'sw': ('w1', 'w2'), 'ne': ('e1', 'e2'), 'se': ('e2', 'e3')}


def watched(at):
    return frozenset(z for p in at if p in SEES for z in SEES[p])


def joined(at, doors):
    """The joins between zones that nobody shuts: a corner robot shuts one, a fire door another."""
    shut = {frozenset(SHUTS[p]) for p in at if p in SHUTS}
    if doors:
        shut |= {frozenset(d) for d in L.DOORS.values()}
    return [j for j in L.JOIN if frozenset(j) not in shut]


def spread(dirty, joins, blocked):
    """Everything reachable from the dirty places without entering a blocked one."""
    out = {z for z in dirty if z not in blocked}
    grown = True
    while grown:
        grown = False
        for u, v in joins:
            for p, q in ((u, v), (v, u)):
                if p in out and q not in out and q not in blocked:
                    out.add(q)
                    grown = True
    return out


@functools.lru_cache(None)
def settle(dirty, at, doors):
    """The contaminated set once the robots stand at `at`."""
    return frozenset(spread(dirty, joined(at, doors), watched(at)))


@functools.lru_cache(None)
def reach(z, u, v, others, doors):
    """Where a person in zone z when a robot sets out from u may be, unseen, once it stands at v."""
    mid = L.legs(doors)[(u, v)]
    start = watched((u, *others))
    if z in start:
        return frozenset()
    # the leg's zone is cut in two at the robot: what lies ahead of it, and what it has left behind
    back = {q for q in SHUTS[u] if q != mid} if u in SHUTS else {u} if u in ('n', 's') else {'n', 's'} - {v}
    split = []
    for p, q in joined(others, doors):
        if mid in (p, q):
            o = q if p == mid else p
            p, q = o, ('behind' if o in back else 'ahead')
        split.append((p, q))
    seen = set(watched(others)) | ({'behind', 'ahead'} if mid in watched(others) else set())
    where = spread({'ahead' if z == mid else z}, split, seen)
    out = {mid if q == 'behind' else q for q in where if q != 'ahead'}
    return frozenset(out - watched((v, *others)))


@functools.lru_cache(None)
def leg(dirty, at, i, v, doors):
    """The contaminated set after robot i drives from where it is to v."""
    others = tuple(p for k, p in enumerate(at) if k != i)
    out = set()
    for z in dirty:
        out |= reach(z, at[i], v, others, doors)
    new = tuple(v if k == i else p for k, p in enumerate(at))
    return settle(frozenset(out), new, doors), new


def stations(doors):
    return sorted({u for u, _ in L.legs(doors)})


def moves(p, doors):
    return [v for (u, v) in L.legs(doors) if u == p]


def plan(start, doors, blocked=lambda i, u, v, at: False):
    """The shortest sequence of legs that leaves nothing contaminated, or None and the states tried."""
    s = (settle(ALL, start, doors), start)
    back, queue = {s: None}, collections.deque([s])
    while queue:
        dirty, at = state = queue.popleft()
        if not dirty:
            out = []
            while back[state]:
                state, step = back[state]
                out.append(step)
            return out[::-1], len(back)
        for i, p in enumerate(at):
            for v in moves(p, doors):
                if v in at or blocked(i, p, v, at):
                    continue
                n = leg(dirty, at, i, v, doors)
                if n not in back:
                    back[n] = (state, (i, p, v))
                    queue.append(n)
    return None, len(back)


def least(start, doors):
    """The smallest contaminated set a team can reach."""
    s = (settle(ALL, start, doors), start)
    seen, queue, best = {s}, collections.deque([s]), s
    while queue:
        dirty, at = queue.popleft()
        if len(dirty) < len(best[0]):
            best = (dirty, at)
        for i, p in enumerate(at):
            for v in moves(p, doors):
                if v not in at:
                    n = leg(dirty, at, i, v, doors)
                    if n not in seen:
                        seen.add(n)
                        queue.append(n)
    return best, len(seen)


def trace(start, steps, doors):
    dirty, at = settle(ALL, start, doors), start
    yield None, dirty, at
    for i, u, v in steps:
        dirty, at = leg(dirty, at, i, v, doors)
        yield (i, u, v), dirty, at


def main():
    ap = argparse.ArgumentParser()
    ap.parse_args()
    for n, doors in ((1, False), (1, True), (2, False), (2, True)):
        tried, found = 0, []
        for start in itertools.combinations(stations(doors), n):
            p, k = plan(start, doors)
            tried += k
            if p is not None:
                found.append((len(p), start, p))
        what = f'{n} robot{"s" * (n > 1)}, circuits {"cut by the two fire doors" if doors else "open"}'
        if not found:
            (dirty, at), _ = min((least((p,), doors) for p in stations(doors)), key=lambda r: len(r[0][0]))
            print(f'{what}: no plan from any start, {tried} states exhausted; at the best {len(dirty)} of 9 zones stay '
                  f'contaminated, with the robot at {at[0]}')
            continue
        m, start, p = min(found)
        print(f'{what}: {len(found)} starts have a plan; the shortest is {m} legs from {start}')
        for step, dirty, at in trace(start, p, doors):
            print(f'    {"start" if step is None else "robot " + "ab"[step[0]] + ": " + step[1] + " to " + step[2]:22s} at {",".join(at):6s} '
                  f'contaminated: {" ".join(sorted(dirty)) or "nothing"}')


if __name__ == '__main__':
    main()
