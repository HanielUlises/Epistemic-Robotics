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
The pump hall of the shift handover, in metres, the origin at its centre.

Three pumps stand in a row from east to west, A, B and C, and the standing order
starts A first. Each has its start panel on its south face and its relief valve on
its north face, over a service alley: from the panel the pump hides the valve. The
control room is in the south-east corner and the safety office, where the permits
of suspended work are kept, in the south-west one. The day shift leaves by the
west door and the night shift comes in by the east door.
"""

import functools
import heapq
import math

HALF_X, HALF_Y, WALL_T, WALL_H = 8.0, 5.2, 0.12, 1.1
PUMPS = {'a': (3.4, 1.7), 'b': (0.0, 1.7), 'c': (-3.4, 1.7)}
PLINTH = (1.7, 1.1)
VALVE_Y, VALVE = 2.55, 0.26          # the relief valve's body, square, across the laser's plane
DOOR_Y, DOOR_W = -0.2, 1.4
ROOM_X, ROOM_Y = 4.6, -2.2           # inner walls of the two rooms
ROOM_DOOR = (5.7, 6.9)

MARK = {f'panel_{k}': (x, 0.25, math.pi / 2) for k, (x, _) in PUMPS.items()}
MARK.update({f'rear_{k}': (x, 3.45, -math.pi / 2) for k, (x, _) in PUMPS.items()})
MARK.update({
    'bench': (-6.6, 3.85, math.pi / 2), 'desk': (6.3, -4.0, -math.pi / 2), 'rack': (-6.3, -4.1, -math.pi / 2),
    'meet_d': (-0.6, -1.5, 0.0), 'meet_n': (0.6, -1.5, math.pi),
    'out_west': (-9.4, DOOR_Y, math.pi), 'out_east': (9.4, DOOR_Y, math.pi)})
RACK, DESK, BENCH = (-6.3, -4.98, 1.6, 0.26), (6.3, -4.88, 2.2, 0.40), (-6.6, 4.76, 1.8, 0.62)
VIA = {'gw': (-7.0, DOOR_Y), 'ge': (7.0, DOOR_Y), 'ow': (-6.3, -1.4), 'oe': (6.3, -1.4), 'iw': (-6.3, -3.0),
       'ie': (6.3, -3.0), 'sw': (-5.2, -0.4), 'se': (5.2, -0.4), 'nw': (-5.2, 3.45), 'ne': (5.2, 3.45),
       'mw': (-5.2, 1.7), 'me': (5.2, 1.7), 'cw': (-1.8, -0.4), 'cc': (0.0, -0.4), 'ce': (1.8, -0.4)}
SPEED, TURN, LEG = 0.23, 1.0, 1.0    # m/s, rad/s and s lost at a corner, as the runs show


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def boxes():
    """Everything a robot must keep off: (name, x, y, sx, sy, height)."""
    out = []
    ys, yn = -HALF_Y, HALF_Y
    out += [('north', 0, yn, 2 * HALF_X + WALL_T, WALL_T, WALL_H), ('south', 0, ys, 2 * HALF_X + WALL_T, WALL_T, WALL_H)]
    lo, hi = DOOR_Y - DOOR_W / 2, DOOR_Y + DOOR_W / 2
    for s, n in ((-1, 'west'), (1, 'east')):
        out.append((f'{n}_s', s * HALF_X, (ys + lo) / 2, WALL_T, lo - ys, WALL_H))
        out.append((f'{n}_n', s * HALF_X, (yn + hi) / 2, WALL_T, yn - hi, WALL_H))
        a, b = ROOM_DOOR
        out.append((f'room_{n}_side', s * ROOM_X, (ys + ROOM_Y) / 2, WALL_T, ROOM_Y - ys, WALL_H))
        out.append((f'room_{n}_in', s * (ROOM_X + a) / 2, ROOM_Y, a - ROOM_X, WALL_T, WALL_H))
        out.append((f'room_{n}_out', s * (HALF_X + b) / 2, ROOM_Y, HALF_X - b, WALL_T, WALL_H))
    for k, (x, y) in PUMPS.items():
        out.append((f'plinth_{k}', x, y, *PLINTH, 0.30))
        for s in (-1, 1):       # the screens on either side of the relief valve
            out.append((f'screen_{k}_{"w" if s < 0 else "e"}', x + s * 0.42, 2.52, 0.05, 0.54, 0.30))
    for x in (-1.7, 1.7):
        out.append((f'rail_{"w" if x < 0 else "e"}', x, 1.7, 1.7, 0.08, 0.95))
    out += [('rack', *RACK, 1.25), ('desk', *DESK, 0.80), ('bench', *BENCH, 0.62)]
    return out


def valve_box(k):
    return (f'valve_{k}', PUMPS[k][0], VALVE_Y, VALVE, VALVE, 0.44)


def box_distance(p, b):
    _, x, y, sx, sy, _ = b
    return math.hypot(max(abs(p[0] - x) - sx / 2, 0.0), max(abs(p[1] - y) - sy / 2, 0.0))


def clearance(p, q):
    """The least distance of the segment p q to anything standing in the hall, the valves included."""
    n = max(2, int(math.dist(p, q) / 0.05))
    bs = boxes() + [valve_box(k) for k in PUMPS]
    return min(box_distance((p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n), b)
               for i in range(n + 1) for b in bs)


KEEP = 0.34


@functools.lru_cache(None)
def edges():
    pts = {**{k: v[:2] for k, v in MARK.items()}, **VIA}
    out = {k: [] for k in pts}
    names = sorted(pts)
    for i, u in enumerate(names):
        for v in names[i + 1:]:
            if clearance(pts[u], pts[v]) >= KEEP:
                d = math.dist(pts[u], pts[v])
                out[u].append((v, d))
                out[v].append((u, d))
    return pts, out


@functools.lru_cache(None)
def route(u, v):
    """The places from u to v, u left out: the shortest way over the clear lines, a corner costing LEG."""
    pts, es = edges()
    heap, seen = [(0.0, u, ())], set()
    while heap:
        t, k, way = heapq.heappop(heap)
        if k == v:
            return tuple(pts[x] for x in way)
        if k in seen:
            continue
        seen.add(k)
        for x, d in es[k]:
            if x not in seen:
                heapq.heappush(heap, (t + d / SPEED + LEG + 0.5, x, way + (x,)))
    raise ValueError(f'no way from {u} to {v}')


def seconds(u, v, heading=None):
    """The time from u to v, and the turn to face what stands there."""
    p, h, t = MARK[u][:2], MARK[u][2] if heading is None else heading, 0.0
    for q in route(u, v):
        g = math.atan2(q[1] - p[1], q[0] - p[0])
        t += math.dist(p, q) / SPEED + abs(wrap(g - h)) / TURN + LEG
        p, h = q, g
    return t + abs(wrap(MARK[v][2] - h)) / TURN


if __name__ == '__main__':
    _, es = edges()
    for u, v in (('rear_a', 'bench'), ('rear_c', 'bench'), ('bench', 'out_west'), ('bench', 'rack'), ('rack', 'out_west'),
                 ('out_east', 'desk'), ('out_east', 'meet_n'), ('bench', 'meet_d'), ('meet_d', 'out_west'),
                 ('meet_n', 'desk'), ('desk', 'rack'), ('rack', 'desk'), ('desk', 'panel_a'), ('desk', 'panel_c'),
                 ('desk', 'rear_a'), ('rear_a', 'panel_a'), ('rear_a', 'panel_c')):
        print(f'{u:9s} {v:9s} {seconds(u, v):5.1f} s  {[tuple(round(c, 1) for c in p) for p in route(u, v)]}')
