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
The press hall: its geometry, its stations and its nine zones.

A corridor runs round two machine cells, and a cross aisle passes between them: two
circuits that share the aisle. The aisle meets the corridor at a north and at a south
crossing; the gate is in the south wall, by the south crossing. Each stretch of the
corridor has a service bay let into the cell beside it, where a person can stand and
is seen only from in front. Coordinates are metres, x east and y north.
"""

import math

HALF_X, HALF_Y, WALL_T, WALL_H = 7.0, 4.5, 0.12, 1.1
CELL = (0.8, 5.3, 2.8)               # |x| from, |x| to, |y| up to: the two machine cells
BAY = (1.2, 0.8)                     # the opening of a service bay and its depth
GATE_W = 1.4
RANGE = 4.6                          # m at which a watcher makes a person out
PERSON_V = 1.0                       # m/s, the fastest a technician is reckoned to move

AISLE_Y = (CELL[2] + HALF_Y) / 2     # the corridor's middle lines
AISLE_X = (CELL[1] + HALF_X) / 2

# the service bays: name -> (x, y of the opening's middle, the way into the cell)
BAYS = {'1': (-3.6, -CELL[2], (0, 1)), '2': (-CELL[1], 0.9, (1, 0)), '3': (-2.6, CELL[2], (0, -1)),
        '4': (3.6, CELL[2], (0, -1)), '5': (CELL[1], -0.9, (-1, 0)), '6': (2.6, -CELL[2], (0, 1))}

# where a robot stands, and between which places it drives in a straight line
STATION = {'c': (0.0, 0.0), 'n': (0.0, AISLE_Y), 's': (0.0, -AISLE_Y), 'nw': (-AISLE_X, AISLE_Y), 'sw': (-AISLE_X, -AISLE_Y),
           'ne': (AISLE_X, AISLE_Y), 'se': (AISLE_X, -AISLE_Y), 'dw': (-2.6, AISLE_Y), 'de': (2.6, -AISLE_Y)}

# the nine zones: the aisle, the two crossings and three stretches of corridor on either side
ZONES = ('n', 'x', 's', 'w1', 'w2', 'w3', 'e1', 'e2', 'e3')
SPOKEN = {'n': 'the north crossing', 'x': 'the cross aisle', 's': 'the south crossing', 'w1': 'aisle 1', 'w2': 'aisle 2',
          'w3': 'aisle 3', 'e1': 'aisle 4', 'e2': 'aisle 5', 'e3': 'aisle 6'}
JOIN = (('s', 'w1'), ('w1', 'w2'), ('w2', 'w3'), ('w3', 'n'), ('n', 'e1'), ('e1', 'e2'), ('e2', 'e3'), ('e3', 's'), ('n', 'x'), ('x', 's'))
# the two fire doors: each shuts the corridor between two zones, and leaves a dead end with a
# station in it, before the service bay
DOORS = {'west': ('w3', 'n'), 'east': ('e3', 's')}


def legs(doors=False):
    """The legs a robot can drive, between two stations, and the zone each goes through."""
    out = {('s', 'sw'): 'w1', ('sw', 'nw'): 'w2', ('n', 'ne'): 'e1', ('ne', 'se'): 'e2', ('n', 'c'): 'x', ('c', 's'): 'x',
           ('nw', 'dw' if doors else 'n'): 'w3', ('se', 'de' if doors else 's'): 'e3'}
    return {**out, **{(v, u): z for (u, v), z in out.items()}}


DOOR_AT = {'west': (-CELL[0], AISLE_Y), 'east': (CELL[0], -AISLE_Y)}
GATE = (0.0, -HALF_Y)
OUT = (0.0, -HALF_Y - 1.6)


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def zone(x, y):
    """The zone a point of the floor belongs to; a service bay belongs to its aisle."""
    c0, c1, cy = CELL
    if abs(x) < c0:
        return 'n' if y > cy else 's' if y < -cy else 'x'
    side = 'w' if x < 0 else 'e'
    if abs(x) > c1:
        return side + '2'
    for k, (bx, by, d) in BAYS.items():
        if d[0] and in_bay(k, x, y):
            return side + '2'
    south = y < 0
    return side + (('1' if south else '3') if side == 'w' else ('3' if south else '1'))


def in_bay(k, x, y):
    bx, by, (dx, dy) = BAYS[k]
    w, d = BAY
    u, v = (x - bx) * dx + (y - by) * dy, abs((x - bx) * dy) + abs((y - by) * dx)
    return -0.01 <= u <= d and v <= w / 2


def is_open(x, y):
    """Whether a point is floor: inside the walls and not in a machine cell, its bays apart."""
    if abs(x) >= HALF_X - WALL_T / 2 or abs(y) >= HALF_Y - WALL_T / 2:
        return False
    if CELL[0] < abs(x) < CELL[1] and abs(y) < CELL[2]:
        return any(in_bay(k, x, y) for k in BAYS)
    return True


def cell_boxes():
    """The two machine cells as boxes round their bays: (name, x, y, sx, sy)."""
    out = []
    c0, c1, cy = CELL
    w, d = BAY
    for side, s in (('w', -1), ('e', 1)):
        bays = {k: v for k, v in BAYS.items() if v[0] * s > 0}
        end = next(v for v in bays.values() if v[2][0])       # the bay on the short side
        south = next(v for v in bays.values() if v[1] == -cy)
        north = next(v for v in bays.values() if v[1] == cy)
        x0, x1 = c0, c1 - d                                    # the core, short of the end bay
        ys0, ys1 = -cy + d, cy - d
        out.append((f'cell_{side}_core', s * (x0 + x1) / 2, 0.0, x1 - x0, ys1 - ys0))
        for name, bay, y in (('s', south, (-cy + ys0) / 2), ('n', north, (cy + ys1) / 2)):
            a, b = sorted((abs(bay[0]) - w / 2, abs(bay[0]) + w / 2))
            for i, (p, q) in enumerate(((x0, a), (b, c1))):
                out.append((f'cell_{side}_{name}{i}', s * (p + q) / 2, y, q - p, d))
        for i, (p, q) in enumerate(((ys0, end[1] - w / 2), (end[1] + w / 2, ys1))):
            out.append((f'cell_{side}_end{i}', s * (x1 + c1) / 2, (p + q) / 2, d, q - p))
    return out


def boxes(doors=False):
    """Everything that stands in the hall: (name, x, y, sx, sy)."""
    side = HALF_X - GATE_W / 2
    out = [('wall_n', 0, HALF_Y, 2 * HALF_X + WALL_T, WALL_T), ('wall_w', -HALF_X, 0, WALL_T, 2 * HALF_Y - WALL_T),
           ('wall_e', HALF_X, 0, WALL_T, 2 * HALF_Y - WALL_T), ('gate', 0, -HALF_Y, GATE_W, WALL_T)]
    out += [(f'wall_s{"we"[s > 0]}', s * (GATE_W + side) / 2, -HALF_Y, side, WALL_T) for s in (-1, 1)]
    out += cell_boxes()
    if doors:
        w = HALF_Y - CELL[2]
        out += [(f'door_{k}', x, y, 0.08, w - WALL_T / 2) for k, (x, y) in DOOR_AT.items()]
    return out


def box_distance(p, b):
    _, x, y, sx, sy = b
    return math.hypot(max(abs(p[0] - x) - sx / 2, 0.0), max(abs(p[1] - y) - sy / 2, 0.0))


if __name__ == '__main__':
    print('stations', {k: tuple(round(c, 2) for c in v) for k, v in STATION.items()})
    print(len(boxes()), 'boxes; a circuit is', round(2 * (AISLE_X + 2 * AISLE_Y), 1), 'm long')
