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
The hall of a secret told in the open.

A seven-sided hall with a bay in every corner. A covered crate stands in each
bay, and before each bay a mark where a robot stops. Robots a and b wait in
docks at two of the walls, between two bays; robot c waits in the middle of the hall,
from where its laser sees every mark. The gate, in the south wall, is where c
leaves.

Bays are numbered 1 to 7 clockwise from the north. All lengths are metres.
"""

import math

N = 7
BAYS = tuple(range(1, N + 1))
MARK_R = 3.4                 # the marks' circle
CRATE_R = 4.4                # the crates'
DOCK_R = 4.35
WALL_R = 5.10                # the walls' distance from the middle
WALL_T = 0.14
WALL_H = 0.95
GATE_W = 1.3
PALLET = 0.62                # a pallet's side, solid and as tall as a laser sees
CRATE = 0.24
COVER = 0.40
SKEW = math.radians(10.0)    # a dock stands off the middle of its gap, so that c
                             # hides no mark from it
OUT_Y = -7.3                 # where c ends up, beyond the gate


def bay_angle(k):
    return math.pi / 2 - 2 * math.pi * (k - 1) / N


def polar(r, t):
    return (r * math.cos(t), r * math.sin(t))


MARK = {k: polar(MARK_R, bay_angle(k)) for k in BAYS}
CRATES = {k: polar(CRATE_R, bay_angle(k)) for k in BAYS}
_GAP = {'a': bay_angle(5.5) - SKEW, 'b': bay_angle(2.5) + SKEW}
DOCK = {r: polar(DOCK_R, t) for r, t in _GAP.items()}
DOCK['c'] = (0.0, 0.0)
FACING = {'a': _GAP['a'] + math.pi, 'b': _GAP['b'] + math.pi, 'c': math.pi / 2}
ROBOTS = ('a', 'b', 'c')
GATE = (0.0, -WALL_R)


def wrap(t):
    return (t + math.pi) % (2 * math.pi) - math.pi


def segment_distance(p, a, b):
    lx, ly = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * lx + (p[1] - a[1]) * ly) / max(lx * lx + ly * ly, 1e-12)
    t = min(1.0, max(0.0, t))
    return math.hypot(a[0] + t * lx - p[0], a[1] + t * ly - p[1])


KEEP = 0.60                  # m from c's post to a leg driven while c stands there
DETOUR = 0.85                # m from it to the place such a leg is taken through


def leg(p, q):
    """The places from p to q, p left out: q alone, or first a place that keeps the leg off c."""
    lx, ly = q[0] - p[0], q[1] - p[1]
    n = math.hypot(lx, ly)
    if segment_distance((0.0, 0.0), p, q) >= KEEP:
        return [q]
    side = (p[0] * ly - p[1] * lx) / n          # signed distance of the middle from the line
    ux, uy = ly / n, -lx / n
    s = 1.0 if side >= 0 else -1.0
    return [(s * DETOUR * ux, s * DETOUR * uy), q]


def path(places):
    """The corners of a drive through the places, in order, with c at its post."""
    out = [places[0]]
    for q in places[1:]:
        out += leg(out[-1], q)
    return out


def walls():
    """(cx, cy, length, yaw) of the seven walls. The south one, with the gate in its middle, is
    the one whose centre is GATE."""
    side = 2 * WALL_R * math.tan(math.pi / N) + WALL_T
    return [(*polar(WALL_R, bay_angle(k + 0.5)), side, bay_angle(k + 0.5) + math.pi / 2) for k in BAYS]


def corners():
    r = WALL_R / math.cos(math.pi / N)
    return [polar(r, bay_angle(k)) for k in BAYS]
