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
What each action is, step by step, for src/robot_node.cpp, and how long the steps take.

    steps.py                every action of every formulation, with its time

An action's script is a list of steps in the node's language. The places come from
tools/layout.py. d's scripts depend on the state it leaves the hall in, which it knows;
n's on whether its round takes in the safety office, which is n's own habit.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402

READ = 3.0          # s at the bench or the rack
EXCHANGE = 2.5      # s an utterance and the pause after it take
WAITED = 4.0        # s d waits to be read back to before it takes it that nothing has come
NIGHT = 330.0       # s of simulated time at which pump B trips, in every run


def origin(robot, state):
    """Where a robot stands when the run begins, and which way it looks."""
    if robot == 'd':
        return L.MARK[f'rear_{state if state != "none" else "b"}']
    x, y, _ = L.MARK['out_east']
    return (x, y, math.pi)


def drive(u, v, door=None):
    """The steps from u to v. A door is opened on the way before the last leg but none, and shut behind."""
    pts = list(L.route(u, v))
    out = [f'go {x:.3f} {y:.3f}' for x, y in pts]
    if door:
        out[-1:-1] = [f'say /plant open {door}', 'wait 1.5']
        out.append(f'say /plant shut {door}')
    return out


def look(mark):
    """A turn to what stands before a mark."""
    x, y, h = L.MARK[mark]
    return [f'face {x + math.cos(h):.3f} {y + math.sin(h):.3f}']


def scripts(f, state, checks):
    """The scripts of a run: action -> (steps, the place it ends at)."""
    rear = f'rear_{state if state != "none" else "b"}'
    last = {'note': 'rack', 'handover': 'meet_d'}.get(f, 'bench')
    n_at = {'handover': 'meet_n', 'note': 'desk', 'inspect': 'rear_a'}.get(f, 'ge')
    s = {
        'stow': drive(rear, 'bench') + look('bench') + [f'wait {READ}', 'say /plant put bench', 'wait 1.0'],
        'write': drive('bench', 'rack') + look('rack') + [f'wait {READ}', f'say /plant card {state}', 'wait 1.0'],
        'leave': drive(last, 'out_west', 'west'),
        'meet_d': drive('bench', 'meet_d') + look('meet_d'),
        'tell': ['say /link d tell', f'await tell {WAITED}', f'wait {EXCHANGE}'],
        'arrive': ['say /plant open east', 'wait 1.5', 'go {:.3f} {:.3f}'.format(*L.VIA['ge']), 'say /plant shut east'],
        'meet_n': drive('ge', 'meet_n') + look('meet_n'),
        # if d hears nothing the outcome comes from the link when d has waited WAITED seconds
        'answer': ['say /link n answer', f'await answer {WAITED + 3.0}', f'wait {EXCHANGE}'],
        'round': ((drive('ge', 'rack') + look('rack') + [f'wait {READ}', 'await rack 6.0'] + drive('rack', 'desk') if checks
                   else drive('ge', 'desk') + ['await rack 0.1 passes']) + look('desk')),
        'trip': (drive(n_at, 'desk') + look('desk') if n_at != 'desk' else []) + [
            f'until {NIGHT}', 'say /plant trip b', 'await tripped 5.0', 'wait 1.0'],
    }
    if f == 'inspect':
        for k in 'ac':
            s[f'inspect-{k}'] = drive('ge', f'rear_{k}') + look(f'rear_{k}') + [f'await valve-{k} 10.0', 'wait 1.0']
    for k in 'ac':
        s[f'start-{k}'] = drive('desk', f'panel_{k}') + look(f'panel_{k}') + [
            'wait 1.0', f'say /plant start {k}', f'await pump-{k} 10.0', 'wait 4.0']
    return s


def seconds(steps, pose):
    """How long a script takes from a pose, and the pose it ends at, as the runs show robots to drive.
    An await is taken to be answered at once."""
    x, y, h = pose
    t = 0.0
    for s in steps:
        w = s.split()
        if w[0] in ('go', 'face'):
            gx, gy = float(w[1]), float(w[2])
            g = math.atan2(gy - y, gx - x)
            t += abs(L.wrap(g - h)) / L.TURN
            h = g
            if w[0] == 'go':
                t += math.hypot(gx - x, gy - y) / L.SPEED + L.LEG
                x, y = gx, gy
        elif w[0] == 'wait':
            t += float(w[1])
        elif w[0] == 'await' and w[1].startswith('pump-'):
            t += 2.5
    return t, (x, y, h)


def main():
    for f in ('silent', 'note', 'handover', 'inspect'):
        for checks in ((True, False) if f == 'note' else (False,)):
            print(f, 'with the office in the round' if checks else '')
            for state in ('a', 'c', 'none'):
                s = scripts(f, state, checks)
                out = []
                for a, begin in (('stow', origin('d', state)), ('write', L.MARK['bench']), ('meet_d', L.MARK['bench']),
                                 ('arrive', origin('n', state)), ('meet_n', (*L.VIA['ge'], math.pi)),
                                 ('round', (*L.VIA['ge'], math.pi)), ('trip', L.MARK['desk']), ('start-a', L.MARK['desk'])):
                    out.append(f'{a} {seconds([x for x in s[a] if not x.startswith("until")], begin)[0]:.0f}')
                print('  ', state, ', '.join(out))


if __name__ == '__main__':
    main()
