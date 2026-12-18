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
Every policy checked against the domain's own semantics.

    policy_check.py [--out DIR]

Each formulation's policy is replayed, along every branch, through the product update of
the task plank grounds (the repository's tools/plan_trace.py, an implementation independent
of ePlanSys's and Aletheia's), beside the contaminated sets of tools/search.py. At every
node of the branch on which nobody has been seen:

  1. the action applies: its designated events' preconditions cover the designated worlds,
     the guard of the start among them;
  2. the zones the technician may be in for all a robot knows are the contaminated set, for
     each robot, and being out of the hall is always among the possibilities;
  3. so K_r out is equivalent to the set being empty.

Where the technician has been seen every robot knows it, and after they have left, that the
hall is empty. Every leaf meets its formulation's goal.

Last, the checklist's course is replayed in the domain cleared-zone-pair, in which the
technician moves: the legs apply, the guard of the start does not, and the zones left are
those tools/search.py gives.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for up in ('../../../../tools', '../../../tools'):
    p = os.path.realpath(os.path.join(HERE, up))
    if os.path.exists(os.path.join(p, 'plan_trace.py')):
        sys.path.insert(0, p)
import course as C  # noqa: E402
import layout as L  # noqa: E402
import model as M  # noqa: E402
import plan as P  # noqa: E402
import search as R  # noqa: E402
from model_check import Model, extensions, model_of  # noqa: E402
from plan_trace import convert, update as product  # noqa: E402

PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIB = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))
INSTANCE = {'one': 'one-patrol'}


def load(f, out):
    name, kind = INSTANCE.get(f, f), f
    subprocess.run([PLANK, 'export', '-d', os.path.join(out, f'cleared-zone-{kind}.epddl'), '-p',
                    os.path.join(out, 'instances', f'{name}.epddl'), '-l', LIB,
                    os.path.join(out, 'cleared-zone-lib.epddl'), '-o', os.path.join(out, name)],
                   check=True, capture_output=True)
    return json.load(open(os.path.join(out, name, f'{name}.json')))


def contract(m, agents):
    """The model up to bisimulation: a leg multiplies the worlds by its events, and most of them are alike."""
    cls, n = {w: frozenset(m.labels[w]) for w in m.worlds}, 0
    while len(set(cls.values())) > n:
        n = len(set(cls.values()))
        ids = {}
        cls = {w: ids.setdefault((cls[w], *(frozenset(cls[v] for v in m.image(r, w)) for r in agents)), len(ids)) for w in m.worlds}
    one = {}
    for w in m.worlds:
        one.setdefault(cls[w], w)
    return Model([f'v{k}' for k in one], {r: {f'v{k}': {f'v{cls[v]}' for v in m.image(r, w)} for k, w in one.items()} for r in agents},
                 {f'v{k}': m.labels[w] for k, w in one.items()}, {f'v{cls[w]}' for w in m.designated})


def update(m, act, agents, events):
    return contract(product(m, act, agents, events)[0], agents)


def zone_of(m, w):
    return next((z for z in L.ZONES if f'in-{z}' in m.labels[w]), 'out' if 'out' in m.labels[w] else 'found')


def possible(m, r):
    """What the technician's place may be for all r knows, over the designated worlds."""
    return {zone_of(m, v) for w in m.designated for v in m.image(r, w)}


class Checker:

    def __init__(self, f, task, course=None):
        self.f, self.task = f, task
        self.agents, self.goal = task['language']['agents'], convert(task['goal'])
        self.team = C.TEAM[course or f]
        self.nodes, self.leaves, self.errors, self.sizes = 0, 0, [], []

    def err(self, h, text):
        self.errors.append(f'{self.f} after {h[-3:]}: {text}')

    def expected(self, dirty, at, a):
        """The contaminated set after a leg, with everybody moving, or nobody in the checklist's own model."""
        kind, r = a.split('_')[0], a.split('_')[1]
        _, u, v = kind.split('-')
        if self.f == 'checklist':
            seen = {L.legs()[(u, v)]} | {p for p in (u, v) if p in ('n', 's')}
            return frozenset(dirty) - seen, tuple(v if x == r else p for x, p in zip(self.team, at))
        return R.leg(dirty, at, self.team.index(r), v, C.doors(self.f))

    def applies(self, act, m, h, a):
        covered = set()
        for e in act['designated']:
            phi = convert(act['preconditions'][e])
            covered |= extensions(m, phi)[phi]
        if not m.designated <= covered:
            self.err(h, f'{a} does not apply')
            return False
        return True

    def compare(self, m, h, dirty):
        self.nodes += 1
        self.sizes.append(len(m.worlds))
        for r in self.agents:
            got = possible(m, r)
            if got != set(dirty) | {'out'}:
                self.err(h, f'{r} holds {sorted(got)} possible, and the contaminated set is {sorted(dirty)}')
            if (got == {'out'}) != (not dirty):
                self.err(h, 'knowing the hall to be empty and an empty contaminated set part')

    def walk(self, node, m, h, dirty, at):
        """dirty is None once the technician has been seen."""
        for i, (a, branches) in enumerate(node):
            act = self.task['actions'][a]
            if not self.applies(act, m, h, a):
                return
            if branches is None:
                m = update(m, act, self.agents, act['designated'])
                h = h + [a]
                self.nodes += 1
                if a.startswith('see-out'):
                    for r in self.agents:
                        if possible(m, r) != {'out'}:
                            self.err(h, f'{r} does not know the technician to be out')
                continue
            events = list(act['events'])
            unseen = [e for e in act['designated'] if e != events[P.FOUND]]
            for ev, sub in branches.items():
                phi = {e: convert(act['preconditions'][e]) for e in act['designated']}
                chosen = [events[P.FOUND]] if ev == P.FOUND else unseen
                chosen = [e for e in chosen if m.designated & extensions(m, phi[e])[phi[e]]]
                if not chosen:
                    self.err(h, f'{a} never turns out {ev}')
                    continue
                m2 = update(m, act, self.agents, chosen)
                h2 = h + [f'{a}:{ev}']
                if dirty is None or ev == P.FOUND:
                    self.nodes += 1
                    for r in self.agents:
                        for w in m2.designated:
                            if not all('found' in m2.labels[v] for v in m2.image(r, w)):
                                self.err(h2, f'{r} does not know that the technician has been seen')
                    self.walk(sub, m2, h2, None, at)
                else:
                    d2, at2 = self.expected(dirty, at, a)
                    self.compare(m2, h2, d2)
                    self.walk(sub, m2, h2, d2, at2)
            return
        self.leaves += 1
        if not m.designated <= extensions(m, self.goal)[self.goal]:
            self.err(h, 'the goal does not hold')

    def begin(self):
        m, at = model_of(self.task['initial-state']), ('s',) * len(self.team)
        dirty = R.ALL - {'s'} if self.f == 'checklist' else R.settle(R.ALL, at, C.doors(self.f))
        self.compare(m, [], dirty)
        return m, dirty, at


def checklist_among_moving(task):
    """The checklist's legs in the domain in which the technician moves, and the guard of its start.

    There no leg ends where the other robot stands, so a's last leg, to the north crossing, comes
    here after b has gone through it to the cross aisle."""
    c = Checker('pair', task)
    m, dirty, at = c.begin()
    legs = [x for group in C.groups('checklist') for x in group]
    legs.append(legs.pop(next(i for i, x in enumerate(legs) if x == ('a', 'ne', 'n'))))
    h, sets = [], [len(dirty)]
    for r, u, v in legs:
        a = C.leg_name('pair', r, u, v)
        act = task['actions'][a]
        if not c.applies(act, m, h, a):
            break
        phi = {e: convert(act['preconditions'][e]) for e in act['designated']}
        m = update(m, act, c.agents, [e for e in act['designated'] if e != list(act['events'])[P.FOUND]
                                      and m.designated & extensions(m, phi[e])[phi[e]]])
        dirty, at = R.leg(dirty, at, 'ab'.index(r), v, False)
        h.append(a)
        c.compare(m, h, dirty)
        sets.append(len(dirty))
    start = task['actions']['start_b_a']
    phi = convert(start['preconditions'][start['designated'][0]])
    return c, dirty, sets, h, bool(m.designated <= extensions(m, phi)[phi])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out')
    a = ap.parse_args()
    out = a.out or tempfile.mkdtemp()
    M.write(out)
    bad = 0
    tasks = {f: load(f, out) for f in C.FORMULATIONS}
    for f in C.FORMULATIONS:
        c = Checker(f, tasks[f])
        m, dirty, at = c.begin()
        c.walk(P.policy(f), m, [], dirty, at)
        print(f'  {f:9s}: {c.nodes} nodes, {c.leaves} leaves, at most {max(c.sizes)} worlds; at every node the zones each '
              f'robot holds possible are the contaminated set; {len(c.errors)} errors')
        for e in c.errors[:6]:
            print('    ' + e)
        bad += len(c.errors)
    c, dirty, sets, h, guard = checklist_among_moving(tasks['pair'])
    print(f'  the checklist\'s course where the technician moves: its {len(h)} legs leave {sets[1:]} zones '
          f'contaminated; at the end the guard of the start {"HOLDS" if guard else "fails"}; {len(c.errors)} errors')
    for e in c.errors[:6]:
        print('    ' + e)
    sys.exit(bad + len(c.errors) + guard > 0)


if __name__ == '__main__':
    main()
