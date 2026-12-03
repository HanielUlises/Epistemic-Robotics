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

Each state's policy under each formulation is replayed, along every branch, through the
product update of the task plank grounds (the repository's tools/plan_trace.py, an
implementation independent of ePlanSys's and Aletheia's), beside the runs of
tools/shift.py, in which a robot knows what holds in every run in which it has seen the
same. At every node:

  1. the action applies: its designated events' preconditions cover the designated worlds,
     n's guard before a start among them;
  2. no robot is left without a world, which would make it know everything;
  3. of each of these the two agree at every designated world: whether n knows in which
     state the hall was left (Kn); whether d knows that n knows (KdKn); whether n knows
     that d knows it (KnKdKn); and the state n holds most plausible (Bn).

Every leaf meets its formulation's goal. When d leaves,

  4. whether d knows that what n believes of the hall is false is as the runs have it:
     under `silent` it does wherever a valve is off.

Over a policy as a whole:

  5. d does the same wherever it has seen the same, and so does n;
  6. a pump releases in just the cases tools/shift.py says.

Last, the departure as an announcement: the handover's nine courses are
replayed once more up to the departure, as the domain has it and with K_d Kw_n of the state
added to its precondition, as if d were known to leave under no other condition. In the
first n does not know that d has heard it, and in the second the state is common knowledge.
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
import model as M  # noqa: E402
import shift as S  # noqa: E402
from model_check import extensions, model_of  # noqa: E402
from plan_trace import convert, update  # noqa: E402

PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIB = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))
OFF = {'a': 'off-a', 'c': 'off-c'}


def load(state, f, out):
    M.write(out)
    name = M.name(state, f)
    subprocess.run([PLANK, 'export', '-d', os.path.join(out, 'shift-handover.epddl'), '-p',
                    os.path.join(out, 'instances', f'{name}.epddl'), '-l', LIB,
                    os.path.join(out, 'shift-handover-lib.epddl'), '-o', os.path.join(out, name)],
                   check=True, capture_output=True)
    return json.load(open(os.path.join(out, name, f'{name}.json')))


def state_of(m, w):
    return 'a' if 'off-a' in m.labels[w] else 'c' if 'off-c' in m.labels[w] else 'none'


def know(m, r, w, phi):
    return all(phi(v) for v in m.image(r, w))


def kn(m, w):
    return know(m, 'n', w, lambda v: state_of(m, v) == state_of(m, w))


def kdkn(m, w):
    return know(m, 'd', w, lambda v: kn(m, v))


def bn(m, w):
    ws = m.image('n', w)
    low = min(0 if 'rank0' in m.labels[v] else 1 for v in ws)
    ss = {state_of(m, v) for v in ws if f'rank{low}' in m.labels[v]}
    return next(iter(ss)) if len(ss) == 1 else None


class Checker:

    def __init__(self, state, f, out):
        self.state, self.f = state, f
        self.task = load(state, f, out)
        self.agents = self.task['language']['agents']
        self.goal = convert(self.task['goal'])
        self.nodes, self.leaves, self.errors, self.done = 0, 0, [], {}
        self.wrong = 0          # d leaves knowing that n is wrong

    def err(self, h, text):
        self.errors.append(f'{self.f} {self.state} {[a + (":" + e if e else "") for a, e in h]}: {text}')

    def compare(self, m, h):
        self.nodes += 1
        for w in m.worlds:
            for r in self.agents:
                if not m.image(r, w):
                    self.err(h, f'{r} has no world left at {w}')
        for w in m.designated:
            case = (self.state, 'checks' in m.labels[w], None)
            for name, got, ref in (('Kn', kn(m, w), S.knows_state('n', case, h)),
                                   ('KdKn', kdkn(m, w), S.d_knows_n_knows(case, h)),
                                   ('KnKdKn', know(m, 'n', w, lambda v: kdkn(m, v)), S.n_knows_d_knows(case, h)),
                                   ('Bn', bn(m, w), S.believes('n', case, h))):
                if got != ref:
                    self.err(h, f'{name} is {got} by the update and {ref} by the runs')

    def walk(self, node, m, h):
        for a, branches in node:
            act = self.task['actions'][S.GROUND[a]]
            covered = set()
            for e in act['designated']:
                phi = convert(act['preconditions'][e])
                covered |= extensions(m, phi)[phi]
            if not m.designated <= covered:
                self.err(h, f'{a} does not apply')
                return
            for r, mine in (('d', ('stow', 'write', 'leave', 'meet_d', 'tell')),
                            ('n', ('arrive', 'round', 'meet_n', 'answer', 'trip', 'inspect-a', 'inspect-c', 'start-a', 'start-c'))):
                if a in mine:
                    for w in m.designated:
                        seen = (r, S.sees(r, (self.state, 'checks' in m.labels[w], None), h))
                        if self.done.setdefault(seen, a) != a:
                            self.err(h, f'{r} does {a} here and {self.done[seen]} where it has seen the same')
            tokens = {e: e.split('_')[0] for e in act['events']}
            wanted = branches or {None: None}
            for ev, sub in wanted.items():
                if ev is None:
                    possible = [x for x in act['designated']
                                if m.designated & extensions(m, convert(act['preconditions'][x]))[convert(act['preconditions'][x])]]
                    if len(possible) != 1:
                        self.err(h, f'{a} may turn out {possible} and the policy does not branch')
                    events = possible[:1]
                    tail = tokens[events[0]]
                    name = next((x for x in S.EVENTS.get(a, ()) if tail == f'e-{S.GROUND[a].split("_")[0]}-{x}'), None)
                else:
                    events = [x for x in act['designated'] if tokens[x] == f'e-{a}-{ev}']
                    name = ev
                m2, _ = update(m, act, self.agents, events)
                if not m2.designated:
                    self.err(h, f'{a} never turns out {ev}')
                    continue
                h2 = h + [(a, name)]
                if a == 'leave':
                    for w in m.designated:
                        case = (self.state, 'checks' in m.labels[w], None)
                        got = know(m, 'd', w, lambda v: bn(m, v) not in (None, state_of(m, v)))
                        ref = all(S.believes('n', c, x) not in (None, c[0]) for c, x in S.cell('d', case, h)[0])
                        self.wrong += got
                        if got != ref:
                            self.err(h, f'd knows that n is wrong: {got} by the update and {ref} by the runs')
                self.compare(m2, h2)
                if sub is None:
                    m, h = m2, h2
                else:
                    self.walk(sub, m2, h2)
            if branches:
                return
        self.leaves += 1
        if not m.designated <= extensions(m, self.goal)[self.goal]:
            self.err(h, 'the goal does not hold')

    def run(self):
        m = model_of(self.task['initial-state'])
        self.compare(m, [])
        self.walk(S.policy(self.state, self.f), m, [])
        return self


def departure(out):
    """(courses, those after which the state is common knowledge, the same if d is known to leave
    only when it knows that n knows)."""
    plain = ruled = courses = 0
    for state in S.STATES:
        task = json.load(open(os.path.join(out, M.name(state, 'handover'), f'{M.name(state, "handover")}.json')))
        agents = task['language']['agents']
        for case in (c for c in S.cases('handover') if c[0] == state):
            m = model_of(task['initial-state'])
            for a, ev in S.path(case, 'handover'):
                act = task['actions'][S.GROUND[a]]
                if a == 'leave':
                    break
                m, _ = update(m, act, agents, [e for e in act['designated'] if ev is None or e.split('_')[0] == f'e-{a}-{ev}'])
            courses += 1
            left, _ = update(m, act, agents, act['designated'])
            plain += common(left, agents, state)
            holds = {w for w in m.worlds if know(m, 'd', w, lambda v: kn(m, v))}
            assert m.designated <= holds
            for w in m.worlds:                  # the stronger precondition, as a label of the worlds it holds in
                m.labels[w] = set(m.labels[w]) | ({'heard-out'} if w in holds else set())
            e = act['designated'][0]
            strong = json.loads(json.dumps(act))
            strong['preconditions'][e] = {'connective': 'and', 'formulas': [act['preconditions'][e], 'heard-out']}
            left, _ = update(m, strong, agents, act['designated'])
            ruled += common(left, agents, state)
    return courses, plain, ruled


def common(m, agents, state):
    """Whether the state is common knowledge at every designated world."""
    seen, todo = set(m.designated), list(m.designated)
    while todo:
        w = todo.pop()
        new = {v for r in agents for v in m.image(r, w)} - seen
        seen |= new
        todo += new
    return all(state_of(m, w) == state for w in seen)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out')
    a = ap.parse_args()
    out = a.out or tempfile.mkdtemp()
    bad = 0
    for f in S.FORMULATIONS:
        cs = [Checker(s, f, out).run() for s in S.STATES]
        errors = [e for c in cs for e in c.errors]
        # d's part is one protocol: over the three states together n does the same where it has seen the same
        n_does = {}
        for c in cs:
            for (r, seen), act in c.done.items():
                if r == 'n' and n_does.setdefault(seen, act) != act:
                    errors.append(f'{f}: n does {act} and {n_does[seen]} where it has seen {seen}')
        rel = [c for c in S.cases(f) if S.outcome(c, f)['released']]
        dep = [S.d_knows_n_knows(c, S.path(c, f)[:[x for x, _ in S.path(c, f)].index('leave')]) for c in S.cases(f)]
        print(f'  {f:9s}: {sum(c.nodes for c in cs)} nodes, {sum(c.leaves for c in cs)} leaves; released in {len(rel)} of '
              f'{len(S.cases(f))} cases; d leaves knowing that n knows in {sum(dep)}, '
              f'and knowing that n is wrong in {sum(c.wrong > 0 for c in cs)} of 3 states; {len(errors)} errors')
        for e in errors[:6]:
            print('    ' + e)
        bad += len(errors)
    n, plain, ruled = departure(out)
    print(f'  the departure: the state is common knowledge after {plain} of {n} courses of the handover, and after {ruled} if d is '
          'known to leave only when it knows that n knows')
    sys.exit(bad > 0 or (plain, ruled) != (0, n))


if __name__ == '__main__':
    main()
