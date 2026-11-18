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

    policy_check.py [--jobs N]

For each of the 35 hands and every message a rule may send of it, the policy of
tools/plan.py is replayed along each branch through the task plank grounds from
the EPDDL, by the product update of the repository's tools/plan_trace.py, an
implementation independent of ePlanSys's and Aletheia's. At every node the
action applies, and the leaf meets the goal of the formulation's problem. After
the reply, in every branch, with x the bay of c's:

  1. in every world that is left, a and b know the whole deal; since that holds
     throughout the model it is common knowledge among the three;
  2. under a tour, in every world that is left, c knows of no bay but its own
     whose it is: that too is common knowledge, c's included;
  3. the hands c keeps are those of tools/deals.py.

Then the same drives are read in the domain in which a is known to take the
quickest tour (open-secret-habit.epddl), and the hands c keeps there are again
those of tools/deals.py: that is how often the habit gives a bay away.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for up in ('../../../../tools', '../../../tools'):
    p = os.path.realpath(os.path.join(HERE, up))
    if os.path.exists(os.path.join(p, 'plan_trace.py')):
        sys.path.insert(0, p)
import deals as D  # noqa: E402
import model as M  # noqa: E402
import plan as P  # noqa: E402
from model_check import model_of, extensions  # noqa: E402
from plan_trace import convert, update  # noqa: E402

AGENTS = ['a', 'b', 'c']
PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIB = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))


def ground(hand, secret=True, kind='convention', out=None):
    """The grounded task of a hand, written and exported by plank."""
    out = out or tempfile.mkdtemp(prefix='open-secret-')
    os.makedirs(out, exist_ok=True)
    name = M.problem_name(hand, secret, kind)
    dom, lib, prob = (os.path.join(out, f) for f in (f'{M.DOMAIN[kind]}.epddl', 'open-secret-lib.epddl',
                                                     f'{name}.epddl'))
    open(dom, 'w').write(M.domain(kind))
    open(lib, 'w').write(M.LIBRARY)
    open(prob, 'w').write(M.problem(hand, secret, kind))
    subprocess.run([PLANK, 'export', '-d', dom, '-p', prob, '-l', LIB, lib, '-o', out], check=True,
                   capture_output=True)
    return os.path.join(out, f'{name}.json')


def true_at(model, text_or_ast):
    return extensions(model, text_or_ast)[text_or_ast]


def deal_of(world):
    """w124-3, whatever the update has appended to it."""
    a, c = world[1:4], world[5]
    return tuple(int(k) for k in a), int(c)


class Replay:

    def __init__(self, task):
        self.task = task
        self.model = model_of(task['initial-state'])
        self.origin = {w: deal_of(w) for w in self.model.worlds}
        self.errors = []

    def step(self, name, event=None):
        action = self.task['actions'][name]
        covered = set()
        for e in action['designated']:
            f = convert(action['preconditions'][e])
            covered |= true_at(self.model, f)
        if not self.model.designated <= covered:
            self.errors.append(f'{name} does not apply')
            return False
        m2, pairs = update(self.model, action, AGENTS, [event] if event else action['designated'])
        # only what the designated worlds reach matters to anybody
        self.origin = {w: self.origin[pairs[w][0]] for w in m2.worlds}
        self.model = m2
        return True

    def copy(self):
        r = Replay.__new__(Replay)
        r.task, r.model, r.origin, r.errors = self.task, self.model, dict(self.origin), self.errors
        return r

    def reached(self):
        """The worlds some chain of robots leads to from the designated ones."""
        seen, todo = set(self.model.designated), list(self.model.designated)
        while todo:
            w = todo.pop()
            for r in AGENTS:
                for v in self.model.image(r, w):
                    if v not in seen:
                        seen.add(v)
                        todo.append(v)
        return seen

    def hands_of(self, robot, w):
        return {self.origin[v] for v in self.model.image(robot, w)}


def knows_deal(rp, robot, w):
    return len(rp.hands_of(robot, w)) == 1


def c_knows(rp, w):
    """The bays other than its own whose holder c knows at w."""
    ds = rp.hands_of('c', w)
    x = rp.origin[w][1]
    return [k for k in D.BAYS if k != x and len({k in a for a, _ in ds}) == 1]


def check(job):
    hand, formulation = job
    secret = formulation != 'direct'
    task = json.load(open(ground(hand, secret)))
    out = {'nodes': 0, 'leaves': 0, 'errors': [], 'habit': 0, 'policies': 0}
    goal = convert(task['goal'])
    for m in D.rule(formulation)[hand]:
        out['policies'] += 1
        root = Replay(task)
        if not root.step(f'{M.tour_action(m)}_a'):
            out['errors'] += root.errors
            continue
        out['nodes'] += 1
        for x in D.BAYS:
            if x in hand:
                continue
            rp = root.copy()
            path = [M.tour_action(m), f'reply {x}']
            if not rp.step('reply_b_c', f'e-reply-{x}'):
                out['errors'] += [f'{hand} {path}: {e}' for e in rp.errors]
                continue
            out['nodes'] += 1
            ws = rp.reached()
            want = set(D.candidates(D.at_face_value(m), (x,)))
            for w in ws:
                if not (knows_deal(rp, 'a', w) and knows_deal(rp, 'b', w)):
                    out['errors'].append(f'{hand} {path}: a or b does not know the deal at {rp.origin[w]}')
                if secret and c_knows(rp, w):
                    out['errors'].append(f'{hand} {path}: c knows {c_knows(rp, w)}')
                if {a for a, _ in rp.hands_of('c', w)} != want:
                    out['errors'].append(f'{hand} {path}: c keeps other hands than tools/deals.py')
            hers = tuple(k for k in D.BAYS if k not in hand and k != x)
            oa, ob, _, _ = P.rounds(hers, hand)
            names = ['leave_b_c'] + [n for p, q in zip(oa, ob) for n in (f'fetch-{p}_a', f'fetch-{q}_b')]
            for n in names:
                if not rp.step(n):
                    out['errors'] += [f'{hand} {path}: {e}' for e in rp.errors]
                    break
                out['nodes'] += 1
            if not rp.model.designated <= true_at(rp.model, goal):
                out['errors'].append(f'{hand} {path}: the goal does not hold at the leaf')
            out['leaves'] += 1
    if formulation == 'shortest':
        task = json.load(open(ground(hand, True, 'habit')))
        m = next(iter(D.rule(formulation)[hand]))
        for x in D.BAYS:
            if x in hand:
                continue
            rp = Replay(task)
            rp.step(f'{M.tour_action(m)}_a')
            rp.step('reply_b_c', f'e-reply-{x}')
            w = next(iter(rp.model.designated))
            if {a for a, _ in rp.hands_of('c', w)} != set(D.candidates(D.heard(formulation)[m], (x,))):
                out['errors'].append(f'{hand} {x}: the habit leaves c other hands than tools/deals.py')
            out['habit'] += bool(c_knows(rp, w))
    return formulation, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument('--formulations', nargs='*', default=list(D.FORMULATIONS))
    a = ap.parse_args()
    for f in a.formulations:
        D.rule(f)                       # the programme is solved once, before the workers fork
    jobs = [(h, f) for f in a.formulations for h in D.HANDS]
    total = {f: {'nodes': 0, 'leaves': 0, 'errors': [], 'habit': 0, 'policies': 0} for f in a.formulations}
    with ProcessPoolExecutor(a.jobs) as ex:
        for f, r in ex.map(check, jobs):
            for k, v in r.items():
                total[f][k] += v
    bad = 0
    for f, r in total.items():
        bad += len(r['errors'])
        print(f'{f:9s}: {r["policies"]} policies, {r["nodes"]} nodes, {r["leaves"]} leaves; ' +
              ('c knows no bay but its own in any world left' if f != 'direct' else 'the goal does not mention c') +
              (f'; with the habit known, c knows a bay in {r["habit"]} of 140 deals' if f == 'shortest' else '') +
              f'; {len(r["errors"])} errors')
        for e in r['errors'][:5]:
            print('   ', e)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
