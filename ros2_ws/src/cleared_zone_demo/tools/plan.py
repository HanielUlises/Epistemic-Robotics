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
The policy of one run, as Aletheia writes policies.

    plan.py --formulation pair [--show]
    plan.py --task T.json --plan P.json --formulation pair

The policy drives the course of tools/course.py. A leg ends in one of two ways: nobody has
been seen, or the technician has; then the robot that sees them calls them out and the
machine starts. With nobody seen the machine starts at the end of the course, if every
robot knows the hall to be empty; the single robot, which does not, refuses. This script
is the planner the AletheiaPlanSolver plugin calls, and the plugin validates the policy
against the grounded task before handing it over. With --search the plan is Aletheia's own.
"""

import argparse
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course as C  # noqa: E402

PLANNER = os.path.expanduser('~/watcher_overlay_ws/install/aletheia/bin/epistemic_planner')
CLEAR, FOUND = 0, 1                 # the place of a leg's two outcomes among its events


def start(f, r):
    others = [x for x in C.TEAM[f] if x != r]
    return '_'.join(['start', r, *others])


def once_found(f, r):
    return [(f'see-out_{r}', None), (start(f, r), None)]


def policy(f):
    """[(action, None or {outcome: policy})], the last action with outcomes ending its list."""
    groups = C.groups(f)

    def rest(g):
        if g == len(groups):
            return [('refuse_a', None)] if f == 'one' else [(start(f, groups[-1][-1][0]), None)]
        return side_by_side(g, 0, None)

    def side_by_side(g, i, finder):
        if i == len(groups[g]):
            return once_found(f, finder) if finder else rest(g + 1)
        r, u, v = groups[g][i]
        name = C.leg_name(f, r, u, v)
        if finder is None:
            return [(name, {CLEAR: side_by_side(g, i + 1, None), FOUND: side_by_side(g, i + 1, r)})]
        # the other robot has seen them: this one ends its leg, and may see them too or not
        return [(name, {CLEAR: side_by_side(g, i + 1, finder), FOUND: side_by_side(g, i + 1, finder)})]
    return rest(0)


def to_policy(node):
    if not node:
        return None
    (a, branches), rest = node[0], node[1:]
    return {'action': a, 'branches': [{'event': ev, 'subtree': to_policy(sub)}
                                      for ev, sub in (branches or {0: rest}).items()]}


def show(node, indent=0):
    for a, branches in node:
        print('  ' * indent + a)
        for ev, sub in sorted((branches or {}).items(), reverse=True):
            print('  ' * indent + ('  [the technician is seen]' if ev == FOUND else '  [nobody seen]'))
            show(sub, indent + (2 if ev == FOUND else 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task')
    ap.add_argument('--plan')
    ap.add_argument('--formulation', required=True, choices=C.FORMULATIONS)
    ap.add_argument('--timeout', type=float)
    ap.add_argument('--search', action='store_true')
    ap.add_argument('--show', action='store_true')
    a, _ = ap.parse_known_args()
    if a.search:
        sys.exit(subprocess.run([PLANNER, '--task', a.task, '--plan', a.plan, '--conditional', '--subjective', 'auto']).returncode)
    p = policy(a.formulation)
    if a.show or not a.plan:
        show(p)
    if a.plan:
        json.dump(to_policy(p), open(a.plan, 'w'), indent=1)
        print(f'[plan] {a.formulation}: policy written to {a.plan}')
        print('Solution found')


if __name__ == '__main__':
    main()
