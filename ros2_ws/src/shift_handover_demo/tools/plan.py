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

    plan.py --state a --formulation handover [--show]
    plan.py --task T.json --plan P.json --state a --formulation handover

The policy is tools/shift.py's: what d does depends on the state it leaves the hall in,
which it knows, and what n does on what it has read, heard or seen. This script is the
planner the AletheiaPlanSolver plugin calls, and the plugin validates the policy
against the grounded task before handing it over. With --search the plan is Aletheia's
own instead.
"""

import argparse
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import shift as S  # noqa: E402

PLANNER = os.path.expanduser('~/watcher_overlay_ws/install/aletheia/bin/epistemic_planner')


def turns_out(a, state, taken):
    """The event of an action that can turn out in one way only, given what d left and whether n's pad is filled."""
    if a in ('write', 'tell'):
        return state
    if a == 'answer':
        return 'heard' if taken else 'none'
    if a.startswith('inspect'):
        return 'off' if a.endswith('-' + state) else 'fitted'
    if a.startswith('start'):
        return 'releases' if a.endswith('-' + state) else 'runs'
    return None


def to_policy(node, state, taken=False):
    if not node:
        return None
    (a, branches), rest = node[0], node[1:]
    if branches:
        bs = [(ev, sub) for ev, sub in branches.items()]
    else:
        bs = [(turns_out(a, state, taken), rest)]
    return {'action': S.GROUND[a], 'branches': [
        {'event': S.EVENTS[a].index(ev) if ev else 0,
         'subtree': to_policy(sub, state, taken or (a == 'tell' and ev != 'lost'))} for ev, sub in bs]}


def show(node, indent=0):
    for a, branches in node:
        print('  ' * indent + S.GROUND[a])
        for ev, sub in (branches or {}).items():
            print('  ' * indent + f'  [{ev}]')
            show(sub, indent + 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task')
    ap.add_argument('--plan')
    ap.add_argument('--state', required=True, choices=S.STATES)
    ap.add_argument('--formulation', required=True, choices=S.FORMULATIONS)
    ap.add_argument('--timeout', type=float)
    ap.add_argument('--search', action='store_true')
    ap.add_argument('--show', action='store_true')
    a, _ = ap.parse_known_args()
    if a.search:
        sys.exit(subprocess.run([PLANNER, '--task', a.task, '--plan', a.plan, '--conditional']).returncode)
    p = S.policy(a.state, a.formulation)
    if a.show or not a.plan:
        show(p)
    if a.plan:
        json.dump(to_policy(p, a.state), open(a.plan, 'w'), indent=1)
        print(f'[plan] {a.formulation}, {a.state}: policy written to {a.plan}')
        print('Solution found')


if __name__ == '__main__':
    main()
