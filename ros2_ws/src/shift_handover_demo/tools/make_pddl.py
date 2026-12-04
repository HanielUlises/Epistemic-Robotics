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
The executor's vocabulary and the action mapping.

    make_pddl.py --out pddl/

shift-handover-vocabulary.pddl  what a robot does: stow, write, leave, meet and tell for d,
                                arrive, round, meet, answer, trip, inspect and start for n.
shift-handover-mapping.json     every grounded action a policy may use as one of these.

The epistemic executor runs two actions at once if they name no robot in common and
neither writes what the other needs. (day) is what keeps the night robot at the door
until d has put its valve on the bench; the rest of the order comes from the policy and
the robots its actions name. What decides the policy is in the EPDDL.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import shift as S  # noqa: E402

ACTIONS = {                     # parameters, conditions at start, effects at end
    'stow': ('?r - robot', '(robot_ok ?r)', '(robot_ok ?r) (day)'),
    **{a: ('?r - robot', '(robot_ok ?r)', '(robot_ok ?r)')
       for a in ('write', 'leave', 'meet', 'tell', 'answer', 'round', 'trip')},
    'arrive': ('?r - robot', '(robot_ok ?r) (day)', '(robot_ok ?r)'),
    **{a: ('?r - robot ?p - pump', '(robot_ok ?r)', '(robot_ok ?r)') for a in ('inspect', 'start')},
}
# a robot is robot_n here and not n, which a YAML reader takes for "no"
DO = {'stow': '(stow robot_d)', 'write': '(write robot_d)', 'leave': '(leave robot_d)', 'arrive': '(arrive robot_n)',
      'round': '(round robot_n)', 'meet_d': '(meet robot_d)', 'meet_n': '(meet robot_n)', 'tell': '(tell robot_d)',
      'answer': '(answer robot_n)', 'trip': '(trip robot_n)',
      **{f'inspect-{k}': f'(inspect robot_n pump_{k})' for k in 'ac'},
      **{f'start-{k}': f'(start robot_n pump_{k})' for k in 'ac'}}


def vocabulary():
    out = [';; THE SHIFT HANDOVER: the executor\'s vocabulary under an epistemic policy.\n'
           ';; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.\n'
           '(define (domain shift-handover)\n(:requirements :strips :typing :durative-actions)\n'
           '(:types robot pump)\n(:predicates (robot_ok ?r - robot) (day))\n']
    for a, (params, cond, eff) in ACTIONS.items():
        c = ' '.join(f'(at start {x})' for x in cond.replace(') (', ')|(').split('|'))
        e = ' '.join(f'(at end {x})' for x in eff.replace(') (', ')|(').split('|'))
        out.append(f'\n(:durative-action {a}\n  :parameters ({params})\n  :duration (= ?duration 10)\n'
                   f'  :condition (and {c})\n  :effect (and {e}))\n')
    return ''.join(out) + ')\n'


def problem():
    return ('(define (problem shift-handover) (:domain shift-handover)\n'
            '(:objects robot_d robot_n - robot pump_a pump_c - pump)\n'
            '(:init (robot_ok robot_d) (robot_ok robot_n))\n(:goal (and (robot_ok robot_d))))\n')


def mapping():
    t = {}
    for f in S.FORMULATIONS:
        for c in S.cases(f):
            for a, x in S.durations(c, f):
                t[a] = max(t.get(a, 0.0), x)
    t['trip'] = 300.0
    t['inspect-c'] = t['inspect-a']
    return {S.GROUND[a]: {'action': DO[a], 'duration': round(t.get(a, 60.0), 1)} for a in DO}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    open(os.path.join(a.out, 'shift-handover-vocabulary.pddl'), 'w').write(vocabulary())
    json.dump(mapping(), open(os.path.join(a.out, 'shift-handover-mapping.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
