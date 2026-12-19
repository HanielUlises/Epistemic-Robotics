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

cleared-zone-vocabulary.pddl  what a robot does: drive a leg, see the technician out, start
                              the machine, refuse the start.
cleared-zone-mapping.json     every grounded action a policy may use as one of these.

The epistemic executor runs two actions at once if they name nothing in common, which is
how the two robots of the checklist drive side by side: a leg is one name, and not its two
stations, which the other robot's may share. The order of everything else comes
from the policy. What decides the policy is in the EPDDL.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course as C  # noqa: E402
import layout as L  # noqa: E402

VOCABULARY = """;; THE CLEARED ZONE: the executor's vocabulary under an epistemic policy.
;; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.
(define (domain cleared-zone)
(:requirements :strips :typing :durative-actions)
(:types robot leg)
(:predicates (robot_ok ?r - robot))

(:durative-action drive
  :parameters (?r - robot ?l - leg)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))
"""
PLAIN = ('see_out', 'start', 'refuse')


def leg(u, v):
    return f'{u}_to_{v}'


def legs():
    return sorted({leg(u, v) for doors in (False, True) for u, v in L.legs(doors)})


def vocabulary():
    return VOCABULARY + ''.join(f"""
(:durative-action {a}
  :parameters (?r - robot)
  :duration (= ?duration 10)
  :condition (and (at start (robot_ok ?r)))
  :effect (and (at end (robot_ok ?r))))
""" for a in PLAIN) + ')\n'


def problem():
    return ('(define (problem cleared-zone) (:domain cleared-zone)\n'
            f'(:objects robot_a robot_b - robot {" ".join(legs())} - leg)\n'
            '(:init (robot_ok robot_a) (robot_ok robot_b))\n(:goal (and (robot_ok robot_a))))\n')


def mapping():
    out = {}
    for doors in (False, True):
        for u, v in L.legs(doors):
            t = round(math.pi + math.dist(L.STATION[u], L.STATION[v]) / C.SPEED + C.LEG + C.LOOK, 1)
            for r in 'ab':
                o = 'b' if r == 'a' else 'a'
                for name in (f'sweep-{u}-{v}_{r}_{o}', f'sweep-{u}-{v}_{r}', f'check-{u}-{v}_{r}'):
                    out[name] = {'action': f'(drive robot_{r} {leg(u, v)})', 'duration': t}
    for r in 'ab':
        o = 'b' if r == 'a' else 'a'
        out[f'see-out_{r}'] = {'action': f'(see_out robot_{r})', 'duration': 40.0}
        for name in (f'start_{r}', f'start_{r}_{o}'):
            out[name] = {'action': f'(start robot_{r})', 'duration': 5.0}
        out[f'refuse_{r}'] = {'action': f'(refuse robot_{r})', 'duration': 2.0}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    open(os.path.join(a.out, 'cleared-zone-vocabulary.pddl'), 'w').write(vocabulary())
    json.dump(mapping(), open(os.path.join(a.out, 'cleared-zone-mapping.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
