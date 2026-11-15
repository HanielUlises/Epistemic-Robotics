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

open-secret-vocabulary.pddl  what a robot does: (tour r t) drives the marks the
                             tour's name lists; (reply r) drives to the bay of
                             c's as b's own laser has it; (leave r) takes the
                             robot's own crate and goes out by the gate; (fetch
                             r k) takes the crate of bay k.
open-secret-mapping.json     every grounded action a policy may use as one of
                             these, with the duration tools/plan.py expects.

(hall) is written by a tour, a reply and a departure, so that each of these goes
alone, and only read by a fetch, so that a and b fetch together. What decides
the policy is in the EPDDL.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402
import layout as L  # noqa: E402
import model as M  # noqa: E402
import plan as P  # noqa: E402


def durative(name, params, cond, eff):
    return (f'\n(:durative-action {name}\n  :parameters ({params})\n  :duration (= ?duration 10)\n'
            f'  :condition (and {cond})\n  :effect (and {eff}))\n')


def vocabulary():
    alone = '(at start (robot_ok ?r)) (at start (hall))'
    acts = durative('tour', '?r - robot ?t - tour', alone, '(at end (robot_ok ?r)) (at end (hall))')
    acts += durative('reply', '?r - robot', alone, '(at end (robot_ok ?r)) (at end (hall))')
    acts += durative('leave', '?r - robot', alone, '(at end (robot_ok ?r)) (at end (hall))')
    acts += durative('fetch', '?r - robot ?k - bay', alone, '(at end (robot_ok ?r))')
    return (';; A SECRET TOLD IN THE OPEN: the executor\'s vocabulary under an epistemic policy.\n'
            ';; Written by tools/make_pddl.py. What decides the policy is in the EPDDL.\n'
            '(define (domain open-secret)\n(:requirements :strips :typing :durative-actions)\n'
            '(:types robot tour bay)\n(:predicates (robot_ok ?r - robot) (hall))\n' + acts + ')\n')


def messages():
    return sorted({m for f in D.FORMULATIONS for m in D.heard(f)})


def tour_object(m):
    return 'm' + M.digits(D.route(m))


def problem():
    tours = sorted({tour_object(m) for m in messages()})
    return (f"(define (problem open-secret) (:domain open-secret)\n"
            f"(:objects {' '.join(L.ROBOTS)} - robot {' '.join(tours)} - tour "
            f"{' '.join(f'bay{k}' for k in D.BAYS)} - bay)\n"
            f"(:init {' '.join(f'(robot_ok {r})' for r in L.ROBOTS)} (hall))\n(:goal (and (robot_ok a))))\n")


def mapping():
    out = {}
    for m in messages():
        out[f'{M.tour_action(m)}_a'] = {'action': f'(tour a {tour_object(m)})',
                                        'duration': round(D.seconds(D.route(m), L.FACING['a']), 1)}
    out['reply_b_c'] = {'action': '(reply b)', 'duration': round(max(P.reply_seconds(k) for k in D.BAYS), 1)}
    out['leave_b_c'] = {'action': '(leave c)', 'duration': round(max(P.leave_seconds(k) for k in D.BAYS), 1)}
    for k in D.BAYS:
        out[f'fetch-{k}_a'] = {'action': f'(fetch a bay{k})', 'duration': 30.0}
        out[f'fetch-{k}_b'] = {'action': f'(fetch b bay{k})', 'duration': 30.0}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    open(os.path.join(a.out, 'open-secret-vocabulary.pddl'), 'w').write(vocabulary())
    json.dump(mapping(), open(os.path.join(a.out, 'open-secret-mapping.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
