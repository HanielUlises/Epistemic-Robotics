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
The EPDDL of the cleared zone.

    model.py --out epddl-workspace/cleared-zone

writes four domains over the same hall, a library of action types and one problem each:

  pair       two robots, circuits open; the technician moves while they do
  one        one robot, circuits open
  doors      one robot, the two fire doors shut
  checklist  two robots and a technician who is taken to stand still

A world is where the technician is: one of the nine zones, or out of the hall. In the
first three domains a leg has one event for every zone the technician may be in when it
ends, unseen: the event's precondition names the zones they can have come from, for each
place the other robot may stand, and is tools/search.py's table. A robot that has seen
nobody cannot tell these events apart, nor any of them from there being nobody, and so
what it knew before it set out is lost where somebody could have come back. In the last
domain a technician not seen stays where they were, and what is known stays known.

A robot that sees the technician stops where it is, so that a leg which ends with a sight
ends at no station; what follows a sight, calling them out and starting, needs none.
"""

import argparse
import itertools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402
import search as R  # noqa: E402

VARIANTS = ('pair', 'one', 'doors', 'checklist')
TEAM = {'pair': 'ab', 'one': 'a', 'doors': 'a', 'checklist': 'ab'}
TITLE = {'pair': 'two robots, circuits open', 'one': 'one robot, circuits open', 'doors': 'one robot, the fire doors shut',
         'checklist': 'two robots, a technician taken to stand still'}


def either(parts):
    parts = list(parts)
    return parts[0] if len(parts) == 1 else '(or ' + ' '.join(parts) + ')'


def at(zs):
    return either(f'(in-{z})' for z in sorted(zs, key=L.ZONES.index))


def put(z, u, v):
    """The technician ends in zone z, or stays out if z is None, and the robot at v."""
    out = [f'(in-{z})'] if z else []
    out += [f'(not (in-{y}))' for y in L.ZONES if y != z] if z else []
    return ' '.join(out + [f'(at-{v} ?r)', f'(not (at-{u} ?r))'])


def sources(u, v, doors, team):
    """For each zone the technician may end the leg in: [(other's places, zones they can have come from)]."""
    others = [(p,) for p in R.stations(doors) if p not in (u, v)] if team == 2 else [()]
    if team == 2 and u in ('n', 's'):
        others.append((u,))          # both robots stand at one crossing when the run begins
    table = {t: {} for t in L.ZONES}
    for o in others:
        came = {t: set() for t in L.ZONES}
        for z in L.ZONES:
            if z in R.watched((u, *o)):
                continue
            for t in R.settle(R.reach(z, u, v, o, doors), (v, *o), doors):
                came[t].add(z)
        for t, zs in came.items():
            if zs:
                table[t].setdefault(frozenset(zs), []).append(o[0] if o else None)
    return {t: [(ps, zs) for zs, ps in d.items()] for t, d in table.items() if d}


def moving_leg(u, v, doors, team):
    params = '?r ?o - agent | (/= ?r ?o)' if team == 2 else '?r - agent'
    plain = '?r ?o - agent' if team == 2 else '?r - agent'
    args = '?r ?o' if team == 2 else '?r'
    here = f'(at-{u} ?r)' + (f' (not (at-{v} ?o))' if team == 2 else '') + ' (not (found)) (not (started))'
    n = f'sweep-{u}-{v}'
    out = [f"""
  ;; From {u} to {v}, through {L.SPOKEN[L.legs(doors)[(u, v)]]}.
  (:event e-{n}-clear
    :parameters ({plain})
    :precondition (and {here} (out))
    :effects (:and (at-{v} ?r) (not (at-{u} ?r)))
  )
  (:event e-{n}-found
    :parameters ({plain})
    :precondition (and {here} (not (out)))
    :effects (:and (found) (not (at-{u} ?r)))
  )"""]
    names = []
    for t, rows in sources(u, v, doors, team).items():
        cases = []
        for ps, zs in rows:
            if ps == [None]:
                cases.append(at(zs))
            else:
                cases.append(f'(and {either(f"(at-{p} ?o)" for p in ps)} {at(zs)})')
        names.append(f'(e-{n}-to-{t} {args})')
        out.append(f"""
  (:event e-{n}-to-{t}
    :parameters ({plain})
    :precondition (and {here} {either(cases)})
    :effects (:and {put(t, u, v)})
  )""")
    out.append(f"""
  (:action {n}
    :parameters ({params})
    :action-type (sweep-{len(names)} (e-{n}-clear {args}) (e-{n}-found {args})
                  {' '.join(names)})
    :observability-conditions (default Watching)
  )
""")
    return ''.join(out), len(names)


def still_leg(u, v):
    """The same leg if whoever is not seen has not moved: what the leg has in sight whole is checked."""
    seen = {L.legs()[(u, v)]} | {p for p in (u, v) if p in ('n', 's')}
    n = f'check-{u}-{v}'
    here = f'(at-{u} ?r) (not (started))'
    return f"""
  ;; From {u} to {v}, through {L.SPOKEN[L.legs()[(u, v)]]}. The other robot is on its own part
  ;; meanwhile, and once the technician has been found either may see them.
  (:event e-{n}-clear
    :parameters (?r - agent)
    :precondition (and {here} {' '.join(f'(not (in-{z}))' for z in L.ZONES if z in seen)})
    :effects (:and (at-{v} ?r) (not (at-{u} ?r)))
  )
  (:event e-{n}-found
    :parameters (?r - agent)
    :precondition (and {here} (or (found) {' '.join(f'(in-{z})' for z in L.ZONES if z in seen)}))
    :effects (:and (found) (not (at-{u} ?r)))
  )

  (:action {n}
    :parameters (?r - agent)
    :action-type (sweep-0 (e-{n}-clear ?r) (e-{n}-found ?r))
    :observability-conditions (default Watching)
  )
"""


REFUSE = """
  ;; What is left to a robot that does not know the hall to be empty.
  (:event e-refuse
    :parameters (?r - agent)
    :precondition (and (not (started)) (not (found)) (not ([?r] (out))))
    :effects (refused)
  )

  (:action refuse
    :parameters (?r - agent)
    :action-type (public-ontic (e-refuse ?r))
    :observability-conditions (default Fully)
  )
"""


def domain(kind):
    team, doors = len(TEAM[kind]), kind == 'doors'
    legs = L.legs(doors)
    body, sizes = [], set()
    for u, v in legs:
        if kind == 'checklist':
            body.append(still_leg(u, v))
            sizes.add(0)
        else:
            text, k = moving_leg(u, v, doors, team)
            body.append(text)
            sizes.add(k)
    everyone = '([?r] (out)) ([?o] (out))' if team == 2 else '([?r] (out))'
    plain, params = ('?r ?o - agent', '?r ?o - agent | (/= ?r ?o)') if team == 2 else ('?r - agent',) * 2
    args = '?r ?o' if team == 2 else '?r'
    moves = """;; The technician moves while the robots do. A leg has one event for every zone they may
;; be in when it ends, if nobody has seen them; its precondition says where they can have
;; come from. Whoever is watching cannot tell these events apart, nor any of them from
;; there being nobody (-clear), so what was known of a zone is lost when somebody could
;; have come back to it.""" if kind != 'checklist' else """;; A technician who is not seen is taken to stay where they are: what has been checked
;; stays checked. Nothing else differs from the domain cleared-zone-pair."""
    return f""";;
;; THE CLEARED ZONE: {TITLE[kind]}. Written by tools/model.py in cleared_zone_demo;
;; do not edit by hand.
;;
;; A press hall is to be started and a technician may still be in it. Robots drive legs
;; between stations and see whoever is in the corridor they drive through; a sight is
;; called to everybody at once. The machine starts when every robot knows nobody is in.
;;
{moves}

(define (domain cleared-zone-{kind})

  (:requirements
    :equality :partial-observability :ontic-actions :negative-preconditions :lists :list-comprehensions
    :modal-preconditions :disjunctive-preconditions
  )

  (:action-type-libraries intermediate cleared-zone-lib)

  (:predicates
    {' '.join(f'(in-{z})' for z in L.ZONES)}   ; where the technician is
    (out)                      ; nobody is in the hall
    (found)                    ; the technician has been seen, and called to
    (started)                  ; the machine has been started
{'    (refused)                  ; the start has been refused' + chr(10) if kind == 'one' else ''}    {' '.join(f'(at-{s} ?r - agent)' for s in R.stations(doors))}
  )
{''.join(body)}
  ;; Whoever has been seen is called to the gate and leaves the hall by it.
  (:event e-see-out
    :parameters (?r - agent)
    :precondition (and (found) (not (started)))
    :effects (:and (out) (not (found)) {' '.join(f'(not (in-{z}))' for z in L.ZONES)})
  )

  (:action see-out
    :parameters (?r - agent)
    :action-type (public-ontic (e-see-out ?r))
    :observability-conditions (default Fully)
  )

  ;; The start is authorised when every robot knows that nobody is in the hall.
  (:event e-start
    :parameters ({plain})
    :precondition (and (not (started)) {everyone})
    :effects (started)
  )

  (:action start
    :parameters ({params})
    :action-type (public-ontic (e-start {args}))
    :observability-conditions (default Fully)
  )
{REFUSE if kind == 'one' else ''})
""", sizes


def library(sizes):
    out = [""";;
;; The action types of the cleared zone. Written by tools/model.py; do not edit by hand.
;;
;; A leg driven with the eyes open. The technician is seen (?seen), or is not: then they
;; are out (?none) or have come to one of so many zones (?d1, ?d2, ...), and nobody who
;; watches can tell one of these from another.

(define (action-type-library cleared-zone-lib)

  (:requirements
    :lists :list-comprehensions :equality
    :partial-observability :multi-pointed-models :events-conditions
  )
"""]
    for k in sorted(sizes):
        ds = [f'?d{i + 1}' for i in range(k)]
        out.append(f"""
  (:action-type sweep-{k}
    :events     (?none ?seen{''.join(' ' + d for d in ds)})
    :observability-types (Watching)
    :relations  (Watching (:and (?seen ?seen) {' '.join(f'({p} {q})' for p, q in itertools.product(['?none', *ds], repeat=2))}))
    :designated (?none ?seen{''.join(' ' + d for d in ds)})
    :conditions ({' '.join(f'{d} (:non-trivial-postconditions)' for d in ['?none', '?seen', *ds])})
  )
""")
    return ''.join(out) + ')\n'


def problem(kind, patrol=False):
    team = TEAM[kind]
    goal = f"(and (started) {' '.join(f'([{r}] (out))' for r in team)})"
    if patrol:
        goal = f'(or {goal} (refused))'
    ws = [f'w-{z}' for z in L.ZONES] + ['w-out']
    pairs = ' '.join(f'({p} {q})' for p, q in itertools.product(ws, repeat=2))
    stand = ' '.join(f'(at-s {r})' for r in team)
    labels = '\n'.join(f'      w-{z} (:and (in-{z}) {stand})' for z in L.ZONES) + f'\n      w-out (:and (out) {stand})'
    # from the south crossing, where the robots begin, the crossing is in sight and empty
    start = R.settle(R.ALL, ('s',) * len(team), kind == 'doors') if kind != 'checklist' else R.ALL - {'s'}
    keep = [f'w-{z}' for z in L.ZONES if z in start] + ['w-out']
    pairs = ' '.join(f'({p} {q})' for p, q in itertools.product(keep, repeat=2))
    labels = '\n'.join(x for x in labels.splitlines() if x.split()[0] in keep)
    return f""";; THE CLEARED ZONE: {TITLE[kind]}. Written by tools/model.py.
;; The robots stand at the south crossing, which they see to be empty. The technician may be
;; in any of the other zones, or not in the hall at all.

(define (problem {kind}{'-patrol' if patrol else ''})
  (:domain cleared-zone-{kind})
  (:requirements :multi-pointed-models :modal-goals)
  (:agents {' '.join(team)})
  (:init
    :worlds ({' '.join(keep)})
    :relations ({' '.join(f'{r} (:and {pairs})' for r in team)})
    :labels (
{labels}
    )
    :designated ({' '.join(keep)})
  )
  (:goal {goal})
)
"""


def write(out):
    os.makedirs(os.path.join(out, 'instances'), exist_ok=True)
    sizes = set()
    for kind in VARIANTS:
        text, k = domain(kind)
        sizes |= k
        open(os.path.join(out, f'cleared-zone-{kind}.epddl'), 'w').write(text)
        open(os.path.join(out, 'instances', f'{kind}.epddl'), 'w').write(problem(kind))
    # what the single robot is run on: it may end by refusing the start
    open(os.path.join(out, 'instances', 'one-patrol.epddl'), 'w').write(problem('one', patrol=True))
    open(os.path.join(out, 'cleared-zone-lib.epddl'), 'w').write(library(sizes))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    write(a.out)


if __name__ == '__main__':
    main()
