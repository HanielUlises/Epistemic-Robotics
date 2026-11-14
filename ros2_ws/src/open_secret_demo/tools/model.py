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
The EPDDL of a secret told in the open.

    model.py --out epddl-workspace/open-secret [--hand 1 2 4 | --all]

writes two domains, the library open-secret-lib.epddl and three problems for a
hand of a's: hand-<h>.epddl, whose goal keeps the secret; hand-<h>-open.epddl,
whose goal does not mention it; and hand-<h>-habit.epddl, the first over the
second domain. A problem is an explicit
model of the 140 deals; a robot cannot tell two deals apart when its own bays
are the same in both; and the designated worlds are the four deals a cannot
rule out, so that a plan is one a can make by itself.

A tour is a public announcement: what it says is the disjunction of the seven
hands of its plane. That is open-secret.epddl, which also has the tours of the
convention one would think of first, a's bays next to one another in the tour.
In open-secret-habit.epddl every robot also knows that a always drives the
quickest tour that carries its hand: what a tour then says is that a's hand is
one of those for which this tour is the quickest.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import deals as D  # noqa: E402

BAYS = D.BAYS


def digits(ks):
    return ''.join(str(k) for k in ks)


def tour_action(message):
    kind, what = message
    return f'show-{digits(what)}' if kind == 'show' else f'tour-{digits(D.planes()[what][1])}'


def hands(hs, r):
    each = ['(and ' + ' '.join(f'(in-{k} {r})' for k in h) + ')' for h in sorted(hs)]
    return each[0] if len(each) == 1 else '(or ' + '\n                          '.join(each) + ')'


def telling(name, hs):
    phi = hands(hs, '?r')
    return f"""  (:event e-{name}
    :parameters (?r - agent)
    :precondition (and (teller ?r)
                      {phi})
  )

  (:event e-{name}-else
    :parameters (?r - agent)
    :precondition (not (and (teller ?r)
                      {phi}))
  )

  (:action {name}
    :parameters (?r - agent)
    :action-type (public-announcement (e-{name} ?r) (e-{name}-else ?r))
    :observability-conditions (default Fully)
  )

"""


HEADER = """;;
;; A SECRET TOLD IN THE OPEN. Written by tools/model.py in open_secret_demo; do not
;; edit by hand.
;;
;; Seven bays, seven covered crates. Three are robot a's, three are b's and one
;; is c's, and each robot has been told its own bays and nothing else. a and b
;; belong to one carrier and must each fetch the other's crates; c belongs to
;; another, and must not come to know of any crate but its own whose it is. There
;; is no radio and no key: whatever a robot does in the hall, all three see.
;;
;; a drives a tour of the seven bays. The convention is known to c as well: read
;; round the tour, a's bays are some bay, the next one and the one two further on.
;; A tour x0 .. x6 is therefore the public announcement that a's hand is one of
;; seven, the lines of a Fano plane. b then drives to the bay that is c's, which it
;; can do only if it knows which that is.

@@KIND@@
(define (domain @@NAME@@)

  (:requirements
    :equality :partial-observability :ontic-actions :negative-preconditions :lists :list-comprehensions
    :modal-preconditions :conditional-effects :disjunctive-preconditions
  )

  (:action-type-libraries intermediate open-secret-lib)

  (:predicates
"""

LIBRARY = """(define (action-type-library open-secret-lib)

  ;; Something done in full view that turns out one of seven ways: every robot
  ;; sees which. All seven events are designated: the robot that plans does not
  ;; know which it will be. Variables are ?x, not ?e: plank substitutes a
  ;; library's relation variables as text.

  (:requirements
    :lists :list-comprehensions :equality
    :partial-observability :multi-pointed-models :events-conditions
  )

  (:action-type public-outcome
    :events     (?e1 ?e2 ?e3 ?e4 ?e5 ?e6 ?e7)
    :observability-types (Fully)
    :relations  (Fully (:forall (?x - event) (?x ?x)))
    :designated (?e1 ?e2 ?e3 ?e4 ?e5 ?e6 ?e7)
    :conditions (?e1 (:non-trivial-postconditions))
  )
)
"""


DOMAIN = {'convention': 'open-secret', 'habit': 'open-secret-habit'}
KIND = {'convention': """;;
;; Here a tour says what the convention says and no more.
;;
""", 'habit': """;;
;; Here every robot also knows that a drives the quickest tour that carries its hand.
;;
"""}


def domain(kind='convention'):
    out = [HEADER.replace('@@KIND@@\n', KIND[kind]).replace('@@NAME@@', DOMAIN[kind])]
    preds = [f'(in-{k} ?r - agent)' for k in BAYS] + [f'(taken-{k} ?r - agent)' for k in BAYS]
    preds += [f'(ours-{k})' for k in BAYS]
    preds += ['(teller ?r - agent)', '(listener ?r - agent)', '(watcher ?r - agent)',
              '(replied ?r - agent)', '(away ?r - agent)']
    out.append('    ' + '\n    '.join(preds) + '\n  )\n\n  (:event nil)\n\n')

    if kind == 'convention':
        out.append('  ;;--------------------THE TOURS------------------\n'
                   f'  ;;\n  ;; The {len(D.planes())} planes on seven bays, each by its quickest tour.\n\n')
        for f, tour, _ in D.planes():
            out.append(telling(f'tour-{digits(tour)}', f))
        out.append('  ;;--------------------THE CONVENTION ONE WOULD THINK OF FIRST------------------\n'
                   '  ;;\n  ;; a\'s bays are next to one another in the tour. For each hand, the quickest.\n\n')
        for tour in D.adjacent():
            out.append(telling(f'next-{digits(tour)}', D.says(tour, (0, 1, 2))))
    else:
        out.append('  ;;--------------------THE TOURS, KNOWN TO BE THE QUICKEST------------------\n'
                   '  ;;\n  ;; The hands left are those for which this tour is the quickest.\n\n')
        for m, hs in sorted(D.heard('shortest').items(), key=lambda e: e[0][1]):
            out.append(telling(tour_action(m), hs))
    out.append('  ;;--------------------THE PLAIN WAY------------------\n'
               '  ;;\n  ;; a visits its own three bays.\n\n')
    for h in D.HANDS:
        out.append(telling(f'show-{digits(h)}', [h]))

    out.append('  ;;--------------------THE REPLY------------------\n'
               '  ;;\n  ;; b drives to the bay that is c\'s and stops before it. It can do so only if it\n'
               '  ;; knows which bay that is; the disjunction is the same in the seven events.\n\n')
    knows = '(or ' + ' '.join(f'([?r] (in-{j} ?w))' for j in BAYS) + ')'
    for k in BAYS:
        out.append(f"""  (:event e-reply-{k}
    :parameters (?r ?w - agent)
    :precondition (and (listener ?r) (watcher ?w) (not (replied ?r)) (in-{k} ?w)
                      {knows})
    :effects (replied ?r)
  )

""")
    evs = ' '.join(f'(e-reply-{k} ?r ?w)' for k in BAYS)
    out.append(f"""  (:action reply
    :parameters (?r ?w - agent)
    :action-type (public-outcome {evs})
    :observability-conditions (default Fully)
  )

""")
    out.append('  ;;--------------------THE CRATES------------------\n'
               '  ;;\n  ;; c takes its crate and leaves by the gate, which shuts behind it. Then a robot\n'
               '  ;; takes a crate it knows to be its partner\'s: one of ours, (ours-k), and not its\n'
               '  ;; own. Whoever is in the hall sees that;\n'
               '  ;; whoever is outside does not learn that anything was taken.\n\n')
    eff = ' '.join(f'(when (in-{k} ?w) (taken-{k} ?w))' for k in BAYS)
    out.append(f"""  (:event e-leave
    :parameters (?r ?w - agent)
    :precondition (and (listener ?r) (replied ?r) (watcher ?w) (not (away ?w)))
    :effects (:and (away ?w) {eff})
  )

  (:action leave
    :parameters (?r ?w - agent)
    :action-type (public-ontic (e-leave ?r ?w))
    :observability-conditions (default Fully)
  )

""")
    for k in BAYS:
        out.append(f"""  (:event e-fetch-{k}
    :parameters (?r - agent)
    :precondition (and (not (watcher ?r)) (ours-{k}) (not (in-{k} ?r)) ([?r] (and (ours-{k}) (not (in-{k} ?r)))))
    :effects (taken-{k} ?r)
  )

  (:action fetch-{k}
    :parameters (?r - agent)
    :action-type (private-ontic (e-fetch-{k} ?r) (nil))
    :observability-conditions (:forall (?i - agent) (?i (if (away ?i) Oblivious else Fully)))
  )

""")
    out.append(')\n')
    return ''.join(out)


def goal(secret):
    parts = [f'(imply (in-{k} {p}) (taken-{k} {q}))' for k in BAYS for p, q in (('a', 'b'), ('b', 'a'))]
    if secret:
        parts += [f'(or (in-{k} c) (and (not ([c] (in-{k} a))) (not ([c] (in-{k} b)))))' for k in BAYS]
    return '\n    '.join(parts)


def world_name(deal):
    a, b, c = deal
    return f'w{digits(a)}-{c}'


def problem_name(hand, secret=True, kind='convention'):
    return f'hand-{digits(hand)}' + ('' if secret else '-open') + ('-habit' if kind == 'habit' else '')


def problem(hand, secret=True, kind='convention'):
    hand = tuple(hand)
    names = {d: world_name(d) for d in D.DEALS}
    rel = []
    for i, r in enumerate(('a', 'b', 'c')):
        cells = {}
        for d in D.DEALS:
            cells.setdefault(d[i], []).append(names[d])
        pairs = '\n        '.join(' '.join(f'({u} {v})' for u in ws for v in ws) for ws in cells.values())
        rel.append(f'      {r} (:and\n        {pairs})')
    static = '(teller a) (listener b) (watcher c)'
    labels = [f'      {names[d]} (:and ' + ' '.join(
        [f'(in-{k} a)' for k in d[0]] + [f'(in-{k} b)' for k in d[1]] + [f'(in-{d[2]} c)'] +
        [f'(ours-{k})' for k in BAYS if k != d[2]]) + f' {static})'
        for d in D.DEALS]
    des = [names[d] for d in D.DEALS if d[0] == hand]
    return f""";; A SECRET TOLD IN THE OPEN: a's bays are {', '.join(map(str, hand))}. Written by tools/model.py.
;; w<a's bays>-<c's bay>; the rest are b's. The designated worlds are the deals a
;; cannot rule out. {'The goal keeps the secret.' if secret else 'The goal does not mention the secret.'}

(define (problem {problem_name(hand, secret, kind)})
  (:domain {DOMAIN[kind]})
  (:requirements :general-frames :multi-pointed-models :modal-goals :negative-preconditions)
  (:agents a b c)
  (:init
    :worlds ({' '.join(names.values())})
    :relations (
{chr(10).join(rel)}
    )
    :labels (
{chr(10).join(labels)}
    )
    :designated ({' '.join(des)})
  )
  (:goal (and
    {goal(secret)}
  ))
)
"""


VARIANTS = ((True, 'convention'), (False, 'convention'), (True, 'habit'))


def write(out, hand_list):
    os.makedirs(os.path.join(out, 'instances'), exist_ok=True)
    for kind in DOMAIN:
        open(os.path.join(out, f'{DOMAIN[kind]}.epddl'), 'w').write(domain(kind))
    open(os.path.join(out, 'open-secret-lib.epddl'), 'w').write(LIBRARY)
    for h in hand_list:
        for secret, kind in VARIANTS:
            open(os.path.join(out, 'instances', f'{problem_name(h, secret, kind)}.epddl'), 'w').write(
                problem(h, secret, kind))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--hand', type=int, nargs=3, default=[1, 2, 4])
    ap.add_argument('--all', action='store_true', help='a problem for every hand')
    a = ap.parse_args()
    write(a.out, D.HANDS if a.all else [tuple(sorted(a.hand))])


if __name__ == '__main__':
    main()
