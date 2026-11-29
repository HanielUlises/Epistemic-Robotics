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
The EPDDL of the shift handover.

    model.py --out epddl-workspace/shift-handover

writes the domain, the same domain without the exchange between the two robots
(shift-handover-note), the library of action types and the problems: for each state
the day robot can leave the hall in, valve A off, valve C off or none, one problem per
formulation. A world is that state and whether the night robot's round takes in the
safety office; it carries its Spohn rank as a grade atom, 0 when no valve is off and 1
when one is, so that before anything is said the night robot believes every valve
fitted, and knows that it does not know it.
"""

import argparse
import os

STATES = ('a', 'c', 'none')
FORMULATIONS = ('silent', 'note', 'handover', 'inspect')

HEADER = """;;
;; THE SHIFT HANDOVER@@KIND@@. Written by tools/model.py in shift_handover_demo; do not
;; edit by hand.
;;
;; Pump B is on duty; A and C stand by. The day robot d has taken the relief valve off A
;; or off C, or off neither, and its shift ends. The night robot n comes in, B trips, and
;; n must start a standby pump. A pump started without its valve releases.
;;
;; (off-k) is a fact d knows and n does not. The rank atoms order n's worlds: that a
;; valve is off is one degree less plausible than that none is. (checks) says whether n's
;; round takes in the safety office, where d would leave a permit; n knows its own round
;; and d does not. (spent) says that the one utterance the link loses has been lost; no
;; robot knows that there is such a bound.

(define (domain @@NAME@@)

  (:requirements
    :equality :partial-observability :ontic-actions :negative-preconditions :lists :list-comprehensions
    :modal-preconditions :conditional-effects :disjunctive-preconditions
  )

  (:action-type-libraries intermediate shift-handover-lib)

  (:predicates
    (off-a) (off-c)            ; the relief valve of the pump is off
    (rank0) (rank1)            ; the world's grade
    (checks)                   ; n's round takes in the safety office
    (card-a) (card-c)          ; a permit in the rack of suspended work
    (taken)                    ; n has taken down what d said
    (spent)                    ; the link has lost its one utterance
    (tripped) (started) (released)
    (stowed) (written) (rounded)
    (day ?r - agent) (night ?r - agent)
    (in ?r - agent) (met ?r - agent) (gone ?r - agent)
  )

  (:event nil)
"""

LIBRARY = """(define (action-type-library shift-handover-lib)

  ;; Four types the intermediate library does not have. Variables are ?x, not ?e:
  ;; plank substitutes a library's relation variables as text.

  (:requirements
    :lists :list-comprehensions :equality
    :partial-observability :multi-pointed-models :events-conditions
  )

  ;; Something is said over a link that may lose it: the hearer knows what came, or
  ;; that nothing did; the speaker does not know which. ?x0 is a loss that happens, ?y0
  ;; one that nobody can rule out and that does not happen: it is not designated.
  (:action-type lossy-telling
    :events     (?x1 ?x2 ?x3 ?x0 ?y0)
    :observability-types (Hearer Speaker)
    :relations  (Hearer  (:and (?x1 ?x1) (?x2 ?x2) (?x3 ?x3) (?x0 ?x0) (?x0 ?y0) (?y0 ?x0) (?y0 ?y0))
                 Speaker (:forall (?x ?y - event) (?x ?y)))
    :designated (?x1 ?x2 ?x3 ?x0)
    :conditions (?x1 (:non-trivial-postconditions) ?x2 (:non-trivial-postconditions)
                 ?x3 (:non-trivial-postconditions) ?x0 (:non-trivial-postconditions)
                 ?y0 (:trivial-postconditions))
  )

  ;; What was said is read back over the same link, if it was taken down: the asker
  ;; hears it (?x1) or hears nothing, because it was lost (?x2, and ?y2 as above) or
  ;; because there was nothing to read back (?x3); the one that answers knows whether it
  ;; spoke, and not whether it was heard.
  (:action-type read-back
    :events     (?x1 ?x2 ?x3 ?y2)
    :observability-types (Asker Answerer)
    :relations  (Asker    (:and (?x1 ?x1) (?x2 ?x2) (?x2 ?x3) (?x2 ?y2) (?x3 ?x2) (?x3 ?x3) (?x3 ?y2)
                                (?y2 ?x2) (?y2 ?x3) (?y2 ?y2))
                 Answerer (:and (?x3 ?x3) (?x1 ?x1) (?x1 ?x2) (?x1 ?y2) (?x2 ?x1) (?x2 ?x2) (?x2 ?y2)
                                (?y2 ?x1) (?y2 ?x2) (?y2 ?y2)))
    :designated (?x1 ?x2 ?x3)
    :conditions (?x1 (:trivial-postconditions) ?x2 (:non-trivial-postconditions) ?x3 (:trivial-postconditions)
                 ?y2 (:trivial-postconditions))
  )

  ;; Something is done or read that turns out one of several ways: who does it knows
  ;; which, who stands by knows that it was done, who is away learns nothing.
  (:action-type private-outcome-3
    :events     (?x1 ?x2 ?x3 ?x0)
    :observability-types (Fully Partially Oblivious)
    :relations  (Fully     (:forall (?x - event) (?x ?x))
                 Partially (:and (?x0 ?x0) (?x1 ?x1) (?x1 ?x2) (?x1 ?x3) (?x2 ?x1) (?x2 ?x2) (?x2 ?x3)
                                 (?x3 ?x1) (?x3 ?x2) (?x3 ?x3))
                 Oblivious (:forall (?x - event) (?x ?x0)))
    :designated (?x1 ?x2 ?x3)
    :conditions (?x1 (:non-trivial-postconditions) ?x2 (:non-trivial-postconditions)
                 ?x3 (:non-trivial-postconditions) ?x0 (:trivial-event))
  )

  (:action-type private-outcome-4
    :events     (?x1 ?x2 ?x3 ?x4 ?x0)
    :observability-types (Fully Oblivious)
    :relations  (Fully     (:forall (?x - event) (?x ?x))
                 Oblivious (:forall (?x - event) (?x ?x0)))
    :designated (?x1 ?x2 ?x3 ?x4)
    :conditions (?x1 (:non-trivial-postconditions) ?x2 (:non-trivial-postconditions)
                 ?x3 (:non-trivial-postconditions) ?x4 (:non-trivial-postconditions) ?x0 (:trivial-event))
  )

  ;; An outcome of two that whoever is in the hall sees and whoever is away does not.
  (:action-type open-outcome-2
    :events     (?x1 ?x2 ?x0)
    :observability-types (Fully Oblivious)
    :relations  (Fully     (:forall (?x - event) (?x ?x))
                 Oblivious (:forall (?x - event) (?x ?x0)))
    :designated (?x1 ?x2)
    :conditions (?x1 (:non-trivial-postconditions) ?x2 (:non-trivial-postconditions) ?x0 (:trivial-event))
  )
)
"""

FITTED = {'a': '(not (off-a))', 'c': '(not (off-c))'}
STATE = {'a': '(off-a)', 'c': '(off-c)', 'none': '(and (not (off-a)) (not (off-c)))'}
AWAY = '(:forall (?i - agent) (?i (if (gone ?i) Oblivious else Fully)))'


def believes(r, phi):
    """r believes phi: phi holds in the most plausible of the worlds r cannot rule out."""
    return (f'(or (and (not ([{r}] (not (rank0)))) ([{r}] (imply (rank0) {phi})))\n'
            f'                          (and ([{r}] (not (rank0))) ([{r}] {phi})))')


def handed(r='n'):
    """r knows in which state the hall was left."""
    return '(or ' + ' '.join(f'([{r}] {STATE[s]})' for s in STATES) + ')'


def ontic(name, params, pre, eff, agents, kind='public-ontic', obs='default Fully'):
    ev = f'(e-{name} {agents})'
    return f"""
  (:event e-{name}
    :parameters ({params})
    :precondition {pre}
    :effects {eff}
  )

  (:action {name}
    :parameters ({params})
    :action-type ({kind} {ev}{' (nil)' if kind == 'private-ontic' else ''})
    :observability-conditions {obs if obs.startswith('(') else f'({obs})'}
  )
"""


def domain(link=True):
    o = [HEADER.replace('@@NAME@@', 'shift-handover' if link else 'shift-handover-note')
         .replace('@@KIND@@', '' if link else ', WITHOUT THE EXCHANGE BETWEEN THE TWO ROBOTS')]
    away = AWAY
    o.append('\n  ;;--------------------THE DAY SHIFT ENDS------------------\n')
    o.append(ontic('stow', '?d - agent', '(and (day ?d) (not (stowed)) (not (gone ?d)))', '(stowed)', '?d'))
    o.append(f"""
  ;; The permit is left in the rack of suspended work, in the safety office. n knows that
  ;; d leaves a permit for a valve that is off, and not whether there is one.
  (:event e-write-a
    :parameters (?d - agent)
    :precondition (and (day ?d) (stowed) (not (written)) (not (gone ?d)) (off-a))
    :effects (:and (written) (card-a))
  )
  (:event e-write-c
    :parameters (?d - agent)
    :precondition (and (day ?d) (stowed) (not (written)) (not (gone ?d)) (off-c))
    :effects (:and (written) (card-c))
  )
  (:event e-write-none
    :parameters (?d - agent)
    :precondition (and (day ?d) (stowed) (not (written)) (not (gone ?d)) {STATE['none']})
    :effects (written)
  )

  (:action write
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (private-outcome-3 (e-write-a ?d) (e-write-c ?d) (e-write-none ?d) (nil))
    :observability-conditions (:and (?d Fully) (?n Partially))
  )
""")
    o.append(ontic('leave', '?d - agent', '(and (day ?d) (stowed) (not (gone ?d)))', '(gone ?d)', '?d'))
    o.append('\n  ;;--------------------THE NIGHT SHIFT COMES IN------------------\n')
    o.append(ontic('arrive', '?n - agent', '(and (night ?n) (stowed) (not (in ?n)))', '(in ?n)', '?n', 'private-ontic', away))
    read = lambda k, pre: f"""  (:event e-round-{k}
    :parameters (?d ?n - agent)
    :precondition (and (night ?n) (in ?n) (gone ?d) (not (rounded)) {pre})
    :effects (rounded)
  )
"""
    o.append('\n  ;; n\'s round: the control room, and the safety office if its round takes it in.\n')
    o.append(read('reads-a', '(checks) (card-a)') + read('reads-c', '(checks) (card-c)')
             + read('reads-none', '(checks) (not (card-a)) (not (card-c))') + read('passes', '(not (checks))'))
    o.append("""
  (:action round
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (private-outcome-4 (e-round-reads-a ?d ?n) (e-round-reads-c ?d ?n) (e-round-reads-none ?d ?n)
                                    (e-round-passes ?d ?n) (nil))
    :observability-conditions (:and (?n Fully) (?d Oblivious))
  )
""")
    if link:
        o.append('\n  ;;--------------------THE EXCHANGE------------------\n  ;;\n'
                 '  ;; The two robots stand face to face, within reach of a link that loses at most one\n'
                 '  ;; utterance of the shift. The bound is the link\'s, not the robots\': neither knows\n'
                 '  ;; it, and each holds a loss possible every time.\n')
        o.append(ontic('meet', '?r - agent', '(and (stowed) (not (gone ?r)) (not (met ?r)) (or (day ?r) (in ?r)))',
                       '(met ?r)', '?r', 'private-ontic', away))
        pre = f'(day ?d) (night ?n) (met ?d) (met ?n) (not (gone ?d)) {handed("?d")}'
        o.append("""
  ;; d says in which state it leaves the hall. One action for the three states: were there
  ;; one for each, n would know the state from seeing which was done, heard or not.
""")
        for s in STATES:
            o.append(f"""  (:event e-tell-{s}
    :parameters (?d ?n - agent)
    :precondition (and {pre} {STATE[s]})
    :effects (taken)
  )
""")
        o.append(f"""  (:event e-tell-lost
    :parameters (?d ?n - agent)
    :precondition (and {pre} (not (spent)))
    :effects (spent)
  )
  (:event e-tell-maybe-lost
    :parameters (?d ?n - agent)
    :precondition (and {pre})
  )

  (:action tell
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (lossy-telling (e-tell-a ?d ?n) (e-tell-c ?d ?n) (e-tell-none ?d ?n) (e-tell-lost ?d ?n)
                                 (e-tell-maybe-lost ?d ?n))
    :observability-conditions (:and (?n Hearer) (?d Speaker))
  )
""")
        ans = '(day ?d) (night ?n) (met ?d) (met ?n) (not (gone ?d))'
        o.append(f"""
  ;; n reads back what it has taken down, if it has taken anything down.
  (:event e-answer-heard
    :parameters (?d ?n - agent)
    :precondition (and {ans} (taken))
  )
  (:event e-answer-lost
    :parameters (?d ?n - agent)
    :precondition (and {ans} (taken) (not (spent)))
    :effects (spent)
  )
  (:event e-answer-none
    :parameters (?d ?n - agent)
    :precondition (and {ans} (not (taken)))
  )
  (:event e-answer-maybe-lost
    :parameters (?d ?n - agent)
    :precondition (and {ans} (taken))
  )

  (:action answer
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (read-back (e-answer-heard ?d ?n) (e-answer-lost ?d ?n) (e-answer-none ?d ?n)
                             (e-answer-maybe-lost ?d ?n))
    :observability-conditions (:and (?d Asker) (?n Answerer))
  )
""")
    o.append('\n  ;;--------------------THE NIGHT------------------\n')
    o.append("""
  ;; Pump B trips in the night, when the day shift has left.
  (:event e-trip
    :parameters (?d ?n - agent)
    :precondition (and (day ?d) (gone ?d) (night ?n) (in ?n) (not (tripped)))
    :effects (tripped)
  )

  (:action trip
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (private-ontic (e-trip ?d ?n) (nil))
    :observability-conditions (:and (?n Fully) (?d Oblivious))
  )
""")
    for k in ('a', 'c'):
        pre = '(night ?n) (in ?n) (tripped) (not (started))'
        look = '(day ?d) (gone ?d) (night ?n) (in ?n) (not (started))'
        # the standing order: A, and C only if n does not believe A's valve fitted
        order = '' if k == 'a' else f'\n                      (not {believes("?n", FITTED["a"])})'
        o.append(f"""
  ;; n looks at pump {k.upper()}'s valve from the service alley, the only place it is seen from. It may
  ;; do so as soon as its shift has begun, before any trip.
  (:event e-inspect-{k}-off
    :parameters (?d ?n - agent)
    :precondition (and {look} (off-{k}))
  )
  (:event e-inspect-{k}-fitted
    :parameters (?d ?n - agent)
    :precondition (and {look} (not (off-{k})))
  )

  (:action inspect-{k}
    :parameters (?d ?n - agent | (/= ?d ?n))
    :action-type (private-sensing (e-inspect-{k}-off ?d ?n) (e-inspect-{k}-fitted ?d ?n) (nil))
    :observability-conditions (:and (?n Fully) (?d Oblivious))
  )

  ;; n starts pump {k.upper()} if it believes the valve fitted{"" if k == "a" else ", and does not believe A's fitted: the standing order starts A first"}.
  (:event e-start-{k}-runs
    :parameters (?n - agent)
    :precondition (and {pre} (not (off-{k}))
                      {believes('?n', FITTED[k])}{order})
    :effects (started)
  )
  (:event e-start-{k}-releases
    :parameters (?n - agent)
    :precondition (and {pre} (off-{k})
                      {believes('?n', FITTED[k])}{order})
    :effects (:and (started) (released))
  )

  (:action start-{k}
    :parameters (?n - agent)
    :action-type (open-outcome-2 (e-start-{k}-runs ?n) (e-start-{k}-releases ?n) (nil))
    :observability-conditions {away}
  )
""")
    o.append(')\n')
    return ''.join(o)


GOALS = {
    'silent': '(gone d) (started)',
    'note': '(written) (gone d) (started)',
    'handover': '(gone d) (started) (not (released)) ([d] ' + handed() + ')',
    'inspect': '(gone d) (started) (not (released))',
}
WHY = {
    'silent': 'The goal says nothing of what n knows.',
    'note': 'The goal asks that a permit be left, and says nothing of what n knows.',
    'handover': 'The goal asks that d know that n knows in which state the hall was left.',
    'inspect': 'The goal says nothing of what n knows, and asks that nothing be released.',
    'note-handed': 'The goal of the handover, in the domain without the exchange: it has no solution.',
}


def world(s, checks):
    return f'w-{s}-{"office" if checks else "desk"}'


WORLDS = [(s, c) for s in STATES for c in (True, False)]


def problem(state, formulation):
    note = formulation == 'note-handed'
    goal = GOALS['handover' if note else formulation]
    names = [world(*w) for w in WORLDS]
    labels = []
    for s, c in WORLDS:
        atoms = ['(rank0)' if s == 'none' else f'(off-{s}) (rank1)'] + (['(checks)'] if c else [])
        labels.append(f'      {world(s, c)} (:and {" ".join(atoms)} (day d) (night n))')
    d = ' '.join(f'({world(s, c)} {world(s, e)})' for s in STATES for c in (True, False) for e in (True, False))
    n = ' '.join(f'({world(s, c)} {world(t, c)})' for c in (True, False) for s in STATES for t in STATES)
    return f""";; THE SHIFT HANDOVER: {'valve ' + state.upper() + ' is off' if state != 'none' else 'no valve is off'}. Written by tools/model.py.
;; {WHY[formulation]}
;; w-<the valve off>-<where n's round ends>. The designated worlds are the two d cannot rule out.

(define (problem {name(state, formulation)})
  (:domain {'shift-handover-note' if note else 'shift-handover'})
  (:requirements :general-frames :multi-pointed-models :modal-goals :negative-preconditions)
  (:agents d n)
  (:init
    :worlds ({' '.join(names)})
    :relations (
      d (:and {d})
      n (:and {n})
    )
    :labels (
{chr(10).join(labels)}
    )
    :designated ({world(state, True)} {world(state, False)})
  )
  (:goal (and {goal}))
)
"""


def name(state, formulation):
    return f'{formulation}-{state}'


def write(out):
    os.makedirs(os.path.join(out, 'instances'), exist_ok=True)
    open(os.path.join(out, 'shift-handover.epddl'), 'w').write(domain())
    open(os.path.join(out, 'shift-handover-note.epddl'), 'w').write(domain(link=False))
    open(os.path.join(out, 'shift-handover-lib.epddl'), 'w').write(LIBRARY)
    for s in STATES:
        for f in FORMULATIONS + ('note-handed',):
            open(os.path.join(out, 'instances', f'{name(s, f)}.epddl'), 'w').write(problem(s, f))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    write(ap.parse_args().out)
