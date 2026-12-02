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
The cases of the shift handover, the policies and what each robot knows, by runs.

A case is the state the day robot leaves the hall in ('a', 'c' or 'none': the valve that
is off), whether the night robot's round takes in the safety office, and what the link
loses ('none', the first telling, or the first answer). A policy is a tree of actions;
the runs of a formulation are the paths of its policies over every case, with the losses
no robot can rule out. What a robot knows after a history is what holds in every run in
which it has seen the same: this is the reference tools/policy_check.py holds the
product update against.
"""

import functools
import itertools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402
import steps as T  # noqa: E402

STATES = ('a', 'c', 'none')
FORMULATIONS = ('silent', 'note', 'handover', 'inspect')
LOSSES = ('none', 'tell', 'answer')


def cases(f):
    """The cases that make a difference under f: (state, checks, loss)."""
    return [(s, k, l) for s in STATES for k in ((True, False) if f == 'note' else (False,))
            for l in (LOSSES if f == 'handover' else ('none',))]


def first_choice(believed_off):
    """The pump n starts, by the standing order, if it believes this state: A unless A's valve is off."""
    return 'c' if believed_off == 'a' else 'a'


# -- policies ---------------------------------------------------------------------------
#
# A policy is a list of (action, None) and ends with (action, {event: policy}) if it branches.

def night(start):
    return [('trip', None), (f'start-{start}', None)]


def policy(state, f):
    """The joint policy for a hall left in `state`. d's part depends on the state it knows; n's
    only on what n has read or been told."""
    told = first_choice(state)
    if f == 'silent':
        return [('stow', None), ('arrive', None), ('leave', None)] + night('a')
    if f == 'inspect':
        return [('stow', None), ('arrive', None), ('leave', None), ('inspect-a', None)] + night(told)
    if f == 'note':
        read = f'reads-{state}'
        return [('stow', None), ('write', None), ('arrive', None), ('leave', None),
                ('round', {read: night(told), 'passes': night('a')})]
    again = [('tell', None), ('answer', None), ('leave', None)] + night(told)
    done = [('leave', None)] + night(told)
    return [('stow', None), ('meet_d', None), ('arrive', None), ('meet_n', None),
            ('tell', {state: [('answer', {'heard': done, 'lost': again})],
                      'lost': [('answer', None)] + again})]


GROUND = {'stow': 'stow_d', 'write': 'write_d_n', 'leave': 'leave_d', 'arrive': 'arrive_n', 'round': 'round_d_n',
          'meet_d': 'meet_d', 'meet_n': 'meet_n', 'tell': 'tell_d_n', 'answer': 'answer_d_n', 'trip': 'trip_d_n',
          'inspect-a': 'inspect-a_d_n', 'inspect-c': 'inspect-c_d_n', 'start-a': 'start-a_n', 'start-c': 'start-c_n'}
EVENTS = {'round': ('reads-a', 'reads-c', 'reads-none', 'passes'), 'tell': ('a', 'c', 'none', 'lost', 'maybe-lost'),
          'answer': ('heard', 'lost', 'none', 'maybe-lost'), 'inspect-a': ('off', 'fitted'),
          'inspect-c': ('off', 'fitted'), 'start-a': ('runs', 'releases'), 'start-c': ('runs', 'releases'),
          'write': ('a', 'c', 'none')}


def path(case, f):
    """The actions of a case under f, as [(action, event)]."""
    state, checks, loss = case
    out, node, spent, taken = [], policy(state, f), False, False
    while node:
        nxt = None
        for a, branches in node:
            ev = None
            if a == 'round':
                ev = f'reads-{state}' if checks else 'passes'
            elif a == 'tell':
                ev = 'lost' if loss == 'tell' and not spent else state
                spent, taken = spent or ev == 'lost', taken or ev != 'lost'
            elif a == 'answer':
                ev = 'none' if not taken else 'lost' if loss == 'answer' and not spent else 'heard'
                spent = spent or ev == 'lost'
            elif a == 'write':
                ev = state
            elif a.startswith('inspect'):
                ev = 'off' if a.endswith(state) else 'fitted'
            elif a.startswith('start'):
                ev = 'releases' if a.endswith('-' + state) else 'runs'
            out.append((a, ev))
            if branches:
                nxt = branches[ev]
        node = nxt
    return out


def outcome(case, f):
    p = path(case, f)
    a, ev = p[-1]
    return {'started': a[-1], 'released': ev == 'releases', 'utterances': sum(x == 'tell' or (x == 'answer' and ev != 'none') for x, ev in p)}


# -- what a robot has seen -----------------------------------------------------------------

def sees(r, case, history, after=None):
    """Robot r's local history: what it knew at the start and what it has seen since."""
    state, checks, _ = case
    out, gone = [state if r == 'd' else checks], False
    for a, ev in history:
        if r == 'd' and gone:
            continue
        if a == 'write':
            out.append((a, ev if r == 'd' else '?'))
        elif a == 'tell':
            out.append((a, '?' if r == 'd' else ev.replace('maybe-', '')))
        elif a == 'answer':
            if r == 'd':
                out.append((a, 'heard' if ev == 'heard' else 'nothing'))
            else:
                out.append((a, 'nothing' if ev == 'none' else 'spoke'))
        elif a == 'round' and r == 'd':
            continue
        else:
            out.append((a, ev))
        gone = gone or a == 'leave'
    return tuple(out)


def imagined(actions):
    """Every run in which the actions named have been done, over every state, round and loss,
    the losses that do not happen among them: what the robots reckon with."""
    out = []
    for state, checks in itertools.product(STATES, (True, False)):
        def extend(i, taken, h):
            if i == len(actions):
                out.append(((state, checks, None), tuple(h)))
                return
            a = actions[i]
            if a == 'tell':
                for ev, t in ((state, True), ('maybe-lost', taken)):
                    extend(i + 1, t, h + [(a, ev)])
            elif a == 'answer':
                for ev in (('heard', 'maybe-lost') if taken else ('none',)):
                    extend(i + 1, taken, h + [(a, ev)])
            elif a == 'write':
                extend(i + 1, taken, h + [(a, state)])
            elif a == 'round':
                wrote = any(x == 'write' for x, _ in h)
                extend(i + 1, taken, h + [(a, (f'reads-{state}' if wrote else 'reads-none') if checks else 'passes')])
            elif a.startswith('inspect'):
                extend(i + 1, taken, h + [(a, 'off' if a.endswith('-' + state) else 'fitted')])
            elif a.startswith('start'):
                extend(i + 1, taken, h + [(a, 'releases' if a.endswith('-' + state) else 'runs')])
            else:
                extend(i + 1, taken, h + [(a, None)])
        extend(0, False, [])
    return out


@functools.lru_cache(None)
def runs_of(actions):
    return tuple(imagined(list(actions)))


def cell(r, case, history):
    """The runs r cannot tell from this one. d, once gone, reckons with the hall as it left it."""
    acts = [a for a, _ in history]
    if r == 'd' and 'leave' in acts:
        history = history[:acts.index('leave') + 1]
        # what n did beside d while d was still in the hall is in the history d has
        acts = [a for a, _ in history]
    mine = sees(r, case, history)
    return [(c, h) for c, h in runs_of(tuple(acts)) if sees(r, c, h) == mine], history


def knows_state(r, case, history):
    cs, _ = cell(r, case, history)
    return len({c[0] for c, _ in cs}) == 1


def believes(r, case, history):
    """The state r holds most plausible: 'none', unless it knows better."""
    states = {c[0] for c, _ in cell(r, case, history)[0]}
    return 'none' if 'none' in states else (next(iter(states)) if len(states) == 1 else None)


def d_knows_n_knows(case, history):
    cs, _ = cell('d', case, history)
    return all(knows_state('n', c, h) for c, h in cs)


def n_knows_d_knows(case, history):
    """K_n K_d K_n: whether n knows that it has been heard."""
    cs, _ = cell('n', case, history)
    return all(d_knows_n_knows(c, h) for c, h in cs)


# -- time -----------------------------------------------------------------------------------

def durations(case, f):
    """Seconds each action of a case takes from where the one before it leaves the robot, by
    tools/steps.py's scripts: [(action, seconds)]. The night's trip is left out of the reckoning."""
    state, checks, _ = case
    scripts = T.scripts(f, state, checks)
    pose = {r: T.origin(r, state) for r in 'dn'}
    out = []
    for a, _ in path(case, f):
        r = 'd' if a in ('stow', 'write', 'leave', 'meet_d', 'tell') else 'n'
        t, pose[r] = T.seconds([s for s in scripts[a] if not s.startswith('until')], pose[r])
        out.append((a, t))
    return out


def to_flow(case, f):
    """Seconds from the trip to a standby pump running, None if it releases."""
    p, d = path(case, f), durations(case, f)
    i = [a for a, _ in p].index('trip')
    return None if p[-1][1] == 'releases' else sum(t for _, t in d[i + 1:]) - 4.0


def ready(case, f):
    """Seconds from the first action to n standing at its desk, when nothing runs side by side."""
    d = durations(case, f)
    return sum(t for a, t in d[:[a for a, _ in d].index('trip') + 1])


def main():
    for f in FORMULATIONS:
        print(f)
        for c in cases(f):
            p = path(c, f)
            i = [a for a, _ in p].index('leave')
            before, o = p[:i], outcome(c, f)
            t = to_flow(c, f)
            print(f'  off {c[0]:4s} office {int(c[1])} loss {c[2]:6s}: at departure K_n {int(knows_state("n", c, before))} '
                  f'K_dK_n {int(d_knows_n_knows(c, before))} K_nK_dK_n {int(n_knows_d_knows(c, before))}; starts {o["started"]} '
                  f'{"RELEASES" if o["released"] else f"in {t:5.1f} s"}; {o["utterances"]} utterances; at the desk by {ready(c, f):.0f} s; '
                  + ' '.join(a + (f':{e}' if e else '') for a, e in p))


if __name__ == '__main__':
    main()
