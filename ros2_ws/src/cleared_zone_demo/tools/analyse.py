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
What a batch of runs shows.

    analyse.py --jobs [SEEDS]         the runs a batch makes: FORMULATION BEHAVIOUR SEED
    analyse.py BATCH [--workers N]    BATCH/runs.csv and BATCH/analysis.json

Every formulation is run against every technician, SEEDS times (5). The same seed is the
same person: they begin in the same bay and, while at work, go to the same bays.

Of each run: how it ended, the machine started or its start refused; whether the technician
was inside at that moment; when they were seen, if they were, and by which robot; and, from
the poses the robots had in the run and not from the plan, the area in which somebody could
still be, in square metres: at the start, at its least and as a curve. Three things are
checked: that the technician, as long as nobody had seen them, was inside that area at every
recorded instant; that what a robot took for the technician was where the technician stood;
that the zones the epistemic state holds possible after each leg are the contaminated
set of tools/search.py, or, on the checklist, whose model has no motion, the zones not yet
ticked off. A run in which a robot saw somebody more than 1 m from where the technician
stood, or with nobody in the hall, is a false sighting and does not count as succeeded.
Runs that batch.sh had to make again are listed with what they ended in.
"""

import argparse
import concurrent.futures
import csv
import functools
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import area as A  # noqa: E402
import course as C  # noqa: E402
import layout as L  # noqa: E402
import search as R  # noqa: E402
import technician as T  # noqa: E402

STEP = 0.4                  # s between two instants of the area


def jobs(seeds):
    return [(f, b, i) for i in range(1, seeds + 1) for f in C.FORMULATIONS for b in T.BEHAVIOURS]


def rows(d, name):
    return list(csv.DictReader(open(os.path.join(d, name))))


def track(pts):
    """The place at any time, from recorded places: a function of time."""
    t, x, y = (np.array([float(p[k]) for p in pts]) for k in ('t_sim', 'x', 'y'))
    return lambda s: (float(np.interp(s, t, x)), float(np.interp(s, t, y)))


def contaminated(f, legs):
    """The zones possible after each of these legs, (robot, from, to), while nobody is seen."""
    team = C.TEAM[f]
    at = ('s',) * len(team)
    dirty = R.ALL - {'s'} if f == 'checklist' else R.settle(R.ALL, at, C.doors(f))
    out = [sorted(dirty)]
    for r, u, v in legs:
        if f == 'checklist':
            dirty = frozenset(dirty) - {L.legs()[(u, v)]} - {p for p in (u, v) if p in ('n', 's')}
        else:
            dirty, at = R.leg(dirty, at, team.index(r), v, C.doors(f))
        out.append(sorted(dirty))
    return out


@functools.lru_cache(4096)
def sight(p, doors):
    return A.in_sight(p, doors)


def run(d):
    w, m = (json.load(open(os.path.join(d, f))) for f in ('world.json', 'mission.json'))
    f = w['formulation']
    r = {'formulation': f, 'behaviour': w['behaviour'], 'seed': w['seed'], 'result': m.get('result')}
    if m.get('result') != 'SUCCESS':
        return r, None
    lines = [(float(x['t_sim']), x['topic'], x['line'].split()) for x in rows(d, 'lines.csv')]
    acts = [(float(x['t_sim']), x['action'], x['arguments'], x['status'], x['outcome']) for x in rows(d, 'actions.csv')]
    begin = min(t for t, a, _, s, _ in acts if s == 'EXECUTING')
    orders = {x[0]: t for t, top, x in lines if top == '/hall'}
    hall = {x[0]: t for t, top, x in lines if top == '/hall/state'}
    end = orders.get('start', orders.get('refuse'))
    sights = [(float(x[1]), x[2], (float(x[3]), float(x[4]))) for t, top, x in lines if top == '/events' and x[0] == 'seen=yes']
    gone = next((t for t, top, x in lines if top == '/events' and x[0] == 'out=yes'), None)
    seen = sights[0] if sights else None
    team = C.TEAM[f]
    pose = {k: track([p for p in rows(d, 'pose.csv') if p['robot'] == k]) for k in team}
    inside = w['technician'] is not None and (gone is None or gone > end)
    person = track(rows(d, 'person.csv')) if w['technician'] else None

    keep, curve, true_in, true_n, near, pending = A.Area(w['doors']), [], 0, 0, 1e9, None
    first = float(rows(d, 'pose.csv')[0]['t_sim'])
    until = min(end, seen[0]) if seen else end
    t = first
    while t <= until + 1e-6:
        look = np.zeros_like(A.floor(w['doors']))
        for k in team:
            x, y = pose[k](t)
            look |= sight((round(x / 0.02) * 0.02, round(y / 0.02) * 0.02), w['doors'])
        keep.step(STEP if t > first else 0.0, look)
        curve.append((round(t - begin, 1), round(keep.square_metres(), 2)))
        if person:
            c = T.cell(*person(t))
            true_n += 1
            # in sight and not yet recognised, which takes two scans, is not a gap in the area
            pending = t if look[c] and pending is None else pending if look[c] else None
            true_in += bool(keep.dirty[c]) or (pending is not None and t - pending <= 1.0)
            near = min(near, *(math.dist(person(t), pose[k](t)) for k in team))
        t += STEP
    false = sum(person is None or math.dist(at, person(s)) > 1.0 for s, _, at in sights)
    # the epistemic state after each leg, against the contaminated sets
    legs = [(x[2].split()[0][-1], *x[2].split()[1].split('_to_')) for x in acts
            if x[1] == 'drive' and x[3] == 'SUCCEEDED' and x[4].endswith('-clear')]
    want = contaminated(f, legs)
    got = [x['possible'].split() for x in rows(d, 'state.csv') if not seen or float(x['t_sim']) < seen[0]]
    state = []
    for g in got:
        g = sorted(z for z in g if z != 'out')
        if not state or state[-1] != g:
            state.append(g)
    dense = [z for i, z in enumerate(want) if i == 0 or z != want[i - 1]]
    match = state == dense[:len(state)] and (bool(seen) or len(state) == len(dense))
    known = m['known']
    r.update({
        'ended': 'started' if 'start' in orders else 'refused',
        'inside_at_start': bool('start' in orders and inside),
        'end_s': round(end - begin, 1), 'planned_s': round(C.seconds(f), 1),
        'seen_s': round(seen[0] - begin, 1) if seen else None, 'seen_by': seen[1] if seen else '',
        'sight_error_m': round(math.dist(seen[2], person(seen[0])), 2) if seen and person else None,
        'false_sightings': false,
        'left_s': round(gone - begin, 1) if gone else None, 'legs': len(legs),
        'area_end_m2': 0.0 if seen else curve[-1][1], 'area_least_m2': min(a for _, a in curve), 'floor_m2': round(float(A.floor(w['doors']).sum()) * A.RES ** 2, 1),
        'true_in_area': true_in, 'true_instants': true_n, 'nearest_m': round(near, 2) if person else None,
        'estop': 'estop' in orders, 'warned_s': round(hall['machine=stopped'] - hall['machine=starting'], 1) if 'machine=stopped' in hall else None,
        'known_out': all(known[f'{k}_knows_out'] for k in team), 'possible_end': ' '.join(known[f'{team[0]}_possible']),
        'state_right': bool(match), 'start_place': ' '.join(f'{c:.2f}' for c in w['technician']) if w['technician'] else ''})
    return r, curve


def summary(rs):
    out = {}
    for f in C.FORMULATIONS:
        for b in (*T.BEHAVIOURS, 'all'):
            x = [r for r in rs if r['formulation'] == f and (b == 'all' or r['behaviour'] == b)]
            good = [r for r in x if r.get('ended') and not r['false_sightings']]
            if not x:
                continue
            s = {'runs': len(x), 'succeeded': len(good), 'started': sum(r['ended'] == 'started' for r in good),
                 'refused': sum(r['ended'] == 'refused' for r in good), 'inside_at_start': sum(r['inside_at_start'] for r in good),
                 'estop_inside': sum(r['inside_at_start'] and r['estop'] for r in good), 'false': sum(r.get('false_sightings', 0) > 0 for r in x),
                 'seen': sum(r['seen_s'] is not None for r in good), 'state_right': sum(r['state_right'] for r in good),
                 'true_in_area': sum(r['true_in_area'] for r in good), 'true_instants': sum(r['true_instants'] for r in good)}
            for k in ('end_s', 'seen_s', 'area_end_m2', 'area_least_m2', 'warned_s', 'nearest_m', 'sight_error_m'):
                v = [r[k] for r in good if r[k] is not None]
                if v:
                    s[k] = {'mean': round(sum(v) / len(v), 2), 'min': min(v), 'max': max(v)}
            un = [r for r in good if r['seen_s'] is None]
            if un:
                s['unseen_end_s'] = round(sum(r['end_s'] for r in un) / len(un), 1)
                s['unseen_area_end_m2'] = round(sum(r['area_end_m2'] for r in un) / len(un), 1)
            out[f'{f}/{b}'] = s
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('batch', nargs='?')
    ap.add_argument('--jobs', nargs='?', type=int, const=5)
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    if a.jobs:
        for j in jobs(a.jobs):
            print(*j)
        return
    dirs = [d for d in sorted(os.path.join(a.batch, x) for x in os.listdir(a.batch))
            if os.path.exists(os.path.join(d, 'mission.json')) and '.failed' not in d]
    with concurrent.futures.ProcessPoolExecutor(a.workers) as pool:
        done = list(pool.map(run, dirs))
    rs = [r for r, _ in done]
    again = []
    for x in sorted(x for x in os.listdir(a.batch) if '.failed' in x):
        p = os.path.join(a.batch, x, 'mission.json')
        again.append({'run': x, 'result': json.load(open(p)).get('result') if os.path.exists(p) else 'no outcome'})
    fields = max((list(r) for r in rs), key=len)
    with open(os.path.join(a.batch, 'runs.csv'), 'w', newline='') as h:
        w = csv.DictWriter(h, fields)
        w.writeheader()
        w.writerows(rs)
    s = summary(rs)
    curves = {f"{r['formulation']}-{r['behaviour']}-{r['seed']}": c for r, c in done if c}
    json.dump({'summary': s, 'runs': rs, 'repeated': again, 'curves': curves, 'planned_s': {f: round(C.seconds(f), 1) for f in C.FORMULATIONS}},
              open(os.path.join(a.batch, 'analysis.json'), 'w'), indent=1)
    print(f'{len(rs)} runs, {sum(r["result"] == "SUCCESS" for r in rs)} to the end, {sum(r.get("false_sightings", 0) > 0 for r in rs)} '
          f'with a false sighting; {len(again)} had been made again: ' + (', '.join(f"{x['run']} ({x['result']})" for x in again) or 'none'))
    for k, x in s.items():
        print(f"  {k:18s} {x['runs']} runs: started {x['started']}, with the technician inside {x['inside_at_start']} (stopped by them {x['estop_inside']}), refused "
              f"{x['refused']}, seen {x['seen']}; state right {x['state_right']}, true place in the area {x['true_in_area']}/{x['true_instants']}"
              + (f"; unseen: {x['unseen_end_s']} s, {x['unseen_area_end_m2']} m2 left" if 'unseen_end_s' in x else ''))


if __name__ == '__main__':
    main()
