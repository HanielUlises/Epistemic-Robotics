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

    analyse.py --jobs [SEEDS]    the runs a batch makes: STATE FORMULATION OFFICE LOSS SEED
    analyse.py BATCH             BATCH/runs.csv and BATCH/analysis.json

Every case that makes a difference to a formulation is run SEEDS times (3): the three
states d may leave the hall in, by whether n's round takes in the safety office under
`note` and by what the link loses under `handover`.

Of each run: whether d had been read back to before it left, whether n's pad, card or
laser had told it the state by then and by the start, which pump n started and whether
it ran or released, the seconds from the trip to flow, the utterances; and what the
epistemic state held at the end, against tools/shift.py's reckoning by runs. A card or a
laser reading counts only if it says how the hall was left, and one that does not is
counted apart. tools/batch.sh makes a run that ended without SUCCESS once more and keeps
the first attempt as RUN.failed<i>: these are counted and listed.
"""

import argparse
import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402
import shift as S  # noqa: E402


def jobs(seeds):
    return [(s, f, 'yes' if k else 'no', l, i) for i in range(1, seeds + 1) for f in S.FORMULATIONS for s, k, l in S.cases(f)]


def rows(d, name):
    return list(csv.DictReader(open(os.path.join(d, name))))


def run(d):
    w, m = (json.load(open(os.path.join(d, f))) for f in ('world.json', 'mission.json'))
    f, case = w['formulation'], (w['state'], w['office'], w['loss'])
    r = {'formulation': f, 'state': w['state'], 'office': w['office'], 'loss': w['loss'], 'seed': w['seed'], 'result': m.get('result')}
    if m.get('result') != 'SUCCESS':
        return r
    lines = [(float(x['t_sim']), x['topic'], x['line'].split()) for x in rows(d, 'lines.csv')]
    acts = {}
    for x in rows(d, 'actions.csv'):
        acts.setdefault((x['action'], x['arguments']), {})[x['status']] = (float(x['t_sim']), x['outcome'])
    begin, first = {k[0]: v['EXECUTING'][0] for k, v in acts.items() if 'EXECUTING' in v}, min(
        v['EXECUTING'][0] for v in acts.values() if 'EXECUTING' in v)
    path, want = S.path(case, f), S.outcome(case, f)
    heard = [t for t, top, x in lines if top == '/n/percept' and x[0].startswith('heard=')]
    true = {f'rack={case[0]}'} | {f'valve-{k}={"off" if case[0] == k else "fitted"}' for k in 'ac'}
    looked = [(t, x[0]) for t, top, x in lines if top == '/n/percept' and x[0].startswith(('rack=', 'valve-'))]
    read = [t for t, x in looked if x in true]
    back = [t for t, top, x in lines if top == '/d/percept' and x[0].startswith('answer=')]
    said = [x[0] for _, top, x in lines if top == '/events']
    desk = [float(x['t_sim']) for x in rows(d, 'pose.csv') if x['robot'] == 'n' and float(x['t_sim']) > begin['arrive']
            and math.dist((float(x['x']), float(x['y'])), L.MARK['desk'][:2]) < 0.3]
    plant = {x[0]: float(x[1]) for _, top, x in lines if top == '/plant/state'}
    pump = next(k for k in plant if k.startswith('pump-'))
    known = m['known']
    end = (case[0], case[1], None)
    # n's way: is a valve ever in the laser's sight before n goes behind a pump?
    pts = [(float(x['x']), float(x['y'])) for x in rows(d, 'pose.csv') if x['robot'] == 'n']
    dpt = {round(float(x['t_sim']), 1): (float(x['x']), float(x['y'])) for x in rows(d, 'pose.csv') if x['robot'] == 'd'}
    npt = {round(float(x['t_sim']), 1): (float(x['x']), float(x['y'])) for x in rows(d, 'pose.csv') if x['robot'] == 'n'}
    boxes = L.boxes() + [L.valve_box(k) for k in L.PUMPS]
    r.update({
        'd_left_s': round(acts[('leave', 'robot_d')]['SUCCEEDED'][0] - first, 1),
        'leave_began_s': round(begin['leave'] - first, 1),
        'n_told_at_departure': bool(heard) and heard[0] < begin['leave'],
        'd_read_back_at_departure': bool(back) and back[0] < begin['leave'],
        'n_read_before_start': bool(read) and read[0] < begin['start'],
        'misread': len([x for _, x in looked if x not in true]) + len([x for _, top, x in lines if top == '/n/percept' and x[0].startswith('heard=') and x[0] != f'heard={case[0]}']),
        'desk_s': round(desk[0] - first, 1) if desk else None, 'round_s': round(desk[0] - begin['arrive'], 1) if desk else None,
        'as_reckoned': [e for a, e in path if a in ('tell', 'answer')] == [x.split('=')[1] for x in said],
        'utterances': len([x for x in said if x != 'answer=none']),
        'started': pump[5], 'released': pump.endswith('releases'),
        'as_expected': pump[5] == want['started'] and pump.endswith('releases') == want['released'],
        'flow_s': None if pump.endswith('releases') else round(plant[pump] - plant['tripped=b'], 1),
        'planned_flow_s': None if want['released'] else round(S.to_flow(case, f), 1),
        'desk_before_trip': all(abs(a - b) < 0.3 for a, b in zip(min(npt.items(), key=lambda q: abs(q[0] - plant['tripped=b']))[1], L.MARK['desk'])),
        'near_m': round(min(math.dist(dpt[t], npt[t]) for t in dpt if t in npt), 2),
        'clear_m': round(min(L.box_distance(p, b) for p in pts + list(dpt.values()) for b in boxes), 2),
        'state_right': known['n_knows'] == S.knows_state('n', end, path) and known['d_knows_n_knows'] == S.d_knows_n_knows(end, path)
        and known['n_knows_d_knows'] == S.n_knows_d_knows(end, path) and known['released'] == want['released'],
        'mission_s': m['t_mission_sim']})
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('batch', nargs='?')
    ap.add_argument('--jobs', nargs='?', type=int, const=3)
    a = ap.parse_args()
    if a.jobs:
        for j in jobs(a.jobs):
            print(*j)
        return
    ds = sorted(d for d in os.listdir(a.batch) if os.path.exists(os.path.join(a.batch, d, 'mission.json')) and '.failed' not in d)
    rs = [run(os.path.join(a.batch, d)) for d in ds]
    failed = []
    for d in sorted(x for x in os.listdir(a.batch) if '.failed' in x):
        p = os.path.join(a.batch, d, 'mission.json')
        failed.append([d, json.load(open(p)).get('result') if os.path.exists(p) else 'NO_OUTCOME'])
    keys = list(dict.fromkeys(k for r in rs for k in r))
    w = csv.DictWriter(open(os.path.join(a.batch, 'runs.csv'), 'w', newline=''), keys)
    w.writeheader()
    w.writerows(rs)
    out = {}
    for f in S.FORMULATIONS:
        ok = [r for r in rs if r['formulation'] == f and r['result'] == 'SUCCESS']
        if not ok:
            continue
        flow = [r['flow_s'] for r in ok if r['flow_s'] is not None]
        plan = [r['planned_flow_s'] for r in ok if r['flow_s'] is not None]

        def count(k):
            return sum(bool(r[k]) for r in ok)

        def mean(xs):
            return round(sum(xs) / len(xs), 1) if xs else None
        out[f] = {'runs': sum(r['formulation'] == f for r in rs), 'success': len(ok), 'released': count('released'),
                  'as_expected': count('as_expected'), 'as_reckoned': count('as_reckoned'), 'state_right': count('state_right'),
                  'd_read_back_at_departure': count('d_read_back_at_departure'), 'n_told_at_departure': count('n_told_at_departure'),
                  'desk_before_trip': count('desk_before_trip'), 'flow_s': mean(flow), 'planned_flow_s': mean(plan),
                  'flow_a_s': mean([r['flow_s'] for r in ok if r['started'] == 'a' and r['flow_s']]),
                  'flow_c_s': mean([r['flow_s'] for r in ok if r['started'] == 'c' and r['flow_s']]),
                  'n_read_before_start': count('n_read_before_start'), 'misread': sum(r['misread'] for r in ok),
                  'desk_s': mean([r['desk_s'] for r in ok if r['desk_s']]), 'round_s': mean([r['round_s'] for r in ok if r['round_s']]),
                  'leave_began_s': mean([r['leave_began_s'] for r in ok]), 'd_left_s': mean([r['d_left_s'] for r in ok]),
                  'utterances': mean([r['utterances'] for r in ok]), 'near_m': min(r['near_m'] for r in ok),
                  'clear_m': min(r['clear_m'] for r in ok), 'mission_s': mean([r['mission_s'] for r in ok])}
        print(f'{f}: {out[f]}')
    bad = [r for r in rs if r['result'] != 'SUCCESS' or not (r['as_expected'] and r['as_reckoned'] and r['state_right']
           and r['desk_before_trip']) or r['misread']]
    for r in bad:
        print('NOT AS EXPECTED', r)
    missing = [j for j in jobs(3) if not any((r['state'], r['formulation'], 'yes' if r['office'] else 'no', r['loss'], int(r['seed'])) == j for r in rs)]
    print(f'{len(rs)} runs, {len(bad)} not as expected, {len(missing)} missing; {len(failed)} first attempts without SUCCESS, made again')
    for d, why in failed:
        print('  made again:', d, why)
    out['batch'] = {'runs': len(rs), 'bad': len(bad), 'missing': len(missing), 'made_again': failed}
    json.dump(out, open(os.path.join(a.batch, 'analysis.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
