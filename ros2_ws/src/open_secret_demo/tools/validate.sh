#!/bin/bash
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
#
# Everything about a secret told in the open that needs no simulator.
#
#   [HANDS=all] [JOBS=4] validate.sh
#
#   1. the rule: what each formulation gives over the 140 deals, and that the rule
#      kept in rule/drawn.json is the linear programme's solution;
#   2. the floor: tools/check_views.py, every leg and what every laser sees;
#   3. the policies: tools/policy_check.py replays every policy of every hand
#      through plank's grounding and the repository's product update: every action
#      applies, every leaf meets the goal, and after the reply what a, b and c
#      know is compared with tools/deals.py;
#   4. Aletheia, unmodified, plans the problems itself: for each hand the one that
#      keeps the secret, and the one in which c also knows a's habit. HANDS=all
#      takes the 35 hands and some minutes; without it only hand 1, 2, 4.
#
# The checks do not depend on one another and run side by side, JOBS planners at a
# time. Everything written goes to OUT.
set -e
HERE=$(dirname "$(realpath "$0")")
EPDDL=${EPDDL:-$(realpath "$HERE/../../../../epddl-workspace/open-secret")}
PLANK=${PLANK:-$HOME/plank/build/plank}
PLANNER=${EPISTEMIC_PLANNER:-$HOME/watcher_overlay_ws/install/aletheia/bin/epistemic_planner}
LIB=${PLANK_LIB:-$HOME/plank/benchmarks/libraries/intermediate.epddl}
OUT=$(realpath -m "${OUT:-$(mktemp -d)}"); JOBS=${JOBS:-4}
mkdir -p "$OUT"

python3 "$HERE/model.py" --out "$EPDDL"
python3 "$HERE/make_pddl.py" --out "$HERE/../pddl"
if [ "${HANDS:-}" = all ]; then python3 "$HERE/model.py" --out "$OUT/ep" --all; else python3 "$HERE/model.py" --out "$OUT/ep"; fi

solve() {
  local i=$1 d=open-secret t0
  [[ $i == *-habit ]] && d=open-secret-habit
  mkdir -p "$OUT/tasks/$i"
  "$PLANK" export -d "$OUT/ep/$d.epddl" -p "$OUT/ep/instances/$i.epddl" -l "$LIB" "$OUT/ep/open-secret-lib.epddl" \
      -o "$OUT/tasks/$i" > "$OUT/tasks/$i/plank.log" 2>&1 || { echo "$i,,plank failed,"; return; }
  t0=$(date +%s.%N)
  timeout "${ALETHEIA_LIMIT:-900}" "$PLANNER" --task "$OUT/tasks/$i/$i.json" --plan "$OUT/tasks/$i/plan.json" \
      --conditional --threads 1 > "$OUT/tasks/$i/log" 2>&1 || true
  local said; said=$(grep -oE 'Solution found|no solution exists' "$OUT/tasks/$i/log" | head -1)
  echo "$i,$(echo "$(date +%s.%N) - $t0" | bc | xargs printf '%.1f'),${said:-no answer},$(grep -oE '^\[validator\] [A-Z]+' "$OUT/tasks/$i/log" | head -1 | cut -d' ' -f2)"
}
export -f solve; export OUT PLANK PLANNER LIB ALETHEIA_LIMIT

( python3 "$HERE/deals.py" > "$OUT/deals.txt" 2>&1 ) & A=$!
( python3 "$HERE/check_views.py" > "$OUT/views.txt" 2>&1 ) & B=$!
( python3 "$HERE/policy_check.py" > "$OUT/policies.txt" 2>&1 ) & C=$!
( (cd "$OUT/ep/instances" && ls) | sed 's/\.epddl$//' | grep -v -- '-open$' | xargs -P "$JOBS" -I{} bash -c 'solve {}' > "$OUT/aletheia.csv" ) & D=$!
bad=0
wait $A || bad=1; echo "== 1. the rule"; sed 's/^/  /' "$OUT/deals.txt"
wait $B || bad=1; echo "== 2. the floor"; tail -4 "$OUT/views.txt"
wait $C || bad=1; echo "== 3. the policies"; sed 's/^/  /' "$OUT/policies.txt"
wait $D || bad=1; echo "== 4. Aletheia"
python3 - "$OUT/aletheia.csv" <<'PY'
import csv, sys
rows = sorted(csv.reader(open(sys.argv[1])))
for name, habit in (('the convention', False), ('the habit known', True)):
    rs = [r for r in rows if r[0].endswith('-habit') == habit]
    said = {}
    for r in rs:
        said.setdefault(r[2] + (f', its validator {r[3]},' if r[3] else ''), []).append(float(r[1] or 0))
    print(f'  {name}, {len(rs)} hands: ' + '; '.join(
        f'{k} for {len(v)}, in {min(v):.1f} to {max(v):.1f} s' for k, v in said.items()))
PY
echo "  written to $OUT"
exit $bad
