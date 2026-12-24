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
# Everything about the cleared zone that needs no simulator.
#
#   [JOBS=4] [WALKERS=1000] validate.sh
#
#   1. the floor: tools/area.py, every leg beside every place of the other robot: the zones
#      hold what the hall's floor, in cells of 0.1 m, says; and the area along each course;
#   2. the search: tools/search.py, what one robot and what two can clear;
#   3. the policies: tools/policy_check.py replays them through plank's grounding and the
#      repository's product update, and checks at every node that what the robots hold
#      possible is the contaminated set, or, on the checklist, the zones not yet ticked off;
#   4. Aletheia, unmodified, plans the four problems itself, a robot's branch being what it
#      observes: three have a plan, and one robot with the circuits open has none;
#   5. the technicians: tools/technician.py, WALKERS people at work and the worst case
#      against each course as planned.
#
# The checks do not depend on one another and run side by side. Everything written goes to OUT.
set -e
HERE=$(dirname "$(realpath "$0")")
EPDDL=${EPDDL:-$(realpath "$HERE/../../../../epddl-workspace/cleared-zone")}
export PLANK=${PLANK:-$HOME/plank/build/plank}
export PLANNER=${EPISTEMIC_PLANNER:-$HOME/watcher_overlay_ws/install/aletheia/bin/epistemic_planner}
export LIB=${PLANK_LIB:-$HOME/plank/benchmarks/libraries/intermediate.epddl}
OUT=$(realpath -m "${OUT:-$(mktemp -d)}"); JOBS=${JOBS:-4}
export OUT EPDDL
mkdir -p "$OUT"
python3 "$HERE/model.py" --out "$EPDDL"
python3 "$HERE/make_pddl.py" --out "$HERE/../pddl"

solve() {
  local i=$1 t0 log=$OUT/tasks/$1/log
  mkdir -p "$OUT/tasks/$i"
  "$PLANK" export -d "$EPDDL/cleared-zone-$i.epddl" -p "$EPDDL/instances/$i.epddl" -l "$LIB" "$EPDDL/cleared-zone-lib.epddl" \
      -o "$OUT/tasks/$i" > "$OUT/tasks/$i/plank.log" 2>&1 || { echo "$i,,plank failed,,,"; return; }
  t0=$(date +%s.%N)
  timeout "${ALETHEIA_LIMIT:-300}" "$PLANNER" --task "$OUT/tasks/$i/$i.json" --plan "$OUT/tasks/$i/plan.json" \
      --conditional --subjective auto --threads 1 > "$log" 2>&1 || true
  echo "$i,$(echo "$(date +%s.%N) - $t0" | bc | xargs printf '%.2f'),$(grep -oE 'Solution found|no solution exists' "$log" | head -1),$(grep -oE '(found|exhausted) at depth [0-9]+' "$log" | head -1 | grep -oE '[0-9]+$'),$(grep -oE 'Expanded=[0-9]+' "$log" | head -1 | cut -d= -f2),$(grep -oE '^\[validator\] [A-Z]+' "$log" | head -1 | cut -d' ' -f2)"
}
export -f solve
part() { local name=$1; shift; ( rc=0; "$@" > "$OUT/$name.txt" 2>&1 || rc=$?; echo $rc > "$OUT/$name.rc" ) & }
part floor python3 "$HERE/area.py"
part search python3 "$HERE/search.py"
part policies python3 "$HERE/policy_check.py" --out "$OUT/ep"
part technicians python3 "$HERE/technician.py" --runs "${WALKERS:-1000}" --jobs "$JOBS"
printf '%s\n' pair one doors checklist | xargs -P "$JOBS" -I{} bash -c 'solve {}' | sort > "$OUT/aletheia.csv"
wait
for x in floor search policies technicians; do echo "the $x"; cat "$OUT/$x.txt"; done
echo 'Aletheia: instance, seconds, answer, depth, expanded, its validator'; sed 's/^/  /' "$OUT/aletheia.csv"
solved=$(grep -cE '^(pair|doors|checklist),.*Solution found.*,OK$' "$OUT/aletheia.csv" || true)
none=$(grep -c '^one,.*no solution exists' "$OUT/aletheia.csv" || true)
[ "$(cat "$OUT"/{floor,search,policies,technicians}.rc | tr -d '\n')" = 0000 ] && [ "$solved" = 3 ] && [ "$none" = 1 ] && echo 'all as expected'
