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
# Everything about the shift handover that needs no simulator.
#
#   [JOBS=4] validate.sh
#
#   1. the floor: tools/check_floor.py, every leg, what the laser returns behind a pump
#      and that no valve is in its sight anywhere else on the night robot's way;
#   2. the policies: tools/policy_check.py replays every policy of every state through
#      plank's grounding and the repository's product update, and checks at every node
#      what the robots know against tools/shift.py's reckoning by runs;
#   3. Aletheia, unmodified, plans the fifteen problems itself: the three states d may
#      leave the hall in, under each formulation, and under a note alone with the goal
#      that d know that n knows, for which there is no plan.
#
# The checks do not depend on one another and run side by side, JOBS planners at a time.
# Everything written goes to OUT.
set -e
HERE=$(dirname "$(realpath "$0")")
EPDDL=${EPDDL:-$(realpath "$HERE/../../../../epddl-workspace/shift-handover")}
export PLANK=${PLANK:-$HOME/plank/build/plank}
export PLANNER=${EPISTEMIC_PLANNER:-$HOME/watcher_overlay_ws/install/aletheia/bin/epistemic_planner}
export LIB=${PLANK_LIB:-$HOME/plank/benchmarks/libraries/intermediate.epddl}
OUT=$(realpath -m "${OUT:-$(mktemp -d)}"); JOBS=${JOBS:-4}
export OUT EPDDL
mkdir -p "$OUT"
python3 "$HERE/model.py" --out "$EPDDL"
python3 "$HERE/make_pddl.py" --out "$HERE/../pddl"

solve() {
  local i=$1 d=shift-handover t0
  [[ $i == note-handed-* ]] && d=shift-handover-note
  mkdir -p "$OUT/tasks/$i"
  "$PLANK" export -d "$EPDDL/$d.epddl" -p "$EPDDL/instances/$i.epddl" -l "$LIB" "$EPDDL/shift-handover-lib.epddl" \
      -o "$OUT/tasks/$i" > "$OUT/tasks/$i/plank.log" 2>&1 || { echo "$i,,plank failed,"; return; }
  t0=$(date +%s.%N)
  timeout "${ALETHEIA_LIMIT:-300}" "$PLANNER" --task "$OUT/tasks/$i/$i.json" --plan "$OUT/tasks/$i/plan.json" \
      --conditional --threads 1 > "$OUT/tasks/$i/log" 2>&1 || true
  local said; said=$(grep -oE 'Solution found|no solution exists' "$OUT/tasks/$i/log" | head -1)
  echo "$i,$(echo "$(date +%s.%N) - $t0" | bc | xargs printf '%.1f'),${said:-no answer},$(grep -oE '^\[validator\] [A-Z]+' "$OUT/tasks/$i/log" | head -1 | cut -d' ' -f2)"
}
export -f solve
( python3 "$HERE/check_floor.py" > "$OUT/floor.txt" 2>&1; echo $? > "$OUT/floor.rc" ) &
( python3 "$HERE/policy_check.py" --out "$OUT/ep" > "$OUT/policies.txt" 2>&1; echo $? > "$OUT/policies.rc" ) &
for f in silent note handover inspect note-handed; do for s in a c none; do echo "$f-$s"; done; done \
  | xargs -P "$JOBS" -I{} bash -c 'solve {}' | sort > "$OUT/aletheia.csv"
wait
echo 'the floor'; cat "$OUT/floor.txt"
echo 'the policies'; cat "$OUT/policies.txt"
echo 'Aletheia: instance, seconds, answer, its validator'; sed 's/^/  /' "$OUT/aletheia.csv"
solved=$(grep -v note-handed "$OUT/aletheia.csv" | grep -c 'Solution found,OK' || true)
none=$(grep note-handed "$OUT/aletheia.csv" | grep -c 'no solution exists' || true)
echo "  $solved of 12 solved and validated; $none of 3 without a solution"
[ "$(cat "$OUT/floor.rc")$(cat "$OUT/policies.rc")" = 00 ] && [ "$solved" = 12 ] && [ "$none" = 3 ] && echo 'all as expected'
