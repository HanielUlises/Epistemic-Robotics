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
# A batch of runs over lanes.
#
#   [RATE=3] batch.sh OUT [LANES]
#
# The runs are those tools/analyse.py --jobs lists. Runs already written are
# skipped, and a run that did not succeed is made again, once,
# its folder kept as .failed: tools/analyse.py lists those.
set -u
OUT=$(realpath -m "$1"); LANES=${2:-4}; export RATE=${RATE:-3}
HERE=$(dirname "$(realpath "$0")")
mkdir -p "$OUT"
mapfile -t jobs < <(python3 "$HERE/analyse.py" --jobs)
lane() {
  local l=$1
  for ((k = l - 1; k < ${#jobs[@]}; k += LANES)); do
    set -- ${jobs[$k]}
    local dir="$OUT/$1-$2-$3"
    for try in 1 2; do
      grep -q SUCCESS "$dir/mission.json" 2>/dev/null && break
      [ -d "$dir" ] && mv "$dir" "$dir.failed"
      bash "$HERE/run_one.sh" "$1" "$2" "$3" "$dir" "$l" >> "$OUT/batch.log" 2>&1
    done
  done
}
export CLEARED_ZONE_TABLES=$OUT/tables
python3 "$HERE/technician.py" --tables || exit 1
date '+%F %T start' >> "$OUT/batch.log"
for l in $(seq 1 "$LANES"); do lane "$l" & done
wait
date '+%F %T finished' >> "$OUT/batch.log"
