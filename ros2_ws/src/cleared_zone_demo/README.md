# cleared_zone_demo

The cleared zone. A press hall is to be started and a technician may still be in
it, on the move, whereabouts unknown. Two machine cells stand in the hall; a
corridor runs round them and a cross aisle between them, so that its floor has
two circuits. Robots drive through the aisles and see whoever is in them. What a
robot knows of an aisle expires when it looks away: somebody could have walked
in. The machine starts when every robot knows that nobody is anywhere in the hall.

| formulation | robots | what it does |
| --- | --- | --- |
| `checklist` | 2 | looks at each aisle once, the two robots side by side, and starts |
| `one` | 1 | goes round both circuits twice, and refuses the start |
| `pair` | 2 | one holds the cross aisle, with both crossings in sight, while the other goes round |
| `doors` | 1 | the same guarantee with two fire doors shut, which cut the circuits |

The checklist establishes that for every aisle there is a moment at which nobody
was in it. The start needs a moment at which nobody is in any. For a technician
who stands still the two are the same, and the checklist's own model, in which
what has been checked stays checked, proves its start right; for one who walks
they are not.

In the other three domains a leg has one event for every zone the technician may
have walked to meanwhile, and a robot cannot tell these from one another nor from
there being nobody. The zones a robot holds possible are then the contaminated set
of graph searching (Parsons, 1978), and the start's guard, that every robot knows
the hall to be empty, holds when that set is empty. Aletheia exhausts the
problem of one robot with the circuits open: there is no plan.

Page: <https://hanielulises.github.io/Epistemic-Robotics/cleared_zone.html>.

## Layout

- `tools/layout.py` is the hall: the cells, the service bays, the stations, the
  nine zones and the two fire doors.
- `tools/search.py` computes the contaminated set after a leg and searches the
  plans over it; `tools/area.py` holds it against the hall's floor, in cells of
  0.1 m, for a person of any speed.
- `tools/course.py` is who drives where and when; `tools/plan.py` is the policy
  over a course, which the AletheiaPlanSolver plugin calls for and validates.
- `tools/model.py` writes the EPDDL (`epddl-workspace/cleared-zone/`): four
  domains over the same hall. `tools/policy_check.py` replays every policy through
  plank's grounding and the repository's product update and compares what each
  robot holds possible at every node with the contaminated set, or, on the
  checklist, whose model has no motion, with the zones not yet ticked off.
- `tools/technician.py` has the technician's four behaviours: `still`, `walk`,
  `evader` (the worst case, worked out backwards from the robots' course) and
  `gone`.
- `scripts/watch_node.py`, one for each robot, finds a person in its own robot's
  laser scan: returns that come from nothing known to stand in the hall.
  `scripts/technician_node.py` moves the technician, `src/hall_plugin.cpp` the
  machines, the gate and the actor; `src/robot_node.cpp` drives.
- `scripts/recorder.py` records and `scripts/mission.py` plans and executes.

If the machine is started with the technician inside, a warning of three seconds
comes before it moves, and the technician presses the emergency stop of the aisle.

## Running it

```sh
bash tools/validate.sh                               # the floor, the search, the policies, Aletheia, the technicians
python3 tools/search.py                              # what one robot and two can clear
python3 tools/plan.py --formulation pair --show
bash tools/run_one.sh pair evader 1 RUN 1            # formulation, technician, seed, output, lane
bash tools/batch.sh BATCH 7
python3 tools/analyse.py BATCH                       # runs.csv and analysis.json
```

A run that does not succeed is made again once, its folder kept as `.failed`;
the analysis lists those runs, and does not count as succeeded a run in which a
robot took something else for the technician.

Runs use ROS domain 80 + lane and Gazebo port 11480 + lane, and the executor
patch of `belief_revision_demo` (`EXECUTOR_PATCH_WS`).

## The epistemic executor's patch

A leg has up to ten events nobody can tell apart, so that every one multiplies
the worlds of the epistemic state, most of them bisimilar. After six legs of the
pair's policy the state had 2,593 worlds and the update no longer answered in time.
`patches/plansys2_epistemic_executor-contract-state.patch` adds the parameter
`contract_state` to the epistemic state node, false by default: with it the state
is replaced by its bisimulation contraction after every update. The contraction is
Aletheia's.

```sh
mkdir -p ~/epistemic_contract_ws/src && cp -rL ~/watcher_overlay_ws/src/plansys2_epistemic_executor ~/epistemic_contract_ws/src/
(cd ~/epistemic_contract_ws/src && patch -p1 < .../cleared_zone_demo/patches/plansys2_epistemic_executor-contract-state.patch)
(cd ~/epistemic_contract_ws && colcon build --packages-select plansys2_epistemic_executor)
```

`tools/run_one.sh` sources it after the overlay that has Aletheia's subjective
branching (`EPISTEMIC_PATCH_WS`).
