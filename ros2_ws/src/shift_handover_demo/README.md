# shift_handover_demo

A shift handover between two robots. Three pumps stand in a hall: B is on duty,
A and C are standby pumps. The robot of the outgoing shift, `d`, has removed the
relief valve of A, that of C, or none; it stows the valve on the bench, ends its
shift and leaves. The robot of the incoming shift, `n`, has to start a standby
pump when B trips: A by the standing order, C if A is out of service. A pump
started without its relief valve releases, and the pump occludes the valve from
the start panel.

`n` does not know the state of the hall, knows that it does not, and believes
the valves fitted: a removed valve has rank 1 in Spohn's sense, written with the
atoms `rank0` and `rank1`. `d` knows the state. The goal of the handover is a
condition on `d` at its departure: it knows that `n` knows the state,
`K_d (K_n off_a or K_n off_c or K_n neither)`.

| formulation | actions of `d` at the end of its shift | release |
| --- | --- | --- |
| `silent` | stows the valve and leaves | if A's valve is removed |
| `note` | also places a permit in the rack of the safety office, which the round of `n` may or may not include | if A's valve is removed and the round does not include the office |
| `handover` | meets `n`, tells it the state over a link that may lose an utterance, and leaves after a received read-back | never |
| `inspect` | as `silent`; `n` inspects A's valve from the service alley on arrival | never |

The knowledge of `d` is invariant after its departure, since every later event
is unobserved by it. A permit therefore does not achieve the goal, whether or
not it is read, and in the domain without the exchange Aletheia exhausts the
search space and reports that no solution exists. One telling and one received
read-back are necessary and sufficient; common knowledge is not reached. The
inspection avoids the release without any action of `d`, at the cost of a drive
behind the pumps at every change of shift, and `d` leaves without the knowledge
that the goal requires.

The distribution of information follows findings of the public inquiry into the
Piper Alpha disaster (The Hon. Lord Cullen, HMSO, Cm 1310, 1990, §1.5, §11.4 and
§11.13). The accident is not reconstructed.

Page: <https://hanielulises.github.io/Epistemic-Robotics/shift_handover.html>.

## Layout

- `tools/layout.py` defines the hall; `tools/steps.py` the script of each action
  and its duration.
- `tools/shift.py` holds the 21 cases, the policies, and the knowledge of each
  robot computed over runs: a robot knows what holds in every course of events
  with the same local history.
- `tools/model.py` writes the EPDDL (`epddl-workspace/shift-handover/`): six
  worlds, 25 atoms, 26 ground actions. The telling is a single action for the
  three states, since its identity would otherwise reveal the state. The link
  loses at most one utterance; an event of loss that is not designated keeps the
  bound from the robots.
- `tools/plan.py` is the command that the AletheiaPlanSolver plugin calls. It
  returns the policy of `tools/shift.py`, which the plugin validates against the
  grounded task. The policies are written by hand: the plan that Aletheia finds
  for the handover branches on losses that neither robot observes (`--search`
  returns it).
- `tools/policy_check.py` replays every policy through plank's grounding and the
  repository's product update, compares the knowledge of the robots at every
  node with the computation over runs, and checks that each robot takes the same
  action wherever its local history is the same. It also replays the departure
  under the rule that `d` leaves only if `K_d Kw_n` holds, after which the state
  is common knowledge.
- `tools/check_floor.py` checks clearances, the meeting place, the range of the
  link, and the positions from which the laser sees a valve: the alley, and none
  of 303 positions sampled on the other routes of `n`.
- `src/robot_node.cpp` executes the script of an action; `src/plant_plugin.cpp`
  is the plant: valves, permits, doors, the trip, the pumps and the release.
- `scripts/link_node.py` is the link and its losses. A missing read-back is
  reported when the waiting time of `d` has elapsed, whether it was lost or never
  made. `scripts/percept_node.py` publishes the laser returns behind a pump and
  the content of the rack; `scripts/recorder.py` records, and
  `scripts/mission.py` plans and executes.

The state of the hall is a parameter of the action nodes of `d`, of the sending
end of the link, of the planner and of the grounded task, and of no node of `n`.
In the executor's vocabulary the robots are `robot_d` and `robot_n`, since YAML
reads a bare `n` as a Boolean.

## Running it

```sh
bash tools/validate.sh                              # floor, policies, and Aletheia on the fifteen problems
python3 tools/shift.py                              # the 21 cases: knowledge, pump started, planned times
python3 tools/plan.py --state a --formulation handover --show
bash tools/run_one.sh a handover no answer 1 RUN 1  # state, formulation, office, loss, seed, output, lane
bash tools/batch.sh BATCH 7
python3 tools/analyse.py BATCH                      # runs.csv and analysis.json
```

`batch.sh` repeats once a run that ends without an outcome and keeps the first
attempt as `RUN.failed1`; `analyse.py` counts and lists these. Runs use ROS
domain 70 + lane and Gazebo port 11470 + lane, and the executor patch of
`belief_revision_demo` (`EXECUTOR_PATCH_WS`).
