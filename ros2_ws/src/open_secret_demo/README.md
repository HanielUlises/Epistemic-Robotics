# open_secret_demo

A secret told in the open. A seven-sided hall with a covered crate in each of
seven bays: three are robot `a`'s, three robot `b`'s, one robot `c`'s, and each
robot has been told its own bays and nothing else. `a` and `b` belong to one
carrier and must fetch each other's crates; `c` belongs to another and must
not learn whose any bay is but its own. There is no radio, no key and no
private place: `c` stands in the middle of the hall and its laser sees every
mark at which a robot can stop.

`a` drives a tour of the seven bays. By a convention known to all three, its
bays are at positions i, i+1 and i+3 of the tour, counted round, for some i. A
tour therefore announces that a's hand is one of the seven lines of a Fano
plane. `b`'s three bays rule out six of them in every deal. `c`'s one bay
rules out three, and every other bay lies in two of the four that are left.
`b` answers by driving to the bay that is `c`'s, `c` takes its crate and
leaves, and `a` and `b` take each other's crates.

Six planes carry a given hand, and `c` may know how `a` picks one:

| formulation | a's tour | what `c` learns, over the 140 deals |
| --- | --- | --- |
| `direct` | its own three bays | everything |
| `shortest` | always the quickest tour that carries its hand | a bay that is not its own in 72 |
| `drawn` | drawn from a published rule under which each tour is as likely under each of its seven hands | no bay; its odds for each stay at 1/2 |

The drawn rule is the solution of a linear programme, the quickest of the rules
that keep `c`'s odds for every bay at 1/2 (`rule/drawn.json`). It needs the toss
of one coin. The odds of a pair of bays do change: that both are `a`'s goes from
1/5 to 0 or 1/4. Under this convention no rule without chance keeps the secret
in every deal, and the drawn rule adds 14.5 s to a mean tour of 137.6 s. Both
belong to the convention: `tools/published.py` recounts a partition of the 35
hands into six announcements that needs no chance and gives no bay away, though
`c`'s odds are then not even, and ten planes with every hand in two of them, the
precedent of the one coin (Swanson and Stinson, *Des. Codes Cryptogr.* 72(2),
2014, Examples 1.1 and 1.2). A table of tours would be needed to drive them.

The convention and its Fano plane are the known solution of the Russian cards
problem (van Ditmarsch, *Studia Logica* 75, 2003; Albert, Aldred, Atkinson, van
Ditmarsch and Handley, *Australas. J. Combin.* 33, 2005).

Page: <https://hanielulises.github.io/Epistemic-Robotics/open_secret.html>.

## Layout

- `tools/layout.py` is the hall; `tools/deals.py` the deals, the tours, the
  conventions, the rules and what an onlooker makes of a tour.
- `tools/plan.py` is `a`'s planner: a tour by the rule, a branch for each bay
  that may be `c`'s, and the order in which the crates are taken. The
  AletheiaPlanSolver plugin calls it and validates its policy.
- `tools/model.py` writes the EPDDL (`epddl-workspace/open-secret/`): 140
  worlds, the tours as public announcements, and a second domain in which `a`'s
  habit of driving the quickest tour is known.
- `tools/policy_check.py` replays every policy through plank's grounding and
  the repository's product update: every action applies, every leaf meets the
  goal, and after the reply, in every branch, every robot's cell is compared with
  a direct count of hands. `tools/check_views.py` checks what each laser sees
  from its robot's post and how near the robots pass.
- `tools/analyse.py` reads a batch; `tools/posterior_check.py` works out `c`'s
  odds a second time, from the 140 deals and the stops its laser registered,
  without the code the robots use.
- `scripts/watch_node.py`, one for each robot, reads a tour from its own
  robot's laser and computes the hands and the odds; `src/drive_node.cpp` drives;
  `src/crates_plugin.cpp` moves a crate onto the robot that takes it;
  `scripts/recorder.py` records and `scripts/mission.py` plans and executes.

One executor dispatches the policy, which is `a`'s. The bay `b` drives to in its
reply is the one its own node has read from the tour; the crates it takes later
are named in the policy, and the policy goes on by the bay that `b`'s drive node
reports, which `a`'s laser reads as well.

## Running it

```sh
bash tools/validate.sh                              # the rule, the floor, every policy, Aletheia on one hand
HANDS=all bash tools/validate.sh                    # Aletheia on the 35 hands, with and without the habit
python3 tools/deals.py                              # conventions, formulations, the rule and its bounds
python3 tools/deals.py --fixed one                  # the best rule of the convention without chance
python3 tools/published.py                          # two published solutions, counted over the 140 deals
python3 tools/plan.py --hand 1 3 6 --formulation drawn --draw 3 --show
bash tools/run_one.sh 136-5 drawn 3 RUN 1           # a's hand and c's bay, the rule, the draw, lane 1
bash tools/batch.sh BATCH 7
python3 tools/analyse.py BATCH                      # runs.csv and analysis.json
python3 tools/posterior_check.py BATCH              # c's odds, worked out a second time
```

Runs use ROS domain 60 + lane and Gazebo port 11460 + lane, and PlanSys2's
executor with `belief_revision_demo/patches/plansys2_executor-stale-requests.patch`,
built in a workspace of its own (`EXECUTOR_PATCH_WS`; that package's README has the
steps). plank and Aletheia are unmodified.
