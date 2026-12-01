# peg_transfer

> **Scope.** For task authors: people who run the `peg_transfer` task, change its configs or
> recipes, or copy it as the template of a bimanual task. It documents this package only. The
> framework concepts it relies on live on the pages linked inline. Source of truth:
> `peg_transfer/scene.py` (`Scene`, `draw_plan`), `peg_transfer/solve_task.py`,
> `peg_transfer/targets.py`, and `config/`.

GUIDE demonstration task: **bimanual peg transfer on the da Vinci Research Kit (dVRK)**. One
patient-side manipulator (PSM), the *giver*, lifts a triangular ring block off a peg of the lab
board, hands it to the other PSM, the *receiver*, which seats it on a target peg of its own
side. A third arm, the endoscope camera manipulator (ECM), only holds the camera. The scene is
the Open-H PegTransfer lab rig (board, 12 pegs, 3 red and 3 blue blocks, RealSense D435i on the
ECM). Each episode is recorded as a LeRobot dataset episode with a prompt per layer.

Sibling task with the same conventions: [cube_stack](../cube_stack/README.md). Framework
pages: [Writing and running a task](../../docs/block_bin/block_bin.md),
[init.yaml keys](../../docs/block_bin/init.md),
[GUIDE-EX](../../guide_ex/README.md),
[the execution model](../../docs/guide_ex/execution-model.md),
[the Replicator YAML front end](../../docs/design/replicator-front-end.md).

## Contents

1. [Robots](#robots)
2. [Quickstart](#quickstart)
3. [Files](#files)
4. [Configuration](#configuration)
5. [Solver](#solver)
6. [Recipe tree](#recipe-tree)
7. [Variants](#variants)
8. [Dataset](#dataset)
9. [Assets](#assets)
10. [Tests and tools](#tests-and-tools)
11. [Known gaps](#known-gaps)

## Robots

All three robots are in the scene USD (`robots.<name>.in_scene: true`), each anchored to the
world at its setup-joint pose, and all run under OSCBF (`oscbf: {mode: torque}`); there is no
MoveIt in this task (`launch/bringup.launch.py` passes `--controller oscbf` and starts no
`move_group`). Robot profiles are `guide_motion/guide_motion/robots/psm` and `.../ecm`.

| `init.yaml` key | Profile | Prim path | Joints in `default_joint_states` | Role |
|---|---|---|---|---|
| `psm1` | `psm` | `/PSM1/psm` | 6 arm + 2 jaws | giver or receiver; its pegs are 0-5, image right |
| `psm2` | `psm` | `/PSM2/psm` | 6 arm + 2 jaws | giver or receiver; its pegs are 6-11, image left |
| `ecm` | `ecm` | `/ECM/ecm` | 4 | holds the camera, no gripper; its joint targets are jittered per episode |

Which PSM gives is drawn per episode (`scene.draw_plan`): the recipes address the arms by role
(`${hand.giver}`, `${hand.receiver}`), never by name. PSM poses are in each arm's own base
frame, whose origin is its remote centre of motion (RCM); the bases are tilted toward the
board, so every pose target comes from `peg_transfer.targets`, not from the library's
base-z-up poses.

## Quickstart

The solver runs under the interpreter that has `lerobot` (default
`~/ros2_ws/src/guide/.pixi/envs/default/bin/python`, see [Known gaps](#known-gaps); override
with `ISAACSIM_PYTHON`). Build and source the workspace first (root
[README](../../README.md), "Build the workspace").

```bash
ros2 launch guide_core bringup.launch.py
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'peg_transfer'}"
ros2 launch peg_transfer bringup.launch.py
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/peg_transfer', zones: [], counts: [10]}"
```

- `counts` are *successful* episodes. A failed attempt is discarded and the next scene seed is
  drawn, up to 8 attempts per episode (`guide_ex.recipe.solve.MAX_ATTEMPTS`), then the run stops.
- The scene has no zone grid, so `zones` stays `[]` (free draws). Which peg pair an episode moves
  comes from the seed, see [Solver](#solver).
- `ros2 launch peg_transfer bringup.launch.py num_env:=N` starts one solver per scene
  (`Scene_0` .. `Scene_N-1`); register the task once per scene first (root README, "Several scenes").
- The launch file takes only `num_env`. To use a [variant](#variants), motion noise or a seed
  base, start the solver by hand (see [Solver](#solver)) instead of the launch file.

## Files

```
guide_tasks/peg_transfer/
  package.xml  setup.py  setup.cfg  LICENSE  resource/peg_transfer
  launch/bringup.launch.py        one solve_task node per scene
  peg_transfer/
    scene.py                      Scene, draw_plan: the episode's draws, success check
    solve_task.py                 solver hooks for guide_ex.recipe.solve.serve; console script solve_task
    targets.py                    pose maths and the nodes GraspPose, ExchangePose, HandoverPoses,
                                  ReceivePoses, PlacePoses, JointsFor, IsSeated, IsHeld
  config/
    init.yaml  randomize.yaml  reset.yaml  success.yaml
    recipes/                      GUIDE-EX recipes, root Episode.yaml
    variants/                     miss plans: flawless, light_fail, mixed, retry_mixed
  assets/                         scene USDs, sources and licences (see Assets)
  tools/                          export_scene.py, openh_scene.py, check_smoke.py, path_stats.py
  test/                           pytest suite and one hand-run Isaac check
```

`setup.py` installs `peg_transfer/`, `launch/`, `config/` and the top-level files of `assets/`
(the two scene USDs and the licence files) into the package share directory. `assets/dvrk*`
and `assets/surrol` are the export's sources and stay out of the install. The build is a copy
install: after an edit run `colcon build --packages-select peg_transfer`.

## Configuration

### `config/init.yaml`

Read by GUIDE at registration (scene, robots, cameras, recorder) and by `solve_task` through
`guide_ex.recipe.solve.init_yaml` (robot entries). The generic meaning of each key is in
[init.yaml keys](../../docs/block_bin/init.md); the table lists the keys this file sets and its values.

| Key | Type | Value here | Effect |
|---|---|---|---|
| `usd_path` | `package://` path | `package://peg_transfer/assets/peg_transfer_openh.usd` | the stage; the overlay over `peg_transfer.usd` |
| `publish_camera_topics` | bool | `false` | no ROS image topics during generation; the recorder captures GUIDE-side. `camera_topics:=true` on the GUIDE launch overrides |
| `camera_encoding` | `rgb` \| `rgb_h264` | `rgb_h264` | wire format of the rgb topics when published |
| `robots.<name>.profile` | string | `psm`, `psm`, `ecm` | `guide_motion` robot profile, resolved by `guide_core.scene.robot_profile.resolve` |
| `robots.<name>.in_scene` | bool | `true` | the arm already stands in the scene USD at `path`; `resolve` rejects it together with `mount` |
| `robots.<name>.path` | scene-relative prim path | `/PSM1/psm`, `/PSM2/psm`, `/ECM/ecm` | articulation root |
| `robots.<name>.oscbf` | map | `{mode: torque}` | `_attach_oscbf` merges it over the profile: `robot` (= profile), `mode`, `gains`, `rate`, `barriers`. Gains and barriers come from `robots/psm` and `robots/ecm` `description.json` |
| `robots.<name>.default_joint_states` | list of float | PSM: 6 arm joints then 2 jaws; ECM: 4 | each arm's home: where Reset puts it, where an episode starts, the OSCBF nullspace posture. PSM1 and PSM2 are mirrored, so one profile home cannot serve both |
| `cameras.d435i` | map | `path /ECM/ecm/ecm_tool_link/d435i_mount/d435i`, 640 x 480, `topic /d435i/color`, `rgb: true`, `depth: true` | the RealSense colour stream with depth from the same render product |
| `cameras.left` | map | `path /ECM/ecm/ecm_tool_link/stereo_left`, 720 x 480, `topic /cam_left`, `rgb: true` | the endoscope's left image; the right one is not rendered |
| `cameras.<name>.instance` | bool | not set (default `false`) | no instance-segmentation stream is recorded |
| `dataset.fps` | float, Hz | `30` | recorder sampling rate, the D435i's colour rate |
| `dataset.images` | list of `{feature: camera}` | `d435i: d435i`, `left: left` | recorded cameras and their feature names |
| `dataset.tracked_objects` | map label -> prim pattern | `red_0..2`, `blue_0..2` under `/PegTransfer/Blocks`, `psm1`, `psm2` | labels an instance mask would use (`resolve_semantics`); unused while no camera sets `instance: true` |
| `dataset.cartesian_robots` | list of robot names | `[psm1, psm2]` | each PSM records its own tool pose `psm<N>.x .. psm<N>.rz` in its own base frame (`guide_core.scene.extra_features.cartesian_robots`) |
| `dataset.observations` | list of `{feature: target}` | per robot: joints `.pos` (jaw last), `.vel`, then the pose; PSMs, then ECM `.pos` | the state vector, in this order. Joint targets name their robot because `psm1` and `psm2` share joint names (`test_config` pins it). Twist, wrench and `.eff` are left out: those extras record one robot |
| `dataset.action` | list of `{feature: target}` | per PSM: joint `.pos` targets, jaw `.pos`, pose `x..rz`; ECM `.pos` | the controller inputs as given: the absolute joint target the OSCBF host tracks, the jaw drive target, the per-frame tool pose delta (DART) |
| `limits` | 3 x 2 matrix | `[[-3,3],[-2.5,3.5],[-0.1,2.5]]` | scene extent in metres (6 x 6 m floor, centred at y 0.5); scenes tile along y by it |
| `origin` | `[x, y, z]` | `[0, 0, 0]` | shifts the stage inside the scene's slot |

`psm*.jaw` is `psm_tool_gripper2_joint`, the half opening angle in radians;
`main_insertion` is prismatic (m, m/s).

### `config/randomize.yaml`

Replicator YAML ([front end](../../docs/design/replicator-front-end.md)), run once per
Randomize call on the event `guide_randomize` (two triggers on the one event keep each chain
short). Paths are scene-relative; `/PegTransfer` and `/PegTransfer/Blocks` are identity, so
the numbers are scene-frame. Board top is at z 0.7958.

| Draw (`name`) | Prim | Distribution | Effect |
|---|---|---|---|
| `board_position` | `/PegTransfer/Board` | uniform, lower `[-0.01, 0.803, 0.789]`, upper `[0.01, 0.823, 0.789]` | authored `(0, 0.813)` +-1 cm in xy |
| `board_rotation` | `/PegTransfer/Board` | uniform Euler XYZ deg, `[0,0,98.4]` .. `[0,0,108.4]` | authored 103.4 deg +-5 about z |
| `handover_position` | `/PegTransfer/handover` | uniform, `[-0.015, 0.803, 0.84]` .. `[0.015, 0.823, 0.86]` | the handover marker, 4.4-6.4 cm over the board top |
| `handover_rotation` | `/PegTransfer/handover` | uniform deg, `[-30,0,0]` .. `[30,0,0]` | wrist roll at the handover, about x |
| (constant) | `/PegTransfer/Blocks/*` | `physics:velocity` and `physics:angularVelocity` set to 0 | nothing a previous episode set in motion carries over |
| `dome_intensity` | `/Lights/Dome` | uniform 560 .. 1040 | +-30 % around 800 |
| `key_intensity` | `/Lights/Key` | uniform 1750 .. 3250 | +-30 % around 2500 |
| `key_temperature` | `/Lights/Key` | uniform 4500 .. 7500 K; `enableColorTemperature` set true | key light tint |

The blocks are not placed here. `Scene.randomize` sets all six onto the giver's pegs after the
board has moved (it reads the pegs' new world poses), and sets the camera mount's error. Those
draws come from `scene.draw_plan` and are recorded:

| Plan key (`draw`) | Distribution | Effect |
|---|---|---|
| `pair` | from the scene seed (`seed // PAIR_STRIDE % 72`), else uniform over 72 | (source peg, target peg), see [Solver](#solver) |
| `layout` | uniform over the 720 permutations of the six block names | which block sits on each of the giver's six pegs; the moved block is the one on the source peg |
| `block_yaw` | uniform, 6 values in `[0, 120)` deg (`BLOCK_YAW`) | each block's yaw on its peg; the moved block's is replaced by its lean |
| `lean_wall`, `lean_side`, `lean_turn` | wall 0-2, side +-1, turn uniform +-12 deg (`LEAN_TURN`) | the moved block rests leaning `LEAN` = 2 mm off its peg toward the wall the giver grasps, so the inner jaw fits between peg and wall |
| `camera_mount` | uniform +-`MOUNT_JITTER` = (6, 6, 6) mm, (4, 4, 5) deg | the D435i mount's error about its calibrated pose, held for the episode |

The ECM's pose jitter is not here: an OSCBF arm holds its target, so a joint-state write would
be pulled back. It is a joint target in the recipes (`solve_task.ecm_hold`, `HoldCamera`).

### `config/reset.yaml`

Replicator YAML, run only by the `/Sim_*/Reset` service (event `guide_reset`). It puts the
board at `(0, 0.72, 0.789)` yaw 90 deg, the handover marker at `(0, 0.72, 0.839)`, the six
blocks `red, green, blue, yellow, orange, purple` on PSM1's pegs, and the jaws at +-12 deg
(`drive:angular:physics:targetPosition`, degrees). The arm joints are not set here: their OSCBF
hosts home them on Reset. See [Known gaps](#known-gaps): this file describes davinci_sim's
original board, not the Open-H overlay.

### `config/success.yaml`

Instruction dialect ([instruction files](../../docs/block_bin/instructions.md)): `get_world_poses`
and `is_prim_clashing` on `/PegTransfer/Blocks/*` against `/PSM*/psm/psm_tool_gripper*_link`.
`Scene.is_success_preprocess` rewrites it per episode into: the moved block's pose, the target
peg's pose, and one clash query per PSM jaw link against the block. `is_success_postprocess`
passes when the block is **seated** and **no jaw touches it**:

| Constant (`scene.py`) | Value | Meaning |
|---|---|---|
| `SEATED_XY` | 3.5 mm | block centre within this of the peg's axis |
| `SEATED_Z` | `BLOCK_HALF_H` + 3 mm = 10.5 mm | block centre at most this above the board top; a block caught on the peg top sits a peg height higher |

### `config/variants/*.yaml`

See [Variants](#variants).

## Solver

`peg_transfer/solve_task.py` is a hook module for `guide_ex.recipe.solve.serve`, which owns
the CLI, the episode loop, the `Demonstration` service, retries and provenance. The hooks:

| Hook / constant | Purpose |
|---|---|
| `slots(plan)` | where a planned miss lands: every `MissPose` target keyed on the moved block's name |
| `values(init, plan, miss, v, rng)` | what the recipes interpolate: `hand` (roles), `plan`, `prompts`, `tip_prim`, `psm.home` / `psm.home_pose` (jittered start), `jaw`, `camera.hold`, `offsets`, `miss` |
| `info(plan)` | provenance keys: giver, pair, block name, source and target peg, camera mount |
| `NOISE` | motion-noise defaults for `--motion-noise` (cube_stack's noise at 0.4 x length) |
| `SETTLE_S` | 2.0 s of sim time after Randomize, for the blocks to drop onto their pegs |
| `OPEN_RAD`, `WIDE_RAD`, `SQUEEZE_RAD` | jaw opening for a grasp (0.52 rad between jaws), for letting go (0.40), and the closing target past shut (0.1) |
| `ECM_JITTER` | +- per ECM joint about its home: yaw, pitch, insertion, tool roll |
| `PSM_START_JITTER` | +- per PSM arm joint about its home: the episode's start and the arm's return |

Run by hand, with a variant and perturbed motion (flags from `serve`):

```bash
~/ros2_ws/src/guide/.pixi/envs/default/bin/python -m peg_transfer.solve_task \
  --namespace /Sim_0/Scene_0 --recipe light_fail --motion-noise --seed-base 0
```

| Flag | Default | Effect |
|---|---|---|
| `--namespace` | `/Sim_0/Scene_0` | scene to drive |
| `--controller` | `oscbf` | the only accepted value |
| `--recipe NAME[,NAME...]` | `flawless` | variant(s) from `config/variants/`, taken in turn per episode; an unknown name stops at start |
| `--motion-noise [JSON]` | off | perturbed demonstrations: `NOISE`, or a JSON object of overrides. Without it no motion noise is applied |
| `--perturb-all` | off | every episode perturbed, not every other one (otherwise even-numbered episodes run clean) |
| `--seed-base N` | `0` | first scene seed; give parallel solvers disjoint bases |

**Peg pairs.** `PAIRS` lists every peg of PSM1's side (0-5, a hexagon) to every peg of PSM2's
side (6-11, a 2 x 3 grid) and back: 72 ordered pairs. Episode *e* of a run draws scene seed
`seed_base + e * 1000 + attempt`, which moves `PAIRS[(seed // 1000) % 72]`: consecutive
episodes walk every pair. Pegs have image-side names in the prompts (`PEG_NAMES`, `IMAGE_SIDE`;
PSM1's side is image right).

**Failure policy.** A flawless episode runs without recoveries, except the *Contact* closes
(a descent stalled a millimetre short closes where it stopped) and *ByJoints* fallbacks
(`guide_ex.recipe.solve.without_recoveries`); a failing step discards the episode and the
next seed is drawn. An episode that plans a miss keeps all its recoveries.

## Recipe tree

Recipes live in `config/recipes/` and are loaded by `guide_ex.recipe.solve` from
`Episode.yaml`. Every robot node names its arm by role. Layers are GUIDE-EX's
([layers and hierarchy rule](../../guide_ex/README.md)): the procedure is the whole job, the
one task moves the block, subtasks are its phases.

```mermaid
flowchart TD
    E["PegTransfer<br/>PROCEDURE"] --> T["Transfer<br/>TASK"]
    T --> R["Reach (SUBTASK)<br/>ParallelExecuter"]
    R --> GA["GiverApproach"]
    R --> RX["ReceiverToExchange"]
    T --> P["PickBlock"]
    T --> L["LiftOff"]
    T --> H["HandOver"]
    T --> F["Finish (SUBTASK)<br/>ParallelExecuter"]
    F --> GR["GiverReturns"]
    F --> PP["PlaceOnPeg"]
    T --> RS["ReturnToStart"]
```

`PegTransfer` also runs the setup before the first frame (`AnnounceFirst`, `HoldCamera`,
`GiverStartsHome`, `ReceiverStartsHome`, `StartEpisode`) and, after `Transfer`, `CheckSuccess`
and `StopEpisode`; the episode is saved only on success. The setup children carry
`when: ${oc.select:episode.fresh,true}` so a DAgger takeover (`guide_ex.recipe.solve.takeover`)
skips them. The two parallel blocks run one arm each; their prompts join with the image side of
the arm (`Right: ... Left: ...`).

Subtask prompts (`solve_task.SUBTASKS`) and recoveries:

| Subtask prompt | Recipe | Recovery (name, retries, resumes at) |
|---|---|---|
| `Reach for the block.` / `Move to the exchange point.` | `GiverApproach` / `ReceiverToExchange` | `MoveToGraspContact`: descent stalled on contact, close there (1) |
| `Pick up the block.` | `PickBlock`, closes and checks `IsHeld`, else `NotHolding` | `Regrasp` (2, `PickBlock`): reopen, rise, back over the block, descend; prompt `Open and grasp it again.` |
| `Lift it off the peg.` | `LiftOff` | none |
| `Hand it over.` | `HandOver`: level turn to the marker, receiver takes the block, giver lets go and backs off | `Rereceive` (2, `Receive`): prompt `Open and take it again.`; `ApproachReceiveByJoints`, `MoveToReceiveContact`, `TurnLevelContact`, `GiverBacksOffContact` (1 each) |
| `Place it on the peg.` | `PlaceOnPeg`: turn down over the peg, touch, `OnPeg` (`IsSeated`) else `NotSeated`, lower, release wide, retreat | `Replace` (2, `TouchPose`): prompt `Lift it and place it again.`; `TurnDownContact`, `LowerContact`, `SeatContact` (1 each) |
| `Return to start.` | `GiverReturns` / `ReturnToStart` | `ReceiverHomeByJoints` (1): the IK refused the pose from the flipped wrist branch, move home by joints |

The task prompt (the dataset's `task`) is drawn per episode, for example `Move the red block
from the bottom peg on the right to the top outer peg on the left.`; the procedure prompt is
`Transfer the block to the other side.` (`scene.PROCEDURE`).

Every leaf is a reusable GUIDE-EX node except the nodes of `peg_transfer/targets.py`
(`GraspPose`, `ExchangePose`, `HandoverPoses`, `ReceivePoses`, `PlacePoses`, `JointsFor`,
`IsSeated`, `IsHeld`), which register on import of `solve_task`. Variation lives in targets
only (ECM hold, handover marker, `MissPose`), never in `send_action` parameters.

## Variants

A variant (`config/variants/<name>.yaml`, chosen by `--recipe`) plans intentional misses for
retry demonstrations; `guide_ex.recipe.solve.planned_misses` reads it. Keys:

| Key | Type | Meaning |
|---|---|---|
| `miss` | map | fixed misses, as `MissPose`'s `miss`. `flawless.yaml` sets `{}` |
| `failures.counts` | list of int | possible numbers of planned misses per episode |
| `failures.weights` | list of float | probability of each count |
| `stages.<stage>.<target>` | `{axes, r}` | the stage's `MissPose` target, its offset's span in the target's own frame (`axes`: any of `x y z`) and length `r: [lo, hi]` m |

A planned miss hits a distinct (stage, slot) cell, once; tip frames: x is the jaws' closing
axis, y along the wall, z up the shaft.

| Variant | Misses per episode (weights) | Stages |
|---|---|---|
| `flawless` | none | none; runs without recoveries |
| `light_fail` | exactly 1 | one stage drawn at random, then its recovery |
| `mixed` | 0 / 1 / 2 (60 / 30 / 10 %) | distinct stages, each recovered |
| `retry_mixed` | 1 / 2 (60 / 40 %) | distinct stages, each recovered |

| Stage | `MissPose` target (recipe) | Offset | Result | Recovery |
|---|---|---|---|---|
| `grasp` | `grasp` (`GiverApproach`) | `y`, 18-22 mm | the jaws close past the wall's end, on air | `Regrasp` |
| `handover` | `receive` (`HandOver`) | `y`, 18-22 mm | the receiver closes on air | `Rereceive` |
| `place` | `place` (`PlaceOnPeg`) | `xy`, 4.5-5.5 mm | the hole is off the peg and the block lands on its top | `Replace` |

## Dataset

Written by GUIDE's recorder under the request's `path` as
`<path>/dataset_<sim>_<scene>_<timestamp>/` (LeRobot format, see the root
[README](../../README.md)); `solve.generate` appends one line per attempt (success or not, with
the arm goals) to `<path>.provenance.jsonl`.

| Content | Source |
|---|---|
| images `d435i` (640 x 480 rgb) and `d435i_depth` (uint16 mm), `left` (720 x 480 rgb) | `cameras`, `dataset.images`; depth is the camera's `depth: true` |
| observation state, in order: per PSM joints `.pos` (jaw last), `.vel`, pose `x y z rx ry rz`; then ECM `.pos` | `dataset.observations` |
| action: per PSM joint `.pos` targets, jaw, pose delta; then ECM `.pos` | `dataset.action` |
| `task`: the drawn block move | `scene.draw_plan` `tasks[0]` |
| `subtask` and `procedure` language rows | `SetPrompt` calls in the recipes (a recovery announces itself) |
| events (misses, recoveries, noisy moves) | `guide_ex.recipe.solve.recorded_events` |
| the episode's draws (pair, giver, block, layout, lean, camera mount) | the `Randomize` reply (`randomize_postprocess`), kept in the recorder's `meta/guide_episodes.jsonl` |

Reading the `procedure` style needs it registered first; the layout and reader snippet are in
cube_stack's [Dataset](../cube_stack/README.md#dataset) section.

## Assets

`config/init.yaml` loads `assets/peg_transfer_openh.usd`, an overlay on `assets/peg_transfer.usd`
(the exported davinci_sim scene: SUJ cart, ECM, PSM1, PSM2, board, blocks) that swaps in the lab
board, 12 pegs and 3 red + 3 blue blocks and adds the D435i. Both are generated; do not edit
by hand. Provenance and licences are in the asset READMEs:

- [assets/README.md](assets/README.md) and [assets/LICENSE-ASSETS.md](assets/LICENSE-ASSETS.md)
- [assets/dvrk/README.md](assets/dvrk/README.md): dVRK PSM / ECM robot USD
- [assets/dvrk_model/README.md](assets/dvrk_model/README.md): link meshes
- [assets/surrol/README.md](assets/surrol/README.md): SurRoL peg board and block

Regeneration: `tools/export_scene.py` (davinci_sim scene to `peg_transfer.usd`) and
`tools/openh_scene.py` (overlay), each documented in its docstring.

## Tests and tools

Run from the repository root with the workspace sourced (tests import the installed packages,
as in [INSTALLATION.md](../../INSTALLATION.md), "Check the install"):

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ~/ros2_ws/src/guide/.pixi/envs/default/bin/python -m pytest -q \
  guide_tasks/peg_transfer/test \
  --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'
```

| File | Checks |
|---|---|
| `test/test_scene.py` | the 72 pairs walk, plan determinism per seed, giver and receiver sides, success rule, Randomize puts blocks on the giver's pegs, peg sides vs the USD, camera-mount error |
| `test/test_targets.py` | grasp, lift, handover, place poses, IK joint margins, miss offsets, prompts, held / entered tests, jaw clearances, lean |
| `test/test_solve_task.py` | the real tree against a fake world: both directions, prompts, each planned miss and its recovery, Contact closes, variant miss counts, start jitter, ECM hold |
| `test/test_config.py` | `init.yaml` joint keys name their robot; paths exist in the USD; the three robots resolve with 6, 6, 4 joints |
| `test/test_assets.py` | the exported USD: four articulations anchored to the world, self-contained, blocks, pegs, PSM joint names |
| `test/test_path_stats.py` | `tools/path_stats.py` on a synthetic path |
| `test/isaac_peg_transfer_check.py` | not collected by pytest: a hand-run gate script against a running GUIDE |

`test_assets` and part of `test_config` need `pxr` and skip without it.

Tools (each documents its usage in its docstring): `check_smoke.py` gates a smoke recording
from its dataset and provenance; `path_stats.py` measures how far recorded tool tips stray and
blend per move; `export_scene.py` and `openh_scene.py` build the assets.

## Known gaps

Observed in this checkout; none is fixed here.

- **`reset.yaml` is stale against the Open-H overlay.** It positions `/PegTransfer/Blocks/red`,
  `green`, `blue`, `yellow`, `orange`, `purple`, which `tools/openh_scene.py` deactivates (the
  blocks are now `red_0..2`, `blue_0..2`), and the board at `(0, 0.72)` yaw 90 deg, not the
  Open-H pose `randomize.yaml` jitters around `(0, 0.813)` yaw 103.4 deg.
- **Launch default interpreter.** `launch/bringup.launch.py` defaults to
  `~/ros2_ws/.venv/bin/python`; the root README and `cube_stack`'s launch use the pixi
  environment (`.pixi/envs/default/bin/python`). Set `ISAACSIM_PYTHON` or fix the default.
- **Launch exposes no solver flags.** Only `num_env`; `--recipe`, `--motion-noise`,
  `--perturb-all` and `--seed-base` need a hand-started `solve_task`. Without them the launch
  runs `flawless` with no motion noise.
- **`assets/pegboardstl.zip` is not in the tree.** `assets/README.md` and `tools/openh_scene.py`
  need it, and `.gitignore` excludes `*.zip`, so `peg_transfer_openh.usd` cannot be regenerated
  from a fresh checkout. `tools/export_scene.py` reads `~/ros2_ws/src/davinci_sim`, outside this
  repository.
- **Instance segmentation is not recorded.** `dataset.tracked_objects` is set but no camera
  sets `instance: true`.
- **Docstring lag.** The `solve_task.py` module docstring lists the variants `flawless`,
  `light_fail`, `retry_mixed` and omits `mixed`.
- **`package.xml` omits `guide_motion`.** The package declares `guide_core`,
  `guide_ex`, `guide_msgs` and `irob_lerobot_ros` but not `guide_motion`, which `solve_task`
  and `targets` import.
- **Not in the doc map.** `docs/README.md` does not list this task.
