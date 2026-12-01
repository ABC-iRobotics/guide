# cube_stack

> **Scope** - *For task authors* who run, vary or extend the `cube_stack` demonstration task.
> It documents this package only: the scene, its four YAML files and `init.yaml`, the GUIDE-EX
> recipes, the variants and the dataset the task records. Source of truth:
> `cube_stack/scene.py` (`Scene`, `plan`), `cube_stack/solve_task.py` (`slots`, `values`,
> `context`), `cube_stack/oracle.py` (`SceneOracle`), `config/`, `launch/bringup.launch.py`.
> Concepts that other pages own are linked, not restated.

`cube_stack` is a GUIDE task for the Franka FR3: the four cubes of the `block_bin` scene are
built into one tower, in an order drawn per episode. Every episode that completes is recorded
as a LeRobot episode with a prompt per language layer. A task in GUIDE is a ROS 2 package (a
scene plus configuration) and a GUIDE-EX recipe solver; the framework side is described in the
[repository README](../../README.md).

| Layer | Prompt | Recorded as |
|---|---|---|
| procedure | `Stack the cubes.` | `style: procedure` row of `language_persistent` |
| task | `Put the red cube on the blue cube.` (3 per episode), then `Return home.` | each frame's LeRobot `task` |
| subtask | `Pick up the red cube.`, `Place it on the blue cube.`, recovery `Set it down.`, closing `Return home.` | `style: subtask` rows of `language_persistent` |

The prompts are built by `cube_stack.scene.plan`. The procedure is never a frame's task: after
the last placement a closing task takes over. See
[GUIDE-EX](../../guide_ex/README.md) for the layer model.

## Contents

- [Quickstart](#quickstart)
- [Package layout](#package-layout)
- [The scene](#the-scene)
- [Configuration files](#configuration-files)
- [Recipe tree](#recipe-tree)
- [Recovery routes](#recovery-routes)
- [Variants](#variants)
- [Solver hooks and command line](#solver-hooks-and-command-line)
- [DAgger and the oracle](#dagger-and-the-oracle)
- [Dataset](#dataset)
- [Tests](#tests)
- [Known gaps](#known-gaps)

## Quickstart

Install and build the workspace first ([repository README](../../README.md),
[INSTALLATION.md](../../INSTALLATION.md)), then in three steps:

```bash
ros2 launch guide_core bringup.launch.py                      # the simulator; wait for the viewport
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'cube_stack'}"
ros2 launch cube_stack bringup.launch.py                      # one solver per scene
```

Then request demonstrations from the scene's `generate_demonstration` service:

```bash
# 5 free draws
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/cube_stack', zones: [], counts: [5]}"

# 1 episode in each of zones 0, 6, 2, 8, 4 (a counts list shorter than zones repeats counts[0])
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/cube_stack', zones: [0, 6, 2, 8, 4], counts: [1]}"

# 5 episodes in every zone: zone -1 sweeps the grid (10 zones, 50 episodes)
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '~/dataset/cube_stack', zones: [-1], counts: [5]}"
```

`counts` are successful episodes: a failed attempt is discarded and drawn again
(`guide_ex.recipe.solve.generate`). Zone semantics are in
[zoned-randomization](../../docs/design/zoned-randomization.md); the request format is
`guide_msgs/srv/Demonstration.srv`.

`bringup.launch.py` arguments:

| Argument | Default | Effect |
|---|---|---|
| `num_env` | `1` | number of scenes; one `solve_task` node per scene |
| `first_scene` | `0` | id of the first scene (`Scene_<first_scene>` ...) |
| `sim_id` | `0` | simulator id: the `/Sim_<id>` namespace the solvers talk to |

The launch file reads `robots.franka.controller` from the installed `config/init.yaml`
(`oscbf` as shipped), starts each solver as `ros2 run cube_stack solve_task --namespace
/Sim_<id>/Scene_<i> --controller <controller>` under the interpreter in `ISAACSIM_PYTHON`, and
sets `CYCLONEDDS_URI` to guide_core's localhost config when it is unset. After a change to
`config/` the package must be rebuilt (`setup.py` copies `config/**`, `launch/**` and the
package's Python files into the share directory, where the scene is registered from).

## Package layout

```text
guide_tasks/cube_stack/
|-- package.xml, setup.py        ament_python; entry point solve_task = cube_stack.solve_task:main
|-- launch/bringup.launch.py     the solver per scene
|-- cube_stack/
|   |-- scene.py                 Scene (SceneOrchestrator subclass), plan(): the prompts
|   |-- solve_task.py            hooks for guide_ex.recipe.solve.serve
|   `-- oracle.py                SceneOracle: names the task and subtask a scene is at
|-- config/
|   |-- init.yaml                scene, robot, cameras, dataset features
|   |-- randomize.yaml           per-episode Replicator randomization
|   |-- reset.yaml               Reset service
|   |-- success.yaml             success query
|   |-- recipes/                 GUIDE-EX recipes of the episode tree (9 files)
|   `-- variants/                flawless, light_fail, hard_fail, retry, retry_mixed
`-- test/                        test_scene.py, test_solve_task.py, ament linters
```

Dependencies (`package.xml`): `block_bin` (the USD), `guide_core`, `guide_ex`, `guide_msgs`,
`irob_lerobot_ros`; exec: `franka_fr3_moveit_config`, `python3-yaml`.

## The scene

| Property | Value | Defined in |
|---|---|---|
| USD | block_bin's, `package://block_bin/assets/block_bin.usd` | `init.yaml` `usd_path` |
| Cubes | `red`, `yellow`, `green`, `blue`, edge 5.15 cm | `scene.Scene.colors`, `scene.CUBE` |
| Cube region | scene x in [0.10, 0.30], y in [-0.25, 0.25] (40-60 cm in front of the base, which stands at x = -0.3), any yaw | `randomize.yaml` `place_cubes` |
| Order | seeded draw over all 24 permutations of the colours, bottom cube first | `Scene.randomize_preprocess` |
| Spacing | a layout with two cubes closer than 12 cm is redrawn (up to 200 draws) | `Scene.randomize`, `MIN_SEPARATION`, `MAX_LAYOUT_DRAWS` |
| Zones | 0.1 m cells over the region, 5 x 2 = 10 zones; the zone target is the bottom cube (`Scene.zone_target`), so the tower grows in that cell | `randomize.yaml` `with_episode` (`guide.zone`) |
| Bins | not part of the task: parked 3 m behind the base camera on the floor and hidden each episode | `randomize.yaml` `park_bins`, `reset.yaml` |
| Success | one tower in the drawn order | `Scene.is_success_postprocess`, `success.yaml` |

The cube region is written in the frame of `/blocks`, which `block_bin.usd` turns -90 degrees
about z (local x = -scene y, local y = scene x). The bins stay in `dataset.tracked_objects`, so
a bin colour in an instance mask would show one in view. Arrangements are refused
(`Scene.randomize` raises `ValueError` for `arrangement`). Seeded draws are reproducible: a
fixed seed walks `seed + k * SEED_STRIDE` through its redraws. The per-episode plan (order and
prompts) is returned as JSON by `Scene.randomize_postprocess`.

Task assumptions encoded in the code:

1. All cubes form one tower, in any of the 24 orders; the tower is built where the bottom cube
   spawned.
2. A cube is *on* another when it sits one cube edge above it (`CUBE`) within a tolerance. The
   scene's success check uses `scene.STACKED` = (0.02, 0.02, 0.01) m per axis; the tree's
   `TowerHeight` uses `${tower.stacked}` (the variant's, else `STACKED`). Both call
   `guide_ex.utility.pose.is_at_offset`.
3. Cubes have 4-fold symmetry about z, so a grasp never turns the wrist more than 45 degrees
   (`TopDownPose`, `heading_axis: auto`).
4. The open gripper needs about 9 cm around a cube, hence the 12 cm spawn spacing
   (`scene.MIN_SEPARATION` comment).
5. The region is chosen so a straight top-down reach works everywhere; closer to the base the
   forearm folds into the shoulder (`randomize.yaml` header).

## Configuration files

All files live in `config/`. The framework side of `init.yaml` and the three instruction files
is documented in [init.yaml](../../docs/block_bin/init.md) and
[instruction files](../../docs/block_bin/instructions.md); the Replicator format in
[replicator-front-end](../../docs/design/replicator-front-end.md). The tables below list every
key this task sets, with the default applied when the key is omitted.

### init.yaml

Read once at registration by `SceneOrchestrator` (guide_core), `guide_core.core.commands`
(`_cmd_register_scene`, `_attach_oscbf`) and `bringup.launch.py` (`robots.franka.controller`).
`solve_task.values` and `guide_ex.recipe.solve` also read `robots` and `dataset.fps`.

| Key | Type | Value here | Default if omitted | Effect |
|---|---|---|---|---|
| `usd_path` | path | `package://block_bin/assets/block_bin.usd` | required | stage; `package://<pkg>/<rel>` resolves in that package's share dir (`SceneOrchestrator._get_usd_params`) |
| `publish_camera_topics` | bool | `false` | `false` | ROS 2 camera topics; off for generation (the recorder captures GUIDE-side); `camera_topics:=true` on the guide_core launch forces them on |
| `camera_encoding` | `rgb` / `rgb_h264` | `rgb_h264` | `rgb` | wire format of the rgb topics, when published |
| `robots.franka.path` | prim path | `/fr3` | required | articulation root |
| `robots.franka.end_effector_name` | prim name | `fr3_hand_tcp` | none | prim of the recorded end-effector pose |
| `robots.franka.base_name` | prim name | `fr3_link0` | none | the pose is recorded relative to this prim |
| `robots.franka.default_joint_states` | 9 floats | home joints + fingers 0 | required | start posture, OSCBF nullspace rest (`q_rest`) and the home tool pose (`solve_task.values`) |
| `robots.franka.controller` | `oscbf` / `moveit` | `oscbf` | `moveit` in guide_core, `oscbf` in `bringup.launch.py` | motion layer; `oscbf` runs in Isaac's physics step and starts no `move_group` |
| `robots.franka.oscbf.robot` | string | `fr3` | `fr3` | guide_motion robot description |
| `robots.franka.oscbf.mode` | `torque` / `velocity` | `torque` | `torque` | controller mode |
| `robots.franka.oscbf.gains` | map | `{}` | none | overrides of `guide_motion.control.GAINS[mode]` |
| `robots.franka.oscbf.barriers` | map | `{}` | none | overrides of `guide_motion.control.BARRIERS` |
| `robots.franka.oscbf.rate` | Hz | unset | 60 (`oscbf_host.RATE`) | controller rate; also `obstacles`, `obstacle_update_hz` (unused here) |
| `cameras.<name>.path` | prim path | `/top`, `/base`, `/fr3/rsd455/RSD455/Camera_OmniVision_OV9782_Color` | required | camera prim |
| `cameras.<name>.width`, `.height` | int | 640, 480 | required | resolution |
| `cameras.<name>.topic` | topic | `/cam_top`, `/cam_base`, `/cam_wrist` | required | topic name (when published) |
| `cameras.<name>.rgb` | bool | `true` | `true` | colour stream |
| `cameras.<name>.depth` | bool | `true` | `false` | depth stream, `uint16` mm, recorded only |
| `cameras.<name>.instance` | bool | `true` | `false` | instance segmentation of `dataset.tracked_objects`, recorded only |
| `dataset.tracked_objects` | map label -> prim pattern | 4 cubes, `bin_0`, `bin_1`, `robot` | `{}` | prims painted in the instance stream; one tab10 colour per label in this order (blue, orange, green, red, purple, brown, pink), everything else black; legend in `meta/guide_info.json` |
| `dataset.fps` | Hz | `10` | `10` (`DEFAULT_FPS`) | recorder rate, camera-topic gating and the dataset's `fps` |
| `dataset.images` | list of `{feature: camera}` | `top`, `base`, `wrist` | `[]` | which cameras are recorded, under which feature key |
| `dataset.cartesian_velocity_robot` | robot name | `franka` | first robot with an end effector | legacy form of `dataset.cartesian_robots` (`extra_features.cartesian_robots`) |
| `dataset.observations` | list of `{feature: target}` | 7 joint positions, `gripper.pos`, `x y z rx ry rz` | `[]` | `observation.state` keys |
| `dataset.action` | list of `{feature: target}` | `joint_command.*` positions, `gripper.pos`, `x y z rx ry rz` | `[]` | `action` keys |
| `limits` | 3 x 2 floats | `[-5, 5]` per axis | required | scene extent; scenes tile along y by it |
| `origin` | `[x, y, z]` | `[0, 0, -1]` | `[0, 0, 0]` | stage offset inside the scene slot |

The pose keys `x y z rx ry rz` are recorded whenever an end effector resolves, whether or not
they are listed (`record_step`, `extra_features.POSE`): in the state the absolute pose in the
base frame, in the action the per-frame delta.

### randomize.yaml

Replicator YAML, run once per Randomize call on the `guide_randomize` event. Paths are
scene-relative.

| Key | Type | Value | Effect |
|---|---|---|---|
| `place_cubes` | `randomizer.register` | `get.prims` `/blocks/[^/]+$` (the cube Xforms) | places the cubes |
| `place_cubes ... position` | `distribution.uniform` named `cubes_position` | lower `[-0.25, 0.10, 0.042]`, upper `[0.25, 0.30, 0.042]` (`/blocks` frame, `write_to_usd`) | cube positions; z is 1 mm over the resting height |
| `place_cubes ... rotation` | `distribution.uniform` named `cubes_rotation` | Euler XYZ degrees, z in [-180, 180] | any yaw |
| `place_cubes ... still`, `spinless` | `modify.attribute` | `physics:velocity`, `physics:angularVelocity` = 0 | a rejected layout leaves nothing in motion |
| `park_bins` | `randomizer.register` | `bin_0` at `[3.0, -0.5, -0.68]`, `bin_1` at `[3.0, 0.5, -0.68]`, `modify.visibility` false | parks and hides the bins |
| `episode` | `trigger.on_custom_event` | `event_name: guide_randomize` | trigger |
| `with_episode` | `with.episode` | `randomizer.place_cubes`, `randomizer.park_bins`, then `guide.zone` | order matters: the zone redraw follows the cubes |
| `guide.zone.distribution` | node name | `cubes_position` | region of the zone grid |
| `guide.zone.path_pattern` | pattern | `/blocks/[^/]+$` | narrowed to `Scene.zone_target()` per episode |
| `guide.zone.resolution` | m | `0.1` | cell size |

### reset.yaml

Runs only on the `/Sim_*/Reset` service, as three triggers on `guide_reset` (registration time
grows with the `with` blocks under one trigger).

| Block | Effect |
|---|---|
| `home_objects` | cubes in a row at `/blocks`-frame y = 0.2: red x 0.225, yellow 0.075, green -0.075, blue -0.225 (z 0.042); bins parked and hidden as in `randomize.yaml` |
| `home_arm` | joint drive targets of `fr3_joint1..7` in degrees: 0, -45, 0, -135, 0, 90, 45 |
| `home_fingers` | finger drive targets of `fr3_finger_joint1/2` = 0 m |
| `on_reset_objects`, `on_reset_arm`, `on_reset_fingers`, `with_reset_*` | the three triggers and their `with` blocks |

### success.yaml

| Key | Value | Effect |
|---|---|---|
| `instructions[0].cmd` | `get_world_poses` | query template |
| `instructions[0].kwargs.prim_path` | `/blocks/*` | replaced per cube by `Scene.is_success_preprocess`, bottom cube first, in the drawn order |

`Scene.is_success_postprocess` is true when every cube rests one edge above the one below.

## Recipe tree

The tree is YAML in `config/recipes/`, loaded by `solve_task` (through `guide_ex.recipe`) on
guide_ex's library; the leaves are reusable GUIDE-EX nodes with nothing specific to cubes. The
execution model is in [execution-model](../../docs/guide_ex/execution-model.md) and the node
catalogue in [CATALOGUE.md](../../guide_ex/guide_ex/CATALOGUE.md); the layer and hierarchy
rules in [guide_ex/README.md](../../guide_ex/README.md), which also lists the full tree.

```mermaid
flowchart TD
    E["StackingDemonstration<br/>PROCEDURE, condition: not done"]
    U["Unclutch SUBTASK"]
    S["StartEpisode"]
    B["BuildTower<br/>PROCEDURE, loop until done"]
    A["AlreadyStacked<br/>NodeException"]
    N["NextCube<br/>TASK, condition: done"]
    F["Finish TASK<br/>Return home."]
    P["PutOn TASK<br/>Put X on Y."]
    K["Pick SUBTASK"]
    L["PlaceOn SUBTASK"]
    R["Regrasp<br/>recovery of Pick"]
    D["RepickDropped<br/>recovery of PlaceOn"]
    E --> U & S & B
    E -.-> A
    B --> N
    N --> F & P
    P --> K & L
    K -.-> R
    L -.-> D
```

Dotted arrows are the `false_branch` and the recover lists. `Episode.yaml` also runs
`LocateScene` (the scene frame), `AnnounceFirst` (first task and subtask, before the first
frame), `MeasureTower` and `TowerHeight` between `Unclutch` and `BuildTower`.

| Recipe file | Node (level) | Role |
|---|---|---|
| `Episode.yaml` | `StackingDemonstration` (PROCEDURE) | setup, recording start, then `BuildTower`, or `AlreadyStacked` (fails) if the tower already stands |
| `StackUnclutch.yaml` | `Unclutch` (SUBTASK) | home joints, then a pose about 10 cm lower, offset and turned per episode (`${unclutch.*}`), hand opened |
| `BuildTower.yaml` | `BuildTower` (PROCEDURE), `NextCube` (TASK) | the loop: each pass measures the tower, `NoDrop` fails the episode if the count of standing cubes ever falls, then `Finish` or `StackPutOn`; `max_loops: ${tower.max_loops}` |
| `MeasureTower.yaml` | `GetPrimPoses` | poses of the cubes in `order` -> `tower_poses` |
| `TowerHeight.yaml` | `ChainLength` | `built` (cubes standing on each other from the bottom) and `done`, tolerance `${tower.stacked}` |
| `StackPutOn.yaml` | `PutOn` (TASK) | selects the cube, support and prompts (`GetItem`), locates the cube (`TopDownPose`), tilts the grasp, runs `StackPick` and the library `PlaceOn`, with the recover lists below; overrides `PlaceOn.MeasureSupport` for free-yaw placing |
| `StackPick.yaml` | `Pick` (SUBTASK) | open hand, face the narrow side toward the tower, 27.5 cm over the cube, 6 cm hover, slow descent to 1 cm, close to 0.01 m per finger, lift, fail `NotHolding` unless the fingers touch the cube |
| `Finish.yaml` | `Finish` (TASK) | `Return home.` prompt, `GoHome` (pose move to the tool pose at the home joints, via the home joints if refused), 2 s settle, `CheckSuccess`, `StopEpisode` |
| `SceneOracle.yaml` | `SceneOracle` (SUBTASK) | measurement tree for `cube_stack.oracle`; not part of the episode |

Library nodes used: `TopDownPose`, `PlaceOn` (`CarryToSupport`, `Release`),
`RetryViaHome`, `MoveHome`, `SetPrompt`, `MissPose`, `FaceNarrowSide`, `StartEpisode`,
`StopEpisode` (all under `guide_ex/guide_ex/`).

Values the recipes interpolate (`solve_task.values`, plus `guide_ex.recipe.solve.recipe_values`):

| Key | Meaning |
|---|---|
| `robot.gripper_joint`, `robot.home` | from the FR3 profile and `default_joint_states` |
| `robot.home_pose` | tool pose at the home joints, base frame (`solve.home_pose`) |
| `episode.camera_hold`, `episode.hold_seconds` | from `dataset.camera_transition` (not set here: `false`, `0.0`) |
| `plan.*` | the Randomize reply: `task`, `order`, `tasks`, `subtasks.{pick,place,set_down,finish}` |
| `tower.max_loops` | `len(order) + REBUILDS + undone` placements: passes for one cube per layer, 3 spare (`REBUILDS`), one more per placement a `place` miss may undo |
| `tower.stacked` | the variant's `tower.stacked`, else `scene.STACKED` |
| `cube.edge` | `scene.CUBE` |
| `miss`, `miss.seed` | the episode's `MissPose` targets and seed (see [Variants](#variants)) |
| `grasp.tilt` | grasp tilt in radians about the fingers' free axis, uniform in +-`grasp.tilt_deg` |
| `place.free_yaw` | always `true`: a cube is set down at any yaw, keeping the hand's own turn |
| `unclutch.offset`, `unclutch.yaw` | per-episode draw: +-3 cm x, +-3 cm y, +-1 cm z (then 10 cm down) and +-10 degrees yaw (`UNCLUTCH`) |
| `episode.fresh`, `.record`, `.announce_pick`, `.from_hand`, `.hand_pose` | optional, read with `oc.select`; defaults `true`, `true`, `true`, `false`, `null`; set by DAgger takeover |

Motion rules (from guide_ex, enforced by `test_the_motion_rules_hold_on_every_route`):
free-space moves are perturbed and blend into the next one (`precise_end: false`); grasp and
place hovers and every contact move end precise; only the descent to the pre-place is aimed.
All poses are in the robot's base frame, `fr3_link0` (`solve_task.context` `scene_path`).

## Recovery routes

| # | Failure | Detected by | Route |
|---|---|---|---|
| 1 | Grasp misses or slips | `Pick` condition `holding` (`IsPrimClashing` between fingers and cube after the lift) | `Regrasp` (SUBTASK, 2 retries): open, wait 1 s, measure the cube again, turn the grasp 90 degrees, retry `Pick` |
| 2 | An arm move is refused or fails | the move fails | `RetryViaHome`: detour through the home joints and retry the move (per move) |
| 3 | The cube leaves the fingers on the way, or the place cannot be reached | `CarryToSupport` condition (`DroppedInTransit`), or the move detours run out | `RepickDropped` (SUBTASK `Set it down.`, 2 retries): back over the cube, set it down where it was picked, open, lift, measure, retry `Pick` |
| 4 | A placement does not hold (cube slid off, askew) | the next loop pass measures the whole tower (`ChainLength`) | the loop itself: the next pass stacks the next cube onto the highest one still in place |
| 5 | A cube is knocked off the tower, or retries run out | `NoDrop` (`TowerIntact`) fails, or the tree fails | episode fails and is discarded; generation draws a new layout, up to `MAX_ATTEMPTS` = 8 per episode, then the run stops |

An episode that plans no miss runs with its recoveries stripped except the `Contact` closes
(`guide_ex.recipe.solve.without_recoveries`), so recoveries are exercised by the variants
below. Every scenario-mode run strips them too.

## Variants

A variant is a file in `config/variants/`, chosen with `--recipe NAME[,NAME...]` (default
`flawless`); several names are taken in turn, one per episode. Two forms exist.

| Key | Type | Form | Effect |
|---|---|---|---|
| `miss` | map target -> `{p, axes, r}` | fixed | each target (`pre_grasp`, `grasp`, `pre_place`, `place`) is moved with chance `p` (default 1) by a length uniform in `r` = `[lo, hi]` m, direction uniform in the span of `axes` (`x` the fingers' free axis, `y` their closing axis, `z` down); once per goal (`guide_ex` `MissPose`) |
| `failures.counts`, `failures.weights` | lists | planned | number of failures per episode and their probabilities |
| `stages` | map name -> `{target: {axes, r}}` | planned | the cells a failure may take; the solver draws distinct `(stage, placement)` cells per episode (`guide_ex.recipe.solve.planned_misses`, placements from `solve_task.slots`); stages that move one target exclude each other at a placement |
| `tower.stacked` | `[x, y, z]` m | both | tower tolerance for `TowerHeight`; default `scene.STACKED` |
| `grasp.tilt_deg` | float | both | tilt every grasp, uniform in +-this; default 0 (commented in `flawless.yaml`) |

| Variant | Form | What it records |
|---|---|---|
| `flawless` | fixed, `miss: {}` | no planned miss |
| `light_fail` | fixed | pre-grasp and pre-place may end off the goal (the descent corrects them); the release lands 1.2-1.8 cm off, the cube stands askew, tolerance tightened to 8 mm, the loop places it again |
| `hard_fail` | fixed | grasp closes on air 4.5-6 cm beside the cube (`Regrasp`); release 3-4 cm off, the cube falls, the loop picks it up again |
| `retry` | planned | every episode fails 1-3 times (40/35/25 %) at distinct cells: `pick_aim`, `air_grasp`, `place_aim`, `askew`, `fall` |
| `retry_mixed` | planned | as `retry` without the aim stages; 40 % of episodes do not fail (counts 0-3, weights 0.40/0.30/0.20/0.10) |

Variation lives in recipe targets only (the unclutch offset, the grasp tilt, `MissPose`); the
robot executes perfect trajectories.

## Solver hooks and command line

`cube_stack.solve_task` is a module of hooks served by `guide_ex.recipe.solve.serve`:

| Symbol | Contract |
|---|---|
| `slots(plan)` | where a planned miss may land: placement `i` puts `order[i]` on `order[i-1]`; `pre_grasp` and `grasp` are keyed on the cube picked, the rest on its support |
| `values(init, plan, miss, v, rng)` | the recipes' values (table above); `rng` `None` draws nothing |
| `context(plan)` | context keys: `scene_path` `/fr3/fr3_link0`, `robot_prim` `/fr3/fr3_rightfinger`, `rest_pose`, `order`, `tasks`, `picks`, `places`, `set_downs`, `finish` |
| `SETTLE_S` | 5.0 s of sim time after Randomize, for the cubes to settle and the bins to drop |
| `main` | `serve(sys.modules[__name__])` |

| Flag | Default | Effect |
|---|---|---|
| `--namespace` | `/Sim_0/Scene_0` | scene to serve; the service is `<namespace>/generate_demonstration` |
| `--controller` | `oscbf` | only `oscbf` is accepted by `serve` |
| `--recipe NAME[,NAME...]` | `flawless` | variants, in turn |
| `--motion-noise [JSON]` | off | perturbed demonstrations; `NoiseParams` defaults (the task defines no `NOISE`), or JSON overrides |
| `--seed-base N` | `0` | first scene seed; parallel solvers need disjoint bases |
| `--perturb-all` | off | perturb every episode; otherwise every other episode (the first, third ...) runs unperturbed, its misses kept |

Every attempt, saved or not, is appended to `<path>.provenance.jsonl` (seed, recipe, misses,
master seed, failed node, the arm goals). The request's `scenarios`, `layouts` and
`trajectories` select scenario mode (`generate_scenarios`); see `Demonstration.srv`.

## DAgger and the oracle

The Episode recipes support taking over a policy's rollout mid-task:
`guide_ex.recipe.solve.takeover` builds the same tree with `episode.fresh: false`, so
`Unclutch` and `AnnounceFirst` are skipped (`when: ${oc.select:episode.fresh,true}`),
`StartEpisode`/`StopEpisode` are skipped when `episode.record` is false (the caller records the
rollout), and `StackPutOn.yaml` adds `AnnounceTakenTask`, `HeldGrasp` and `HeldOverCube` for a
hand-over with the cube already held (`episode.from_hand`). `Pick` opens the hand first, so an
entry with closed fingers does not land on the cube. The recorded dataset then carries a
per-frame `intervention` flag.

`cube_stack.oracle.SceneOracle` measures the scene with `config/recipes/SceneOracle.yaml` and
returns `{"task", "subtask"}`: the placement `order[k]` onto `order[k-1]` while `k` cubes stand,
the `place` subtask once the cube is held and lifted by more than half a cube edge, else
`pick`; `Return home.` for both once the tower stands. It is the `oracle` source of
`block_bin_eval`'s `eval_policy` (a package outside this repository) and never moves the arm.
`make_oracle(robot, sim_namespace, scene_id, plan)` is the hook.

## Dataset

Episodes are written in LeRobot v3 format under the request's `path` (each run in its own
`dataset_<sim>_<scene>_<timestamp>/` directory), at `dataset.fps` = 10.

| Feature | Content |
|---|---|
| `top`, `base`, `wrist` | RGB video, 640 x 480 |
| `top_depth`, `base_depth`, `wrist_depth` | depth, `(H, W, 1)` `uint16` millimetres |
| `top_instance`, `base_instance`, `wrist_instance` | instance segmentation, one fixed colour per tracked object |
| `observation.state` | `joint1..7.pos`, `gripper.pos`, then `x y z rx ry rz` (absolute pose in the base frame, rotation vector) |
| `action` | `joint1..7.pos`, `gripper.pos` (applied commands), then `x y z rx ry rz` (per-frame pose delta) |
| `task` | the GUIDE-EX task under way |
| `language_persistent` | `subtask` and `procedure` rows, each active from its frame until the next |
| `intervention` | bool per frame, present only on DAgger datasets |
| `meta/guide_info.json` | run constants and the instance legend (label -> colour) |
| `meta/guide_episodes.jsonl` | per episode: zone, seed, drawn values (the `order`), events |

Camera features are keyed by the `dataset.images` key; the `_depth` and `_instance` suffixes
come from `SceneOrchestrator.DEPTH_SUFFIX` and `INSTANCE_SUFFIX` (`resolve_cameras`).
The `procedure` style is GUIDE's own: register it before reading,
`lerobot.datasets.language.PERSISTENT_STYLES.add("procedure")` (`scene_recorder` does this when
writing). Read a row with
`lerobot.datasets.language_render.active_at(t, persistent=row, style="subtask")`.

## Tests

`test/` runs without Isaac: `test_solve_task.py` executes the real tree against a fake world.
Run it with the workspace sourced (it imports `guide_core`, `guide_ex` and `guide_motion`):

```bash
colcon test --packages-select cube_stack
```

| File | Covers |
|---|---|
| `test_scene.py` | `plan` prompts per layer, `separated`, redraw of cramped layouts and the seed sequence, zone target, success as one tower in order, arrangements refused |
| `test_solve_task.py` | tower build with per-layer announcements, GUIDE-EX layers, recovery routes 1-5, recoveries stripped, oracle names, base-frame use, every shipped variant, planned-miss cells, drawn unclutch/tilt values, motion rules on every route, DAgger takeover and hand-back |
| `test_flake8.py`, `test_pep257.py` | ament linters |
| `test_copyright.py` | marked `skip`: no copyright headers |

## Known gaps

- **Controller switch is half-wired.** `launch/bringup.launch.py` starts MoveIt and passes
  `--controller moveit` when `init.yaml` says `moveit`, but `guide_ex.recipe.solve.serve`
  accepts only `--controller oscbf` (`choices=["oscbf"]`), so that branch cannot start a
  solver. Without `controller` in `init.yaml` the launch assumes `oscbf` while guide_core
  (`create_robot_graphs`) assumes `moveit`.
- **Interpreter defaults disagree.** The solver's `ISAACSIM_PYTHON` default in
  `bringup.launch.py` is `~/ros2_ws/.venv/bin/python`, while `guide_core`'s launch and the
  repository README use the pixi environment. Set `ISAACSIM_PYTHON` or the solver may start
  in the wrong environment.
- **Spacing can be violated silently.** After `MAX_LAYOUT_DRAWS` = 200 layouts without 12 cm
  between cubes, `Scene.randomize` logs a warning and keeps the last layout; injected values
  are never checked.
- **Two tower tolerances.** A variant's `tower.stacked` (8 mm x 8 mm x 10 mm in `light_fail`,
  `retry`, `retry_mixed`) tightens only the tree's `TowerHeight`; `Scene.is_success_postprocess`
  always uses `scene.STACKED` (2 cm x 2 cm x 1 cm), so an episode with a cube askew by 8-20 mm
  passes the scene's success check.
- **Inert listings in `init.yaml`.** The `x: x ... rz: rz` entries of `dataset.observations`
  and `dataset.action` change nothing (the pose keys are always recorded), and
  `dataset.cartesian_velocity_robot` is the legacy spelling of `dataset.cartesian_robots`.
- **Stale framework pages.** [init.yaml](../../docs/block_bin/init.md) documents
  `dataset.semantics` but not `dataset.tracked_objects`, the camera `instance` stream,
  `package://` paths or `robots.*.controller`/`oscbf`, all used here;
  [execution-model](../../docs/guide_ex/execution-model.md) states that no shipped task uses
  `overrides`, while `StackPutOn.yaml` does.
