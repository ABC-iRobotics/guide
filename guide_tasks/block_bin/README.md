# block_bin

> **Scope** - *For task users and authors.* What the `block_bin` task package contains, what
> every config key holds, how to run it and how to generate demonstrations. The key-by-key
> reference of the shared formats is in [`docs/block_bin/init.md`](../../docs/block_bin/init.md)
> and [`docs/block_bin/instructions.md`](../../docs/block_bin/instructions.md); how to write a
> task of one's own is in [`docs/block_bin/block_bin.md`](../../docs/block_bin/block_bin.md).

GUIDE demonstration task: **put a block in a bin**. Each episode draws one of four blocks (red,
yellow, green, blue) and a side (left, right); the task is `Put the <colour> block in the <side>
bin.` (`block_bin.scene.Scene.randomize_preprocess`). A Franka FR3 picks the block up and drops
it into that bin, moved by the OSCBF controller.

## Files

| Path | Contents |
|---|---|
| `block_bin/scene.py` | `Scene(SceneOrchestrator)`: draws the colour and the side; `randomize_postprocess` answers Randomize with the target block, the goal bin (`/bin_0` left, `/bin_1` right) and the task; `zone_target` makes the drawn block the zone target; `is_success_preprocess` narrows the success check to that block in that bin (tolerance 0.05). |
| `block_bin/solve_task.py` | Hooks for the shared solver `guide_ex.recipe.solve` (it runs the episodes, the CLI and `generate_demonstration`): `slots` (where a planned miss lands), `values` (the recipe values: gripper joint, home, the camera transition's hold, the misses) and `context` (block, bin, rest pose). |
| `config/recipes/Episode.yaml` | The tree: guide_ex's `PickAndPlace` with overrides: a 28 cm lift in `Pick`, a -90 degree regrasp turn in `PickRecovery`, and `ClearanceTargetPose` as `GetTargetPose` (also inside `PickRecovery`). |
| `config/recipes/ClearanceTargetPose.yaml` | A SEQUENCE: the library's top-down pose with the finger axis chosen for the most room to the other blocks. |
| `config/variants/*.yaml` | The `--recipe` names, see [Variants](#variants). |
| `config/init.yaml` | USD, robot, cameras, obstacles, dataset features, see [`init.yaml`](#inityaml). |
| `config/randomize.yaml` | Replicator YAML for the Randomize service, see [`randomize.yaml`](#randomizeyaml). |
| `config/reset.yaml` | Replicator YAML for the Reset service, see [`reset.yaml`](#resetyaml). |
| `config/success.yaml` | `is_prim_contained`: the block inside the bin. |
| `launch/bringup.launch.py` | Per scene: MoveIt (only when the controller is `moveit`) and the `solve_task` node, see [Launch arguments](#launch-arguments). |
| `assets/` | `block_bin.usd`, the scene, and `RealSenseD455_Camera_Mount.usd` (with its `.stl`), the camera mount it references. The mount's black matte material is NVIDIA vMaterials_2 `Plastic_Standardized_Surface_Finish_V33`, loaded by URL (NVIDIA Omniverse License). |
| `test/` | ament lint tests and `test_dry_run.py`: the tree on a fake robot, no simulator. |

## Quickstart

Prerequisites: the workspace is built and sourced and the Python environment exists, see the
[root README](../../README.md#installation).

```bash
ros2 launch guide_core bringup.launch.py                       # terminal 1: the simulator
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'block_bin'}"
ros2 launch block_bin bringup.launch.py                        # terminal 2: the solver
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '', zones: [-1], counts: [5]}"                       # terminal 3
```

`zones: [-1]` records `counts[0]` successful episodes in each of the 12 zones, `zones: []` draws
the block anywhere, `zones: [2, 10]` with `counts: [4, 10]` records per listed zone. An empty
`path` writes under `~/dataset`. The dataset lands in
`<path>/dataset_<sim id>_<scene id>_<YYYY_MM_DD_HH_MM_SS>/`. Fields of the request: see
[`guide_msgs`](../../guide_msgs/README.md).

### Solver options

`ros2 run block_bin solve_task -- ...` (`guide_ex.recipe.solve`'s CLI; the launch file passes
`--namespace` and `--controller` itself):

| Flag | Default | Meaning |
|---|---|---|
| `--namespace` | `/Sim_0/Scene_0` | the scene's namespace |
| `--controller` | `oscbf` | motion controller; `oscbf` is the only accepted choice |
| `--motion-noise [JSON]` | off | perturbed demonstrations: the task's `NOISE` (empty for block_bin: guide_motion's FR3-scale defaults) or a JSON object of overrides |
| `--seed-base` | `0` | first scene seed; parallel solvers need disjoint bases |
| `--perturb-all` | off | every episode perturbed, not every other one |
| `--recipe NAME[,NAME...]` | `flawless` | variant(s) from `config/variants/`, taken in turn |

Each recorded dataset gets a `<path>.provenance.jsonl` (recipe, misses, failed nodes, moves).

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `num_env` | `1` | number of scenes to launch a solver for |
| `first_scene` | `0` | id of the first scene |
| `sim_id` | `0` | simulator id: the `Sim_<id>` namespace |

The launch file reads `robots.franka.controller` from `config/init.yaml` (shipped: `oscbf`),
starts the solver under the pixi interpreter (`ISAACSIM_PYTHON` overrides
`~/ros2_ws/src/guide/.pixi/envs/default/bin/python`) and sets `CYCLONEDDS_URI` to guide_core's
localhost config when it is unset.

## Variants

| Name | What it does |
|---|---|
| `flawless` | no planned misses; a failing step discards the episode (recoveries stripped, Contact closes kept) |
| `light_fail` | one planned miss: the pre-grasp hover beside the block (`pick_aim`, 1-2.5 cm in x/y); the descent corrects it |
| `retry` | one planned miss: the grasp beside the block along the fingers' free axis (`air_grasp`, 4.5-6 cm); the hand closes on air and `PickRecovery` retries |
| `retry_mixed` | 1 or 2 misses (60 / 40 %) from `pick_aim` and `air_grasp` |

## Config reference

### init.yaml

Top-level keys of `config/init.yaml` as shipped:

| Key | Value here | Meaning |
|---|---|---|
| `usd_path` | `/assets/block_bin.usd` | the scene |
| `publish_camera_topics` | `false` | publish the cameras as ROS image topics; off for generation, on for a live policy (`ros2 launch guide_core bringup.launch.py camera_topics:=true`) |
| `camera_encoding` | `rgb_h264` | wire format of those topics: `rgb` or `rgb_h264` |
| `robots` | `franka` | see below |
| `obstacles` | `/bin_0`, `/bin_1` (`shape: collision`, `margin: 0.03`) | objects that must not move, as OSCBF barriers. Entry keys: `path`, `shape` (`collision` or `obb`), `margin` (default 0.01), `kinematic` (default false) |
| `cameras` | `top`, `base`, `wrist` | see below |
| `dataset` | see below | what a recording holds |
| `limits` | `[-5, 5]` on each axis | scene extent; scenes tile along y by this box |
| `origin` | `[0, 0, -1]` | scene offset |

`robots.franka`:

| Key | Value | Meaning |
|---|---|---|
| `path` | `/fr3` | robot prim |
| `end_effector_name` | `fr3_hand_tcp` | end effector |
| `base_name` | `fr3_link0` | prim the recorded end-effector pose is relative to |
| `default_joint_states` | 9 values (7 arm, 2 fingers) | home |
| `controller` | `oscbf` | motion layer: `oscbf` or `moveit` |
| `oscbf.robot` | `fr3` | `guide_motion/guide_motion/robots/<robot>` |
| `oscbf.mode` | `torque` | `torque` or `velocity`; runs once per rendered frame (60 Hz, physics 120 Hz); `rate: <Hz>` overrides |
| `oscbf.gains` | `{}` | overrides of `guide_motion.control.GAINS[mode]` |
| `oscbf.barriers` | `{}` | overrides of `guide_motion.control.BARRIERS` |
| `oscbf.obstacles`, `oscbf.obstacle_update_hz` | not set | this robot's own obstacles; the update rate overrides the scene's |

`cameras.<name>`: `path`, `width`, `height`, `topic`, and the streams `rgb`, `depth`, `instance`
(feature names `<name>`, `<name>_depth`, `<name>_instance`).

| Camera | Prim | Size | Topic | Streams |
|---|---|---|---|---|
| `top` | `/top` | 640x480 | `/cam_top` | rgb, depth, instance |
| `base` | `/base` | 640x480 | `/cam_base` | rgb, depth, instance |
| `wrist` | `/fr3/rsd455/RSD455/Camera_OmniVision_OV9782_Color` | 640x480 | `/cam_wrist` | rgb, depth, instance |

`dataset`:

| Key | Value | Meaning |
|---|---|---|
| `tracked_objects` | four blocks, `bin_0`, `bin_1`, `robot` | label to prim path; the instance-mask objects |
| `segmentation.tables` | `ade20k: ade20k` | colour table `guide_core/config/segmentation_colors/ade20k.csv` |
| `segmentation.colors` | blocks `ade20k:box`, bins `ade20k:basket`, robot `ade20k:computer` | colour per label |
| `segmentation.background` | `[0, 0, 0]` | colour of everything untracked |
| `fps` | `10` | capture rate, ROS camera topic gate and dataset metadata |
| `camera_transition` | `enabled: true`, `duration: 2.0`, `from: base`, `label: Startup` | every episode opens with all cameras on `base`'s pose, easing onto their own mounts while the arm holds still; those frames carry the subtask `Startup` |
| `images` | `top`, `base`, `wrist` | recorded cameras |
| `cartesian_velocity_robot` | `franka` | the robot whose pose/twist/wrench keys are recorded |
| `observations` | `joint1.pos`..`joint7.pos`, `gripper.pos`, `x y z rx ry rz` | `observation.state` columns |
| `action` | the same keys, from `joint_command.*` | `action` columns |

Optional extra `observations`/`action` keys: `joint<N>.vel`, `joint<N>.eff`, `vx..wz`, `fx..tz`
(see `guide_core/guide_core/scene/extra_features.py`).

### `randomize.yaml`

Replicator dialect. Paths are scene-relative.

| Block | What it does |
|---|---|
| `place_blocks` | blocks (`/blocks/[^/]+$`) uniform: position `[-0.15, 0, 0.042]` to `[0.15, 0.4, 0.042]` (distribution `blocks_position`), yaw -180 to 180 degrees (`blocks_rotation`) |
| `place_bins` | `bin_0` at `[0.25, -0.4, 0.09]`, `bin_1` at `[0.25, 0.4, 0.09]`, no rotation |
| `episode`, `with_episode` | on the custom event `guide_randomize`: `place_blocks`, `place_bins`, then `guide.zone` |
| `guide.zone` | `distribution: blocks_position`, `path_pattern: '/blocks/[^/]+$'`, `resolution: 0.1`: 3 x 4 = 12 zones, row-major from the min corner |

### `reset.yaml`

Replicator dialect, on the custom event `guide_reset`, split over three triggers.

| Block | What it does |
|---|---|
| `home_objects` | blocks in a row at `x = 0.25, 0.35, 0.45, 0.55` (red, yellow, green, blue), `y = -0.4`, `z = 0.042`; `bin_0` at `[0.4, 0.4, 0.09]`, `bin_1` at `[0.4, -0.4, 0.09]` |
| `home_arm` | joint drive targets (degrees) `0, -45, 0, -135, 0, 90, 45` |
| `home_fingers` | finger drive targets 0 m |

Under `controller: oscbf` the drive-target homing does not move the arm; GUIDE's Reset homes it
through the OSCBF host to `default_joint_states`.

### `success.yaml`

`is_prim_contained` with `prim_path: /blocks/*`, `scope: /bin_*`, `tolerance: 0.0`. `Scene.is_success_preprocess`
replaces the last path component with the drawn block and bin and sets `tolerance: 0.05`.

## Known gaps

- `config/reset.yaml` puts `bin_0` at `y = +0.4` and `bin_1` at `y = -0.4`; `config/randomize.yaml`
  puts `bin_0` at `y = -0.4` and `bin_1` at `y = +0.4`. After a Reset the bins sit swapped
  until the next Randomize.
- `launch/bringup.launch.py` starts MoveIt for `controller: moveit`, but the solver CLI
  (`guide_ex.recipe.solve`) accepts `--controller oscbf` only, so the MoveIt path cannot run.
- `config/success.yaml` says `tolerance: 0.0`; the value actually used is 0.05, set in
  `Scene.is_success_preprocess`.
- `block_bin/solve_task.py` documents `NOISE = {}`, so `--motion-noise` uses guide_motion's
  FR3-scale defaults.

## Related

Policy-evaluation tools for this task live in the separate `block_bin_eval` package, outside
this repository.

## Maintainer

András Makány (makany.andras@uni-obuda.hu)
