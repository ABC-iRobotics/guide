# guide_msgs

> **Scope** - *For task authors and solver developers.* The ROS 2 interface package of GUIDE:
> every message and service the simulator and the solvers exchange, with all fields. Source of
> truth: `guide_msgs/msg/*.msg` and `guide_msgs/srv/*.srv`; the list of generated interfaces is
> `rosidl_generate_interfaces` in `guide_msgs/CMakeLists.txt`.

`guide_msgs` is an `ament_cmake` package (`rosidl_default_generators`; depends on
`builtin_interfaces` and `geometry_msgs`). It holds 2 messages and 12 services.

```mermaid
flowchart LR
    S["Solver<br/>(GUIDE-EX tree)"] -->|"Randomize, Reset, PoseRequest,<br/>IsSuccess, set_prompt, recording"| G["GUIDE node<br/>/Sim_id"]
    U["operator"] -->|Register| G
    U -->|Demonstration| S
    S -->|MotionTarget| G
```

Build and use:
```bash
colcon build --packages-select guide_msgs
ros2 interface show guide_msgs/srv/Randomize
```

## Where each service lives

The simulator node (`GuideROS` in `guide_core/guide_core/ros/guide_ros.py`) serves the services
below under its namespace `/Sim_<id>/`. The task's solver (`guide_ex.recipe.solve`) serves
`generate_demonstration` under `/Sim_<id>/Scene_<i>/`.

| Service name | Type | Served by |
|---|---|---|
| `Randomize` | `Randomize` | GUIDE node |
| `Reset` | `Randomize` | GUIDE node |
| `Register` | `RegisterScene` | GUIDE node |
| `PoseRequest` | `Pose` | GUIDE node |
| `AttributeRequest` | `Attribute` | GUIDE node |
| `CollisionRequest` | `Collision` | GUIDE node |
| `IsSuccess` | `CheckSuccess` | GUIDE node |
| `start_recording` | `StartRecording` | GUIDE node |
| `stop_recording` | `StopRecording` | GUIDE node |
| `pause_recording` | `PauseRecording` | GUIDE node |
| `set_prompt` | `SetPrompt` | GUIDE node |
| `finalize_recording` | `FinalizeRecording` | GUIDE node |
| `Scene_<i>/generate_demonstration` | `Demonstration` | the task's solver |

The `id` field of most requests is the scene id returned by `Register`.

## Messages

### `MotionTarget`

One motion target for a robot's controller (S2b), published at 20 Hz on
`/Sim_<s>/Scene_<i>/<robot>/motion_target`. Metric everywhere: metres, radians.

| Field | Type | Meaning |
|---|---|---|
| `stamp` | `builtin_interfaces/Time` | sim time |
| `MODE_POSE` | `uint8` constant `0` | `mode` value: follow `pose` |
| `MODE_TWIST` | `uint8` constant `1` | `mode` value: follow `twist` |
| `MODE_JOINTS` | `uint8` constant `2` | `mode` value: go to `joints` |
| `mode` | `uint8` | one of the three constants |
| `frame_id` | `string` | the robot base link |
| `pose` | `geometry_msgs/Pose` | target pose |
| `twist` | `geometry_msgs/Twist` | linear m/s, angular rad/s |
| `joints` | `float64[]` | rad, the arm joints |
| `gripper_width` | `float64` | metres, absolute. NaN leaves the gripper; publishers must set it (the default 0.0 closes the hand) |
| `clean` | `geometry_msgs/Point` | `MODE_POSE`: the unperturbed path's point under motion noise (DART's label), else the pose's position; NaN when the publisher does not know it |

### `Scenario`

A start-position scenario: object `zone_objects[i]` (a zoned prim's name, e.g. `red_block`) is
drawn inside cell `object_zones[i]` of the task's `guide.zone` grid, -1 = anywhere in the
region. Objects not listed are drawn freely. The same fields as `Randomize`'s.

| Field | Type | Meaning |
|---|---|---|
| `zone_objects` | `string[]` | zoned prim names |
| `object_zones` | `int32[]` | zone cell per object, -1 = anywhere |

## Services

Request fields above the `---` line, response fields below.

### `Randomize` (also served as `Reset`)

Draws a new episode layout (`Randomize`) or puts the scene back to its reset state (`Reset`).

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `uint8` | scene id |
| request | `use_zone` | `bool` | place the zone target in cell `zone` |
| request | `zone` | `int32` | zone cell |
| request | `use_seed` | `bool` | draw from `seed` instead of the scene's episode counter, so two policies see identical scenes (paired samples). Reproducible within one simulator session: the seed is combined with the scene's master seed, drawn from OS entropy at registration unless injected |
| request | `seed` | `int32` | the named seed |
| request | `arrangement` | `string` | load a fixed start: `<task>/config/arrangements/<arrangement>.yaml` pins each listed Replicator distribution for this draw (S3 v2). Empty: a free draw. Not with `use_zone` |
| request | `zone_objects` | `string[]` | per-object zones: a zoned prim's name (e.g. `red_block`) or its path |
| request | `object_zones` | `int32[]` | cell per object, -1 = anywhere. Replaces `use_zone`/`zone` when given; not with `arrangement` |
| response | `message` | `string` | |
| response | `success` | `bool` | |

### `RegisterScene`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `path` | `string` | a package name, a directory, or `s3://bucket/key.tar.gz` holding a task bundle |
| request | `bringup` | `bool` | also launch the task's `launch/bringup.launch.py` (its solver, plus MoveIt for robots under `controller: moveit`) for the new scene |
| response | `id` | `uint8` | the new scene id |
| response | `offset` | `float32[]` | the scene's offset in the simulator |
| response | `package` | `string` | the registered task package ("" for a plain scene directory) |
| response | `message` | `string` | |
| response | `success` | `bool` | |

### `Pose`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `path` | `string` | prim path, under `/Scene_<i>/` |
| request | `frame_id` | `string` | frame the pose is answered in (S2b Ruling 4): a robot's base link (`robots.<name>.base_name`, e.g. `fr3_link0`) or the scene itself (`Scene_<i>`), looked up in the scene `path` lies in. Empty: world |
| response | `pose` | `geometry_msgs/Pose` | |
| response | `message` | `string` | |
| response | `success` | `bool` | |

### `Attribute`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `path` | `string` | prim path |
| request | `attribute` | `string` | attribute name |
| request | `value` | `string` | value to set |
| response | `result` | `string` | |

### `Collision`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `prim1` | `string` | first prim path |
| request | `prim2` | `string` | second prim path |
| response | `collision` | `bool` | the prims collide |

### `CheckSuccess`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `uint8` | scene id |
| response | `message` | `string` | |
| response | `success` | `bool` | the task's `config/success.yaml` holds |

### `Demonstration`

Served by the task's solver. Zone mode (`zones`, `counts`) or scenario mode (`scenarios`).

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `path` | `string` | where the dataset goes |
| request | `zones` | `int32[]` | zone mode: `counts[i]` episodes with the task's zone target in `zones[i]`; `[]` = free draws, `[-1]` = every zone |
| request | `counts` | `int32[]` | episodes per zone |
| request | `scenarios` | `Scenario[]` | scenario mode, used when not empty (`zones`/`counts` are then ignored) |
| request | `layouts` | `int32` | per scenario, this many layouts (scene seeds) |
| request | `trajectories` | `int32` | per layout, this many episodes of different motion: the first unperturbed, the rest with the solver's `--motion-noise`. A layout whose unperturbed episode fails is replaced by the scenario's next seed; a perturbed episode that fails is drawn again. Episodes never contain a recovery |
| response | `success` | `bool` | |
| response | `message` | `string` | |

### `StartRecording`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `int32` | scene id |
| request | `path` | `string` | dataset directory |
| response | `success` | `bool` | |
| response | `message` | `string` | |

### `StopRecording`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `int32` | scene id |
| request | `save_episode` | `bool` | keep the episode (true) or discard it |
| response | `success` | `bool` | |
| response | `message` | `string` | |

### `PauseRecording`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `int32` | scene id |
| response | `success` | `bool` | |
| response | `message` | `string` | |

### `FinalizeRecording`

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `int32` | scene id |
| response | `success` | `bool` | |
| response | `message` | `string` | |

### `SetPrompt`

What the robot works on from now on, as natural-language prompts at the GUIDE-EX layers. `task`
and `subtask` are applied at once, so no frame pairs a new task with the last task's subtask; an
empty field leaves its level as it is. Every frame recorded afterwards carries them until the
next prompt of the same level or the end of the episode. The procedure-level prompt ("Stack the
cubes.") is drawn by the scene's randomization and recorded as GUIDE's `procedure` language style.

| Part | Field | Type | Meaning |
|---|---|---|---|
| request | `id` | `int32` | scene id |
| request | `task` | `string` | one complete job, e.g. "Put the red cube on the blue cube."; every following frame's LeRobot task |
| request | `subtask` | `string` | a part of the task, e.g. "Pick up the red cube."; recorded as LeRobot's `subtask` language style |
| request | `event` | `string` | optional: something that happened now, e.g. `miss:grasp`, `fail:Episode:Stack:Place`, `recover:end`. Stamped on the next recorded frame only, as GUIDE's event-only `event` language style, and listed in `meta/guide_episodes.jsonl`. "" = none |
| response | `success` | `bool` | |
| response | `message` | `string` | |

## Known gaps

- `Scenario.msg` says it has "the same fields as Randomize's", but the two are separate
  definitions; a change to one is not propagated to the other.
- `StopRecording.save_episode`, `Pose.message`, `Attribute.value` and several response
  `message` fields have no comment in their `.srv`; their meaning above is taken from the
  field names.
