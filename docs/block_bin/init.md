# `init.yaml` — every key

[Docs](../README.md) › block_bin › **init.yaml**

> **Scope** — *For task authors.* The complete key reference for a task's `config/init.yaml`:
> what each key accepts, what happens when it is missing, and which part of GUIDE reads it.
> Source of truth: `SceneOrchestrator` in
> [`guide_core/guide_core/scene/scene_orchestrator.py`](../../guide_core/guide_core/scene/scene_orchestrator.py)
> (`_get_usd_params`, `_get_limits`, `_get_origin`, `create_robot_graphs`, `resolve_cameras`,
> `resolve_semantics`, `record_frequency`, `setup_dataset`, `record_step`) and
> [`guide_core/launch/bringup.launch.py`](../../guide_core/launch/bringup.launch.py).
> For where this file sits in a task, see [Writing and running a task](block_bin.md).

`init.yaml` is read once, when the task is registered. It declares what exists in the scene
(stage, robots, cameras), what the dataset records, and how big the scene is. Every prim path
in it is written relative to the scene root; GUIDE adds `/Scene_<id>` when it builds the
graphs.

## Minimal file

```yaml
usd_path: '/assets/my_task.usd'
robots:
  arm:
    path: '/robot'
    end_effector_name: 'tcp'
    default_joint_states: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
cameras:
  top: { path: '/top', width: 640, height: 480, topic: '/cam_top' }
dataset:
  images: [ { top: top } ]
  observations: [ { joint1.pos: arm.joint1.pos } ]
  action: [ { joint1.pos: joint_command.joint1.pos } ]
limits: [[-5.0, 5.0], [-5.0, 5.0], [-5.0, 5.0]]
```

## Top level

| Key | Type | Required | Default | Read by | Controls |
|---|---|---|---|---|---|
| `usd_path` | path | **yes** — `KeyError` | — | `_get_usd_params` | the stage, resolved against the package share dir (a leading `/` is stripped) |
| `publish_camera_topics` | bool | no | `false` | `SceneOrchestrator.__init__` | whether ROS 2 image topics are created at all; `camera_topics:=true` on the launch overrides it |
| `camera_encoding` | `rgb` \| `rgb_h264` | no | `rgb` | `resolve_cameras` | wire format of the rgb topics — `sensor_msgs/Image` on `<topic>`, or NVENC H.264 `CompressedImage` on `<topic>/compressed` |
| `robots` | map name → robot | no | `{}` | `create_robot_graphs`, `setup_dataset` | articulations that get a control graph, a TF graph and a dataset view |
| `cameras` | map name → camera | no | `{}` | `resolve_cameras` | render products, topics, image features |
| `dataset` | map | no | `{}` | `record_frequency`, `resolve_semantics`, `setup_dataset`, `record_step` | what and how fast the recorder samples |
| `limits` | 3×2 matrix | **yes** — `AssertionError` | — | `_get_limits` | scene extent `[[x_min, x_max], [y_min, y_max], [z_min, z_max]]`; scenes are tiled along y by it. An empty matrix is accepted as all zeros |
| `origin` | `[x, y, z]` | no | `[0, 0, 0]` | `_get_origin` | shifts the stage inside the scene's slot (`origin:` present but empty is fatal) |

## `robots.<name>`

The key is the robot's name; it becomes the namespace of its topics (`/Sim_*/Scene_*/<name>`)
and the first segment of `dataset.observations` targets.

| Key | Type | Required | Read by | Controls |
|---|---|---|---|---|
| `path` | scene-relative prim path | **yes** — `KeyError` | `create_robot_graphs`, `setup_dataset` | the articulation root; prefixed with `/Scene_<id>` at graph creation |
| `default_joint_states` | list of float, one per DOF | **yes** — `KeyError` | `create_robot_graphs` | the joint positions the control graph starts from |
| `end_effector_name` | prim name | no | `setup_dataset` | the prim whose world pose feeds the Cartesian `x y z wx wy wz` features; searched first at `<path>/<name>`, then anywhere under the robot. Without it there are no Cartesian features |

## `cameras.<name>`

The key is the camera's name — what `dataset.images` refers to and what the topic's frame is
called.

| Key | Type | Required | Default | Controls |
|---|---|---|---|---|
| `path` | scene-relative prim path | **yes** — `KeyError` | — | the camera prim the render product is created on |
| `width`, `height` | int | **yes** — `KeyError` | — | render resolution; the recorder and the topic share it |
| `topic` | topic name | **yes** — `KeyError` | — | published as `/Sim_*/Scene_*<topic>`, at `dataset.fps` |
| `rgb` | bool | no | `true` | the colour stream — the only one that reaches ROS 2 |
| `depth` | bool | no | `false` | the depth stream from the same render product; recorded as `(H, W, 1)` `uint16` millimetres, never published |

A camera with both `rgb` and `depth` off is skipped with a warning. The dataset features a
camera produces depend on its streams and on its `dataset.images` key:

| `rgb` | `depth` | rgb feature | depth feature |
|---|---|---|---|
| true | false | `<key>` | — |
| true | true | `<key>` | `<key>_depth` |
| false | true | — | `<key>` |

`<key>` is the `dataset.images` key, not the camera name; the two are free to differ. A camera
absent from `dataset.images` is published but never recorded.

## `dataset`

| Key | Type | Required | Default | Read by | Controls |
|---|---|---|---|---|---|
| `fps` | float, Hz | no | `10` (`scene_recorder.DEFAULT_FPS`) | `record_frequency` | one number for three things: the recorder's sampling interval, the gating of the camera topics, and the `fps` written into the LeRobot metadata |
| `images` | list of `{feature: camera}` | no | `[]` | `resolve_cameras` | which cameras are recorded, under which feature name |
| `semantics` | map identifier → prim pattern | no | `{}` | `resolve_semantics`, `apply_semantics` | prims that carry a label for instance-segmentation masks. A pattern (`/blocks/*`) labels every match with one identifier; a pattern matching nothing is skipped with a warning |
| `observations` | list of `{feature: target}` | no | `[]` | `setup_dataset` | joint-state features (see the grammar below) |
| `action` | list of `{feature: target}` | no | `[]` | `setup_dataset` | joint-command features; read from the articulation's applied action, not from the ROS topic |
| `cartesian_velocity_robot` | robot name | no | first robot with an end effector | `record_step` | whose end effector the Cartesian features come from |

`images`, `observations` and `action` are **lists of single-entry maps** (`- top: top`), not
maps — order is preserved and duplicates are allowed.

### The mapping grammar

| Target | Meaning |
|---|---|
| `<robot>.<joint>.<attr>` | joint `<joint>` of `<robot>`; `<attr>` ∈ `pos`, `vel`, `acc`, `eff` |
| `joint_command.<joint>.<attr>` | the same for `action` — the first segment is stripped, not matched |
| `x`, `y`, `z`, `wx`, `wy`, `wz` | the Cartesian keys, ignored by the parser (see below) |

`<joint>` is matched exactly first, then by suffix (`joint1` finds `fr3_joint1`), across every
robot that has a view. A target that resolves to no joint is dropped with a warning — the
dataset simply lacks that feature, nothing fails.

The six Cartesian keys are **not** configured by these lists. Whenever a robot has an
`end_effector_name`, `record_step` writes them unconditionally: for `observation`, `x y z` is
the end effector's absolute world position and `wx wy wz` its absolute rotation vector; for
`action`, all six are the **delta since the previous recorded frame** (the executed motion, not
a command). Listing `- x: x` in the file documents the intent but changes nothing.

## Overrides at launch

Two `init.yaml` behaviours can be changed without editing the file, from
`ros2 launch guide_core bringup.launch.py`:

| Launch argument | Environment variable | Effect |
|---|---|---|
| `camera_topics:=true` | `GUIDE_CAMERA_TOPICS=true` | forces `publish_camera_topics` on for every registered task |
| `python_executable:=<path>` | `ISAACSIM_PYTHON` | the interpreter GUIDE (and the task launch's `solve_task`) runs under; default `~/ros2_ws/.venv/bin/python` |

## Known gaps

- A `dataset.images` entry naming no camera is silently ignored — block_bin lists `top_depth`,
  `base_depth`, `wrist_depth` while every camera has `depth: false`, so those produce nothing.
- The Cartesian `x y z wx wy wz` entries in `observations`/`action` are inert; the features
  appear whenever an end effector resolves, whether or not they are listed.
- `robots.*.path` and `cameras.*.path` are prefixed with `/Scene_<id>` at graph creation, a
  different code path from the instruction files' prefixing — both are scene-relative, but a
  mistake in one is not caught by the other.
- `limits:` must be present even though an empty matrix is accepted.
