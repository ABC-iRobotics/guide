# Writing and running a task

[Docs](../README.md) › block_bin › **Writing and running a task**

> **Scope** — *For task authors.* What a GUIDE task package contains, what each file is for,
> and how a demonstration run flows through it, using `block_bin` as the worked example.
> Source of truth: [`guide_tasks/block_bin/`](../../guide_tasks/block_bin/),
> `SceneOrchestrator` in [`guide_core/guide_core/scene/scene_orchestrator.py`](../../guide_core/guide_core/scene/scene_orchestrator.py),
> `SceneManager.add_scene` in [`guide_core/guide_core/scene/scene_manager.py`](../../guide_core/guide_core/scene/scene_manager.py).

A task is an ordinary ROS 2 Python package. GUIDE finds it by package name and expects a
handful of files at fixed paths. Everything else — assets, extra scripts, evaluation tooling —
is up to the task author.

## What the task author creates

```
block_bin/
├── config/
│   ├── init.yaml            the scene: USD stage, robots, cameras, what the dataset records
│   ├── reset.yaml           put every prim back to a known pose before an episode
│   ├── randomize.yaml       draw the episode layout
│   └── success.yaml         decide whether the episode succeeded
├── block_bin/
│   ├── scene.py             class Scene(SceneOrchestrator): the per-episode hooks
│   └── solve_task.py        the demonstration solver — a guide_ex node tree
├── launch/
│   └── bringup.launch.py    starts every ROS 2 component the scene needs besides GUIDE itself
├── assets/block_bin.usd     the stage init.yaml points at
└── setup.py                 must install block_bin/, config/, assets/, launch/ into share/
```

| File | The author writes | Read by | Detail |
|---|---|---|---|
| `config/init.yaml` | stage path, robot articulations, cameras, dataset features, scene limits | `SceneOrchestrator.__init__` at registration | [init.md](init.md) |
| `config/reset.yaml` | a list of `instructions` run before every episode | `SceneOrchestrator.parse_instruction`, executed on `Reset` | [instructions.md](instructions.md) |
| `config/randomize.yaml` | a list of `instructions` with pose distributions and an optional zone grid | same, executed on `Randomize` | [instructions.md](instructions.md) |
| `config/success.yaml` | a list of `instructions` whose results decide success | same, executed on `IsSuccess` | [instructions.md](instructions.md) |
| `<pkg>/scene.py` | `class Scene(SceneOrchestrator)` with the eight per-episode hooks | `SceneManager.add_scene` on `Register` | `scene.md` *(planned)* |
| `<pkg>/solve_task.py` | the solver node: a `guide_ex` tree plus the recording loop | `launch/bringup.launch.py` | [guide_ex](../guide_ex/execution-model.md) |
| `launch/bringup.launch.py` | the ROS 2 side of the scene: MoveIt, `ros2_control`, state publishers, the solver — one set per scene | `ros2 launch block_bin bringup.launch.py` | below |

The four config filenames and `scene.py` / `Scene` are looked up literally — they are not
configurable from the task. `setup.py` must copy the Python package itself into `share/`
(block_bin does this with a `glob("block_bin/**/*")` entry), because registration resolves
`<share>/block_bin/block_bin/scene.py` before it tries a plain import.

`bringup.launch.py` is the one file that knows the whole ROS 2 side of a scene. GUIDE itself
(Isaac Sim and the `/Sim_*` services) is launched separately from `guide_core`; everything
else that has to run for the robot to move — `move_group`, `ros2_control_node` with the
`topic_based` hardware that talks to Isaac, the controller spawners, `robot_state_publisher`,
and the `solve_task` node — is started here, once per scene, under `/Sim_*/Scene_*`. A new task
copies this file and changes the robot include and the solver executable.

## The files, briefly

### `init.yaml` — what exists in the scene

Prim paths are relative to the scene root; GUIDE prefixes `/Scene_<id>` itself.

```yaml
usd_path: '/assets/block_bin.usd'          # relative to the package share dir
robots:
  franka:
    path: '/fr3'
    end_effector_name: 'fr3_hand_tcp'
    default_joint_states: [0.0, -0.785398, 0.0, -2.35619, 0.0, 1.5708, 0.785398, 0.0, 0.0]
limits:                                    # scene extent, metres: [[x_min, x_max], [y_min, y_max], [z_min, z_max]]
  - [-5.0, 5.0]
  - [-5.0, 5.0]
  - [-5.0, 5.0]
```

`limits` is the box GUIDE tiles scenes into when several are registered: scene *i* is placed
after scene *i−1* along y by the sum of their y extents. `origin` (optional, default zero)
shifts the stage inside that box.

**Cameras** are declared once and drive three things: the render products Isaac creates, the
ROS 2 image topics, and the dataset feature names.

```yaml
publish_camera_topics: true                # ROS 2 image topics at all? off for pure recording
camera_encoding: rgb_h264                  # rgb (sensor_msgs/Image) | rgb_h264 (CompressedImage on <topic>/compressed)

cameras:
  top:                                     # camera name — what dataset.images refers to
    path: '/top'                           # camera prim, scene-relative
    width: 640
    height: 480
    topic: '/cam_top'                      # published under /Sim_*/Scene_*<topic>
    rgb: true                              # default true
    depth: false                           # default false; never published, dataset only

dataset:
  fps: 10                                  # one rate: recorder sampling, topic gating, dataset metadata
  images:                                  # feature name -> camera name
    - top: top
  observations:                            # feature name -> <robot>.<joint>.<pos|vel|acc|eff>, or x y z wx wy wz
    - joint1.pos: franka.fr3_joint1.pos
    - x: x
  action:                                  # feature name -> joint_command.<joint>.<attr>, or x y z wx wy wz
    - joint1.pos: joint_command.fr3_joint1.pos
```

| Camera key | Required | Controls |
|---|---|---|
| `path` | yes | the camera prim in the USD; the render product is created on it |
| `width`, `height` | yes | render resolution — the recorder and the topics share it |
| `topic` | yes | ROS 2 topic name, prefixed with the scene namespace |
| `rgb` | no (`true`) | colour stream; the only one that reaches ROS 2 |
| `depth` | no (`false`) | depth stream from the same render product; recorded as `uint16` millimetres, never published |

The dataset features a camera produces follow from `rgb`/`depth` and its `dataset.images`
entry: `rgb` alone records `<feature>`, both record `<feature>` and `<feature>_depth`, `depth`
alone records `<feature>`. A camera missing from `dataset.images` is published but not
recorded — that is how a live policy gets a view the dataset does not carry. The two switches
above the block are runtime concerns, not scene description: `publish_camera_topics` is
normally off while recording (the recorder captures in-process; publishing floods DDS) and can
be forced on from the launch (`camera_topics:=true`); `camera_encoding` only matters when
topics are on.

### `reset.yaml`, `randomize.yaml`, `success.yaml` — what happens each episode

The three share one shape: a list of `instructions`, each a simulator command with keyword
arguments. A `pose` argument may carry a random range; a `prim_path` may be a wildcard, which
draws one pose per matched prim.

```yaml
instructions:
  - cmd: 'set_local_poses'
    kwargs:
      prim_path: '/blocks/*'
      pose:
        position:
          value: [0.0, 0.0, 0.025]
          random:                          # [[x_min, x_max], [y_min, y_max], [z_min, z_max]], offsets from value
            - [-0.25, 0.25]
            - [0.0, 0.4]
            - [0.0, 0.0]
          grid: { enabled: true, resolution: 0.1 }   # optional: makes this range the zone grid
        orientation:
          random: { axis: [0.0, 0.0, 1.0], angle: [-180, 180] }   # [min, max] degrees about axis
```

`success.yaml` is the same shape with a query command (`is_prim_contained`); the scene's
`is_success_postprocess` turns the list of results into one verdict.

### `scene.py` — the task's decisions

`SceneOrchestrator` calls the hooks around each phase; the pre-hooks receive the parsed
instructions and may rewrite them.

```python
class Scene(SceneOrchestrator):
    colors = ["red", "yellow", "green", "blue"]
    sides = ["left", "right"]

    def randomize_preprocess(self, randomizer):     # runs BEFORE the pose draws
        self.c = randomizer.draw("color", Categorical(tuple(self.colors)))
        self.s = randomizer.draw("side", Categorical(tuple(self.sides)))
        self.task = f"Put the {self.c} block in the {self.s} bin."
        return randomizer

    def zone_target(self):                          # which prim the requested zone applies to
        return f"/Scene_{self._scene_id}/blocks/{self.c}_block"

    def randomize_postprocess(self, result):        # becomes Randomize.Response.message
        goal = "/bin_0" if self.s == "left" else "/bin_1"
        return json.dumps({"goal": goal, "target": f"/blocks/{self.c}_block", "task": self.task})

    def is_success_preprocess(self, instructions):  # narrow the template to THIS episode
        instructions[0]["kwargs"].update(prim_path=..., scope=..., tolerance=0.05)
        return instructions
```

The eight hooks are abstract — `reset_preprocess`, `reset_postprocess`, `randomize_preprocess`,
`randomize_postprocess`, `is_success_preprocess`, `is_success_postprocess`, `check_warmup`,
`reset_lightweight` — so a `Scene` missing one fails at registration, not mid-run.
`zone_target` is optional (default: no zoned target). The string `randomize_postprocess`
returns is a contract between the task's scene and its solver: block_bin's solver `json.loads`
it and reads `target`, `goal`, `task`.

## How a run flows

Two processes carry a scene. `GUIDE` hosts Isaac Sim and the `/Sim_*` services; the task's
`bringup.launch.py` starts MoveIt and the solver under `/Sim_*/Scene_*`. The user drives the
run with two service calls.

```mermaid
sequenceDiagram
    autonumber
    participant User
    participant GUIDE as GUIDE (Isaac + /Sim_* services)
    participant Scene as bringup.launch.py (/Sim_*/Scene_*)
    User->>GUIDE: ros2 launch guide_core bringup.launch.py
    User->>GUIDE: /Sim_*/Register {path: 'block_bin'}
    Note over GUIDE: loads init.yaml and scene.py, adds the USD,<br/>creates the robot, camera and TF graphs
    User->>Scene: ros2 launch block_bin bringup.launch.py
    Note over Scene: MoveIt + ros2_control attach to the robot topics,<br/>solve_task opens its service clients
    User->>Scene: /Sim_*/Scene_*/generate_demonstration {zones, counts}
    Scene-->>User: "Started generating N demonstrations."
```

The solver then runs the requested episodes on its own thread:

```mermaid
sequenceDiagram
    autonumber
    participant Solver as solve_task
    participant GUIDE as GUIDE (/Sim_*)
    loop one episode per planned zone
        Solver->>GUIDE: start_recording
        Solver->>GUIDE: Randomize {use_zone, zone}
        GUIDE-->>Solver: message = {"goal", "target", "task"}
        Note over Solver: the guide_ex tree executes the pick-and-place
        Solver->>GUIDE: IsSuccess
        Solver->>GUIDE: stop_recording {save_episode: success}
    end
    Solver->>GUIDE: finalize_recording
```

A failed episode is discarded and the same zone is retried, so `counts` are *successful*
episodes. The request's two arrays are parallel:

| `zones` | `counts` | Records |
|---|---|---|
| `[]` | `[n]` | `n` free episodes — the layout is drawn over the whole region |
| `[-1]` | `[n]` | `n` episodes in **every** zone of the grid: block_bin has 20, so `n` × 20 |
| `[2, 16]` | `[4, 10]` | 4 episodes with the target in zone 2, 10 in zone 16 |
| `[1, 2, 3]` | `[2]` | `counts[0]` is reused when `counts` is shorter |

Zones index the grid declared in `randomize.yaml`, row-major from the minimum corner; the grid
is only consulted when a zone is requested — see
[design/zoned-randomization.md](../design/zoned-randomization.md).

## Run it

`*` stands for the simulator and scene ids; a single default setup is `/Sim_0/Scene_0`.

```bash
ros2 launch guide_core bringup.launch.py                       # 1. Isaac + services (~2 min first time)
ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: 'block_bin'}"   # 2.
ros2 launch block_bin bringup.launch.py                        # 3. MoveIt + solver for Scene_0
ros2 service call /Sim_0/Scene_0/generate_demonstration guide_msgs/srv/Demonstration \
  "{path: '', zones: [], counts: [5]}"                         # 4. five free demonstrations
```

Step 2 is not done by any launch file: the robot's topics only exist after registration, so
MoveIt in step 3 has nothing to attach to until then.

### Launch arguments and flags

Everything the two launch files and the two executables accept:

| Where | Flag | Default | Effect |
|---|---|---|---|
| `ros2 launch guide_core bringup.launch.py` | `camera_topics:=` | `false` (or `$GUIDE_CAMERA_TOPICS`) | force ROS 2 image topics on for every task, overriding `publish_camera_topics` in `init.yaml` |
| | `python_executable:=` | `~/ros2_ws/.venv/bin/python` (or `$ISAACSIM_PYTHON`) | the interpreter GUIDE runs under |
| the `GUIDE` executable it starts | `--id` | `0` | the simulator id: services live under `/Sim_<id>` |
| | `--debug`, `-d` | `false` | debug logging in the simulator and its ROS node |
| `ros2 launch block_bin bringup.launch.py` | `num_env:=` | `1` | bring up MoveIt and a solver for `Scene_0` … `Scene_N-1`; register each scene first |
| `eval_servo.launch.py`, `eval_pink.launch.py` | `num_env:=` | `1` | the same for the evaluation stacks |
| the `solve_task` executable | `--namespace` | `""` | the scene namespace (`/Sim_*/Scene_*`); the launch file sets it per scene |

`ISAACSIM_PYTHON` is also what `block_bin`'s launch uses to run `solve_task` under the venv
interpreter, since the console script's own shebang is the system Python without lerobot.

## Keep these consistent

The same prim names appear in several files with no cross-check between them:

| Name | Appears in |
|---|---|
| `/fr3`, `/fr3/fr3_rightfinger` | `init.yaml` robots, `reset.yaml`, `solve_task.py` |
| `/blocks/<color>_block`, `/bin_0`, `/bin_1` | `randomize.yaml`, `success.yaml`, `scene.py`, `solve_task.py`, `init.yaml` semantics |
| camera `topic`s (`/cam_top`, …) | `init.yaml`, the solver's `ROS2CameraConfig`s |

Write them scene-relative everywhere. In the instruction files only `prim_path`,
`articulation_root` and `scope` get the `/Scene_*` prefix added; `robots.*.path` and
`cameras.*.path` in `init.yaml` are prefixed separately at graph creation.

## Known gaps

- `parallel:` and `reset_on:` in the instruction files are parsed but ignored: the live path
  (`_cmd_simulator._execute_instructions_directly`) runs instructions strictly in order.
- `success.yaml`'s literal values are a template. block_bin's `is_success_preprocess` rewrites
  `prim_path`, `scope` and `tolerance` every episode; the file alone does not state the criterion.
- `limits:` must be present (asserted) even though an empty matrix is accepted as all zeros.
- A `dataset.images` entry naming no camera (block_bin lists `top_depth`, `base_depth`,
  `wrist_depth` while every camera has `depth: false`) is silently ignored.
