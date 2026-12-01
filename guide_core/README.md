# guide_core

> **Scope.** For task authors who register a scene with the simulator and drive it over ROS 2, and for
> GUIDE developers who change the node. Source of truth: `guide_core/guide_core/ros/guide_ros.py`
> (services), `launch/bringup.launch.py` (launch), `config/init.yaml` (startup). Concepts owned by other
> pages are linked, not repeated: [docs index](../docs/README.md).

`guide_core` is the GUIDE simulator node. One process holds the Isaac Sim runtime, the registered scenes
and the dataset recorder, and serves them as ROS 2 services. A task package supplies a `Scene` class and
its `config/` files; `guide_core` loads it, randomizes and resets it, checks success, and records each
episode into a LeRobot dataset.

## What the node does

| Duty | Where |
|---|---|
| Start Isaac Sim before ROS 2 (avoids a bridge deadlock), then run the render/physics loop on the main thread | `guide_core.ros.guide_ros.ros_entry_point`, `guide_core.core.runtime.IsaacSimRuntime.run_loop` |
| Serve 13 services on a `MultiThreadedExecutor` in a second thread; every service reaches Isaac through a command queue | `GUIDEROS2Interface`, `IsaacSimRuntime.call` |
| Load a task (installed package, directory or `s3://` tarball), build its dependencies, launch its bringup | `guide_core.ros.task_bringup.TaskBringup` |
| Place scenes side by side on one stage, one `Scene_<i>` each | `SceneManager.add_scene`, `_calculate_offset` |
| Randomize, reset and check success through the scene's instruction files | `SceneOrchestrator`, `_cmd_simulator` |
| Drive OSCBF robots inside the physics step from `MotionTarget` messages | `guide_core.control.oscbf_host.OscbfHost` |
| Capture frames on the physics clock and write LeRobot episodes in a separate process | `SceneManager.step`, `SceneRecorder`, `RecorderServer` |

## How the sub-packages fit

```mermaid
flowchart LR
    ros["ros<br/>GUIDEROS2Interface, TaskBringup"]
    core["core<br/>GUIDESimulator, IsaacSimRuntime, commands"]
    scene["scene<br/>SceneManager, SceneOrchestrator"]
    rec["scene_recorder<br/>(recorder process)"]
    control["control<br/>OscbfHost"]
    types["types<br/>geometry, randomization"]
    tools["tools<br/>arrangement CLI"]
    msgs[("guide_msgs")]
    motion[("guide_motion")]
    task[["task package<br/>Scene, config/"]]

    msgs --> ros
    ros --> core
    core --> scene
    scene --> rec
    core --> control
    control --> motion
    task --> scene
    scene --> types
    tools -. reads dataset sidecar .-> rec
```

| Sub-package | Role | README |
|---|---|---|
| `guide_core/ros` | ROS 2 services, topics, task bringup | [ros](guide_core/ros/README.md) |
| `guide_core/core` | Simulator facade, Isaac runtime loop, `_cmd_*` command registry, recorder server | [core](guide_core/core/README.md) |
| `guide_core/scene` | Scene lifecycle, recording config, robot profiles, predicates | [scene](guide_core/scene/README.md) |
| `guide_core/control` | OSCBF controller host in the physics step | [control](guide_core/control/README.md) |
| `guide_core/types` | Geometry, bounding volumes, seeded randomization | [types](guide_core/types/README.md) |
| `guide_core/tools` | `arrangement`: dataset episode to arrangement YAML | [tools](guide_core/tools/README.md) |

The sub-packages are namespace packages (no `__init__.py`), except `types/randomization`.

## Launch

```bash
source /opt/ros/jazzy/setup.zsh
source ~/ros2_ws/install/setup.zsh
ros2 launch guide_core bringup.launch.py camera_topics:=true
```

`launch/bringup.launch.py` starts one process, `GUIDE`, with the pixi env's Python (Isaac Sim 6.0 and ROS 2
Jazzy share Python 3.12). It always passes `--debug False`; it does not pass `--id`, so a launched node is
`Sim_0`.

| Launch argument | Default | Effect |
|---|---|---|
| `camera_topics` | env `GUIDE_CAMERA_TOPICS`, else `false` | Publish the cameras as ROS 2 image topics. Needed for policy evaluation, pure cost during demonstration generation. Read by `SceneOrchestrator.create_camera_graphs`. |
| `python_executable` | env `ISAACSIM_PYTHON`, else `~/ros2_ws/src/guide/.pixi/envs/default/bin/python` | Interpreter that runs the `GUIDE` entry script. |

| Environment | Read by | Meaning |
|---|---|---|
| `ISAACSIM_PYTHON` | launch file | Default for `python_executable`. |
| `OMNI_KIT_ACCEPT_EULA` | launch file | Passed to the process, default `YES`. |
| `CYCLONEDDS_URI` | launch file | If unset, set to `config/cyclonedds_localhost.xml` (loopback unicast discovery). |
| `GUIDE_CAMERA_TOPICS` | launch file, `create_camera_graphs` | `1/true/yes/on` publishes camera topics even when the task says `publish_camera_topics: false`. |
| `GUIDE_PINS` | `TaskBringup._build` | pip constraints file for a task bundle's `requirements.txt`. |
| `AMENT_PREFIX_PATH` | `TaskBringup.activate` | The overlay install is prepended after a bundle is built. |

Command line of the entry point (`GUIDE`, `guide_core.ros.guide_ros:ros_entry_point`):

| Flag | Type | Default | Meaning |
|---|---|---|---|
| `--id` | int | `0` | Simulator id; the node is `/Sim_<id>/GUIDE`. |
| `-d`, `--debug` | bool (`str2bool`) | `False` | Debug log level for the node and the runtime. |

The node declares no ROS parameters.

## Services

All names are relative to the node namespace `/Sim_<id>`. Message definitions live in
[`guide_msgs/srv`](../guide_msgs/srv).

| Service | Type | Request | Response | Does |
|---|---|---|---|---|
| `Register` | `RegisterScene` | `path`, `bringup` | `id`, `offset[]`, `package`, `message`, `success` | Fetch and build the task, add the scene, create graphs, play. `bringup: true` also launches the task's `launch/bringup.launch.py`. |
| `Randomize` | `Randomize` | `id`, `use_zone`, `zone`, `use_seed`, `seed`, `arrangement`, `zone_objects[]`, `object_zones[]` | `message`, `success` | Draw the layout. `message` carries the scene's `randomize_postprocess` text. `seed` applies only with `use_seed`. |
| `Reset` | `Randomize` | `id` (other fields ignored) | `message`, `success` | Run `reset.yaml`, home OSCBF arms. |
| `IsSuccess` | `CheckSuccess` | `id` | `message`, `success` | Run the scene's success instructions. |
| `PoseRequest` | `Pose` | `path`, `frame_id` | `pose`, `message`, `success` | World pose of a prim; with `frame_id` (`Scene_<i>` or a robot `base_name`) the pose in that frame (`pose_frame`). |
| `AttributeRequest` | `Attribute` | `path`, `attribute`, `value` | `result` | Set a prim attribute (`set_prim_attribute_value`). |
| `CollisionRequest` | `Collision` | `prim1`, `prim2` | `collision` | Bounding-box overlap (`check_bounding_box_collision`). |
| `start_recording` | `StartRecording` | `id`, `path` | `success`, `message` | Move the scene to PREPARATION; blocks until warm-up ends. Also resumes a paused episode. |
| `stop_recording` | `StopRecording` | `id`, `save_episode` | `success`, `message` | Save or discard the episode; idempotent when nothing records. |
| `pause_recording` | `PauseRecording` | `id` | `success`, `message` | Stop capturing, keep the episode open. |
| `set_prompt` | `SetPrompt` | `id`, `task`, `subtask`, `event` | `success`, `message` | Stamp the prompts (and a one-frame event) on later frames. |
| `finalize_recording` | `FinalizeRecording` | `id` | `success`, `message` | Write the dataset; `message` is its directory. Times out after 600 s (`FINALIZE_TIMEOUT_S`). |
| `shutdown` | `std_srvs/Trigger` | none | `success`, `message` | Finalize every scene, stop task launches, close Isaac, end ROS. Ctrl-C and SIGTERM take the same path. |

### Topics

| Topic | Direction | Type | QoS | Notes |
|---|---|---|---|---|
| `dataset_finalized` | publishes | `std_msgs/String` (JSON `{"scene", "path"}`) | depth 100, `TRANSIENT_LOCAL` | One per finalized dataset; `path` is `""` when nothing was recorded. |
| `/Sim_<id>/Scene_<i>/<robot>/motion_target` | subscribes, per OSCBF robot | `guide_msgs/MotionTarget` | depth 1, `KEEP_LAST` | Invalid, stale (stamped before the last Reset) or wrong-frame targets are dropped with a throttled warning. |
| `/Sim_<id>/clock` | publishes (OmniGraph) | `rosgraph_msgs/Clock` | Isaac default | Created at the first `Register` (`_cmd_create_clock`). |
| `/Sim_<id>/Scene_<i>/<robot>/joint_states` | publishes (OmniGraph) | `sensor_msgs/JointState` | Isaac default | Per robot, per rendered frame. |
| `/Sim_<id>/Scene_<i>/<robot>/joint_command` | subscribes (OmniGraph) | `sensor_msgs/JointState` | Isaac default | Only for robots with `controller: moveit`; absent under `oscbf`. |
| `/Sim_<id>/Scene_<i>/<topic>` | publishes (OmniGraph) | `sensor_msgs/Image` (`<topic>/compressed` unless `camera_encoding: rgb`) | Isaac default | Only with `camera_topics` or `publish_camera_topics`; rgb only. |

The hang class "service call never answers" is documented in
[service-reply-hang](../docs/troubleshooting/service-reply-hang.md); the clock model in
[clocks](../docs/design/clocks.md); zones in [zoned-randomization](../docs/design/zoned-randomization.md).

## Directory layout

```
guide_core/
  config/                    startup config and shared data (installed to share/)
    init.yaml
    cyclonedds_localhost.xml
    recipes/subtask_planner.yaml
    segmentation_colors/ade20k.csv
  dummy_scene/               minimal scene layout used by tests
  guide_core/                the Python package, see the sub-package READMEs
  launch/bringup.launch.py
  scripts/view_camera.py
  test/
```

### `config/`

`config/init.yaml` is the simulator's own startup file, loaded by `IsaacSimRuntime._load_config` from the
installed share directory (a missing or unreadable file yields `{}` and all defaults). A task's
`config/init.yaml` is a different file: see [init.yaml](../docs/block_bin/init.md).

| Key | Default in file | Read by | Meaning |
|---|---|---|---|
| `startup.renderer` | `RaytracedLighting` | `SimulationApp` | Renderer. |
| `startup.headless` | `true` | `SimulationApp` | No Kit window. |
| `startup.anti_aliasing` | `0` | `SimulationApp` | Anti-aliasing mode. |
| `startup.verbose` | `false` | `SimulationApp` | Kit verbose log. |
| `startup.step_freq` | `60` | `IsaacSimRuntime.initialize` | Rendered frames per second; sets `rendering_dt` and the loop budget. Default in code 60. |
| `startup.physics_freq` | `120` | `IsaacSimRuntime.initialize` | PhysX Hz; the clock the record interval is measured on. Default in code `2 * step_freq`. |
| `startup.realtime` | `true` | `IsaacSimRuntime.run_loop` | Sleep to hold sim time to wall time; `false` lets batch generation run ahead. |
| `startup.width`, `startup.height` | `640`, `360` | `SimulationApp` | Viewport resolution only; camera render products are sized per camera. |
| `startup.render_device` | `cuda:1` | `IsaacSimRuntime.initialize` | `cuda:N` becomes `active_gpu`; `multi_gpu` is forced off. |
| `startup.physics_device` | `cpu` | `IsaacSimRuntime.initialize` | `cpu` or `cuda:N` (CUDA numbering, not nvidia-smi); becomes `physics_gpu` and `enable_gpu_dynamics`. |
| `startup.physics_threads` | `-1` | `IsaacSimRuntime._create_world` | `/persistent/physics/numThreads`; `0` synchronous, `-1` leaves Isaac's default. |
| `world.stage_units_in_meters` | `1.0` | nothing (see Known gaps) | Parsed into `stage_config`, never read. |
| `extensions` | `isaacsim.storage.native`, `omni.replicator.replicator_yaml` | `_import_isaac_extensions` | Kit extensions to enable; the runtime appends `isaacsim.ros2.ui`, `isaacsim.sensors.camera`, `isaacsim.util.clash_detection`. |

The whole `startup` mapping is handed to `SimulationApp`. The other files:

| File | Used by |
|---|---|
| `config/cyclonedds_localhost.xml` | Launch file, sets `CYCLONEDDS_URI` when unset. |
| `config/segmentation_colors/ade20k.csv` | `scene_orchestrator.segmentation_colors`, a table named in `dataset.segmentation.tables`. |
| `config/recipes/subtask_planner.yaml` | A GUIDE-EX recipe, see [execution model](../docs/guide_ex/execution-model.md). Not read by `guide_core` code. |

### `scripts/`

| Script | Use |
|---|---|
| `scripts/view_camera.py <topic> [--namespace /Sim_0/Scene_0] [--width 640] [--height 480] [--fps 30]` | Tk window on a camera topic through `irob_lerobot_ros` `ROS2Camera`: what the window shows is what a policy receives. Run with the pixi env's Python after sourcing ROS. |

### `test/`

Run with the ROS pytest plugin disabled: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest guide_core/test`.
`test/conftest.py` provides the `isaac_import` fixture, which stubs `carb`, `pxr`, `omni` and `isaacsim.*`, so
most modules are tested without Isaac Sim.

| Area | Test files |
|---|---|
| ROS layer | `test_task_bringup.py`, `test_pose_frame.py`, `test_reset_result.py`, `test_recorder_control_delivery.py` |
| Runtime and registry | `test_registry.py`, `test_import_and_bind.py`, `test_runtime_command_queue.py`, `test_command_fixes.py`, `test_multi_sim.py` |
| Scene lifecycle | `test_add_scene_layouts.py`, `test_recipe_scene.py`, `test_scene_recipe.py`, `test_robot_profile.py`, `test_predicates.py`, `test_extra_features.py`, `test_multi_robot_features.py`, `test_subtasks.py` |
| Recording | `test_recording_pause.py`, `test_record_interval.py`, `test_discarded_frames.py`, `test_frame_boundary.py`, `test_camera_streams.py`, `test_camera_resolution.py`, `test_camera_transition.py` |
| Randomization | `test_randomization.py`, `test_randomization_wildcard.py`, `test_randomize_seed.py`, `test_grid.py`, `test_fixtures.py`, `test_replicator_guide.py`, `test_arrangements.py`, `test_arrangement_pins.py`, `test_arrangement_tool.py` |
| Control | `test_oscbf_host.py` |
| Style | `test_flake8.py`, `test_copyright.py` |
| Needs Isaac Sim (scripts, not pytest tests) | `isaac_oscbf_check.py`, `isaac_s3_scene_check.py` |

## Known gaps

- `world.stage_units_in_meters` in `config/init.yaml` is never read: `IsaacSimRuntime._create_world`
  hard-codes `stage_units_in_meters=1.0`.
- `launch/bringup.launch.py` has no `id` argument, so a launched node is always `Sim_0`; a second
  simulator needs the `GUIDE` entry point started by hand with `--id`.
- `dummy_scene/config/init.yaml` names `usd_path: "/dummy.usd"` but the directory ships no USD, so
  registering it by path fails in `__setup_stage` (`The scene USD ... is not a file`).
- `RecorderServer` binds the fixed port `127.0.0.1:50050` with the fixed authkey `isaac_sim_recorder`
  and kills any process holding the port ([core](guide_core/core/README.md)). Two simulators on one host
  collide.
- `IsSuccess` logs `[TRACE]` lines at info level on every call (`_is_success_callback`).
- `Attribute.srv` and `Collision.srv` have no `success`/`message` fields; a failed `CollisionRequest`
  answers `collision = False`, indistinguishable from "no collision".
- The planned pages `guide_core/guide_core.md`, `scene-lifecycle.md`, `ros-services.md` and `recording.md`
  ([docs index](../docs/README.md)) do not exist yet; this README and the sub-package READMEs stand in.
