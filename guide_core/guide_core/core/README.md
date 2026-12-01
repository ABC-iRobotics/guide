# guide_core.core

> **Scope.** For GUIDE developers changing the Isaac runtime, the command registry or the recorder process.
> Task authors do not call into this package; they use the [ROS services](../../README.md#services).

The Isaac Sim side of the node: a facade (`GUIDESimulator`), the single-threaded runtime that owns Isaac
(`IsaacSimRuntime`), the registry that binds `_cmd_*` functions onto it, and the manager of the recorder
process.

## Modules

| Module | Key symbols | Purpose |
|---|---|---|
| `guide_simulator.py` | `GUIDESimulator` (`init_runtime`, `init_scene_manager`, `call`, `register_scene`, `randomize_scene`, `reset_scene`, `is_success`, `play`, `stop`, `motion_hosts`) | Facade the ROS layer uses. Starts the recorder server, then the runtime; installs `SceneManager.step` as the physics callback `scene_manager_step`. |
| `runtime.py` | `IsaacSimRuntime`, `Command`, `import_and_bind` | Singleton. Starts `SimulationApp`, enables extensions, creates the `World`, runs the frame loop and executes queued commands. |
| `_registry.py` | `attach_cmd_functions` | Binds every function of every `commands/_cmd*.py` module onto the runtime instance. |
| `recorder_manager.py` | `RecorderServer`, `RecorderBaseManager`, `RecorderManagerSingleton` | A `multiprocessing` manager that hosts one `SceneRecorder` thread per scene in a separate process. |
| `commands/` | `_cmd_*` modules, below | The Isaac-touching operations; full catalogue in [commands/README.md](commands/README.md). |

## Threading model

Isaac must run on the main thread. ROS callbacks therefore never touch the stage: they call
`IsaacSimRuntime.call(name, timeout, ...)`, which queues a `Command` with a one-slot reply queue and waits.
`run_loop` drains up to 50 commands per cycle (`_process_commands`), resolves `name` to `self._cmd_<name>`,
and replies with the result (`None` becomes `True`) or the exception.

```mermaid
flowchart LR
    ros["ROS thread"] -- "call(name)" --> q["Queue[Command]"]
    q --> loop["run_loop (main thread)"]
    loop --> h["_cmd_name"]
    h -- reply_q --> ros
    loop --> step["World.step"]
    step --> cb["SceneManager.step callback"]
```

| Loop behaviour | Where |
|---|---|
| State other than `RUNNING`: commands are polled every 1 ms and render products are held open | `run_loop`, `_gate_render(enabled=True)` |
| `RUNNING`: gate render products, `World.step`, log `[runtime] ... RTF` every `FRAME_LOG_EVERY` (300) frames | `run_loop` |
| `realtime: true` sleeps to `1 / step_freq`; `false` runs ahead of wall time | `startup.realtime` |
| A command exception is logged and returned to the caller as `None` | `IsaacSimRuntime.call` |

The runtime states are `IsaacState` (see [types](../types/README.md)): `UNINITIALIZED`, `INITIALIZING`,
`STOPPED`, `LOADING`, `READY`, `RUNNING`, `PAUSED`, `ERROR`, `SHUTTING_DOWN`. The startup keys it reads are
the table in the [package README](../../README.md#config).

## Command registry

`attach_cmd_functions(host)` imports `guide_core.core.commands`, then each module whose name starts with
`_cmd`, in name order, and binds every function defined in it (imports excluded) onto the host under the
same name. `call("x")` finds `_cmd_x`. Names starting with `_` or `__` (helpers) are bound too. A failing
module import is printed and skipped.

Every command with its arguments, return value, required state and caller: [commands/README.md](commands/README.md).

| Module | Commands |
|---|---|
| `_cmd_stage.py` | `_cmd_clear_world`, `_cmd_add_scene`, `_cmd_start`, `_cmd_pause`, `_cmd_stop`, `_cmd_shutdown`, `_cmd_add_physics_callback` |
| `_cmd_simulator.py` | `_cmd_register_scene`, `_cmd_randomize_scene`, `_cmd_reset_scene`, `_cmd_is_success`; helper `_attach_oscbf` |
| `_cmd_robot.py` | `_cmd_create_clock`, `_cmd_create_robot_control`, `_cmd_create_camera`, `_cmd_create_tf_graph`, `_cmd_set_joint` |
| `_cmd_prims.py` | prim create/delete, attribute get/set, visibility, world and local poses, scales, linear and angular velocities, force, masses, rigid-body and gravity switches (`_cmd_get_world_poses`, `_cmd_set_world_poses`, ...) |
| `_cmd_clash.py` | `_cmd_get_scope`, `_cmd_set_scope`, `_cmd_check_bounding_box_collision`, `_cmd_is_prim_clashing`, `_cmd_is_prim_contained` |
| `_cmd_predicates.py` | `_cmd_on`, `_cmd_on_region`, `_cmd_in_region`, `_cmd_joint_above`, `_cmd_joint_below` (success instructions; maths in [`scene.predicates`](../scene/README.md)) |

Instruction files (`reset.yaml`, `randomize.yaml`, `success.yaml`) are lists of `{cmd, args, kwargs}`;
`_execute_instruction_directly` runs each as `_cmd_<cmd>` inline on the loop thread, and the cmd `sync`
returns `None`.

## Registration sequence

`_cmd_register_scene` (on the loop thread): `SceneManager.add_scene` loads the `Scene` class and config;
`_cmd_add_scene` references the scene USD under `/Scene_<id>`; the scene is moved to its offset;
`scene.build_stage()` mounts profile robots and runs `config/scene.yaml`; the camera transition is
checked; per robot a joint-state graph, an optional OSCBF host (`controller: oscbf`) and two TF graphs;
per camera a camera graph; finally the Replicator files are built.

## Recorder process

`RecorderServer.start_server` is called by `GUIDESimulator.init_runtime` before Isaac starts. It starts a
`BaseManager` on `127.0.0.1:50050` (authkey `isaac_sim_recorder`) that hosts `RecorderManagerSingleton`.
`SceneOrchestrator.__init__` obtains its recorder through `RecorderServer.get_client()`, keyed by the
dataset name `dataset_<sim_id>_<scene_id>`. If the port is busy, up to three attempts kill the holder
(`fuser <port>/tcp`, SIGKILL) and retry. `RecorderServer.stop` ends the process; it is called at shutdown
because Kit hard-exits inside `close()` and would leave the port held.

## Used by

[`ros`](../ros/README.md) (the only caller of `GUIDESimulator`), [`scene`](../scene/README.md)
(`SceneManager` is built by the facade; `SceneOrchestrator` obtains its recorder here),
[`control`](../control/README.md) (`_attach_oscbf` builds an `OscbfHost`).

## Known gaps

- `RecorderServer` uses a fixed port, address and authkey and SIGKILLs whatever holds the port, which
  would be another simulator's recorder; `scene_orchestrator.setup_dataset` carries a comment about
  "an adopted recorder server started by an older GUIDE" that this code cannot do.
- `IsaacSimRuntime.call` defaults to `timeout=None`, and `GUIDESimulator.call` forwards it, so a command
  that never runs (loop not looping, state stuck) blocks the service thread forever.
- `IsaacSimRuntime.call` answers a failed command with `None` (logged), while `_process_commands` turns a
  command's own `None` into `True`; callers must treat `None` as failure and cannot see the cause.
- `GUIDESimulator.randomize_scene` is annotated `-> bool` but returns the scene's string or `None`.
- `_cmd_stage.__setup_stage` `print`s the whole stage config; `_cmd_robot` and `RecorderServer` use
  `print` instead of the logger.
- `commands/` modules are imported with Isaac names (`omni`, `isaacsim`) at module top, so the registry
  can only attach them inside a running Isaac process (tests stub them).
- `_cmd_create_camera` creates the `Camera` object only when `pose` is passed; `_cmd_register_scene` never
  passes one, so that branch is dead for the one caller.
- The comment in `_cmd_simulator._cmd_register_scene` cites `SceneOrchestrator.get_frame`, which no longer exists
  (the recorded action is read in `SceneOrchestrator.record_step`).
- `world.stage_units_in_meters` of the startup config is parsed and ignored ([package README](../../README.md#known-gaps)).
