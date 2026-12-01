# guide_core.ros

> **Scope.** For GUIDE developers changing the ROS 2 surface of the simulator node. The service and topic
> contract as a task author sees it is in the [package README](../../README.md#services).

The only package that imports `rclpy` for serving. It turns ROS 2 requests into calls on
[`GUIDESimulator`](../core/README.md) and turns a task path into something the simulator can register.

## Modules

| Module | Key symbols | Purpose |
|---|---|---|
| `guide_ros.py` | `GUIDEROS2Interface`, `ros_entry_point`, `create_arguments`, `launch_ros_interface` | The `GUIDE` node: 13 services, the `dataset_finalized` publisher, one `motion_target` subscription per OSCBF robot. |
| `guide_ros.py` | `pose_frame`, `zone_map`, `target_from_msg`, `str2bool` | Pure helpers: frame lookup for `PoseRequest`, `Randomize` zone arrays to `{object: zone}`, `MotionTarget` to `guide_motion` `Target`. |
| `guide_ros.py` | `_RosLoggerAdapter` | Makes the Python-logging-style calls of the backend safe on Jazzy's rclpy logger (message coerced to `str`, unknown kwargs dropped). |
| `task_bringup.py` | `TaskBringup.prepare`, `.launch`, `.shutdown`, `.activate`; `split_s3`, `s3_client`, `share_dir`, `task_package` | Fetch, build and launch a task for `Register`. |

## Startup order

`ros_entry_point` creates `GUIDESimulator`, calls `init_runtime` (starts the recorder server, then Isaac
Sim) and `init_scene_manager` first, and only then `rclpy.init`: initializing ROS 2 first deadlocks with
the Isaac ROS 2 bridge. `rclpy` signal handling is disabled (`SignalHandlerOptions.NO`); SIGINT and SIGTERM
start `GUIDEROS2Interface.shutdown` on a thread, as does the `shutdown` service. The executor runs in a
second thread while the main thread owns Isaac in `run_runtime_loop`.

```mermaid
flowchart LR
    client["service client"] --> cb["GUIDEROS2Interface callback<br/>(executor thread)"]
    cb --> sim["GUIDESimulator.call"]
    sim --> q["runtime command queue"]
    q --> loop["run_loop<br/>(main thread)"]
    loop --> cmd["_cmd_* handler"]
```

Callback groups: `Register` is in a `MutuallyExclusiveCallbackGroup`; every other service is in the
`ReentrantCallbackGroup`, so other scenes keep stepping and answering while a task builds.

## Services served

Request and response fields are in the [package README](../../README.md#services). Mapping to the backend:

| Service | Callback | Backend call |
|---|---|---|
| `Register` | `_register_callback` | `TaskBringup.prepare`, `GUIDESimulator.register_scene`, `motion_hosts`, `play`, `TaskBringup.launch` |
| `Randomize` | `_randomize_callback` | `GUIDESimulator.randomize_scene` |
| `Reset` | `_reset_callback` | `GUIDESimulator.reset_scene` |
| `IsSuccess` | `_is_success_callback` | `GUIDESimulator.is_success` |
| `PoseRequest` | `_pose_request_callback` | `call("get_world_poses")` |
| `AttributeRequest` | `_attribute_request_callback` | `call("set_prim_attribute_value")` |
| `CollisionRequest` | `_collision_request_callback` | `call("check_bounding_box_collision")` |
| `start_recording`, `stop_recording`, `pause_recording`, `set_prompt`, `finalize_recording` | `_*_callback` | `SceneManager` methods of the same name, plus `wait_*` events |
| `shutdown` | `_shutdown_callback` | `GUIDEROS2Interface.shutdown` on a thread |

`Register` runs `GUIDESimulator.stop()` before adding a scene and `play()` after, so a registration pauses
the physics of the other scenes while the stage changes. A robot that OSCBF refuses at registration
(`host.diagnostics["refused"]`) stays position-driven and is reported in `message`; `success` still means
"the scene loaded".

## `motion_target` filter

`_subscribe_motion_target` drops a `MotionTarget` and warns (throttled 5 s) when:

| Condition | Reason |
|---|---|
| stamped at or before the host's `reset_time` | Published before the last Reset. |
| `frame_id` is neither the model's `base_link` nor `<robot>/<base_link>` | Wrong frame. |
| `mode` not in `POSE`, `TWIST`, `JOINTS`; `JOINTS` with a wrong-length `joints`; pose or twist for an arm under 6 DOF | Would make the controller raise every substep and the host refuse the robot. |
| zero or NaN quaternion, any non-finite value | `target_from_msg` or the finite check fails. |

An all-zero `clean` field is read as unset and becomes NaN (`target_from_msg`).

## `TaskBringup`

A `Register` path is an installed package name, a directory, or `s3://bucket/key.tar.gz`. `prepare` returns
`(what to register, package whose bringup can be launched or None)`.

| Step | Detail |
|---|---|
| Fetch | A directory is used as is; an S3 archive is downloaded into `<workdir>/downloads` and unpacked with `tarfile` filter `data` into `<workdir>/src/<name>`. |
| Find the task | `task_package`: exactly one `<pkg>/<pkg>/scene.py` beside a `package.xml`; two raise `ValueError`; none means a plain scene layout, nothing is built. |
| Build | `rosdep install`, `uv pip install -r requirements.txt` (with `-c $GUIDE_PINS` when set), `colcon build --merge-install --packages-up-to <pkg>` into `<workdir>/install`, then `activate`. Skipped when that overlay already holds the package. |
| Launch | `ros2 launch <pkg> bringup.launch.py sim_id:=<id> first_scene:=<scene> num_env:=1` in its own session; `shutdown` sends SIGINT to each process group, SIGKILL after the timeout (30 s). |

`DEFAULT_WORKDIR` is `~/.guide/tasks`. Credentials and endpoint for S3 come from the environment through
`boto3` (path-style addressing).

## Used by

[`core`](../core/README.md) (the facade it calls), [`scene`](../scene/README.md) (via
`SceneManager.finalize_all_recordings` at shutdown), [`control`](../control/README.md) (reads
`OscbfHost.holder`, `topic`, `reset_time`, `diagnostics`), [`types`](../types/README.md) (`Pose`).

## Known gaps

- Callbacks reach through `self._backend._scene_manager` (a private attribute) instead of a facade
  method, for recording, prompts, finalization and `PoseRequest`.
- Callbacks end with `finally: return response`, which swallows any exception raised in the `except`
  branch itself and `BaseException`s.
- `_is_success_callback` logs `[TRACE]` lines at info level per call and uses `get_logger()` where the
  other callbacks use the wrapped `_logger`.
- `_attribute_request_callback` and `_collision_request_callback` cannot report failure: the services
  have no `success` field (see `Attribute.srv`, `Collision.srv`).
- `_RosLoggerAdapter` hides every logging keyword except the four rclpy ones, so `exc_info=True` is dropped
  and tracebacks logged by the backend appear without a stack unless the caller formats one.
- `TaskBringup.launch` passes `num_env:=1` and relies on the task's bringup launch file to accept
  `sim_id`, `first_scene` and `num_env`; a bringup file without them fails after the scene is registered.
