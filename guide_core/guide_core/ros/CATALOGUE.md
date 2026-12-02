# guide_core.ros catalogue

> **Scope.** For GUIDE developers tracing a ROS service to the simulator call behind it. One row per
> service the node serves, with its callback and backend call. Source of truth:
> `guide_core/guide_core/ros/guide_ros.py` (`GUIDEROS2Interface` `*_callback` methods). Request and
> response fields are in the [package catalogue](../../CATALOGUE.md#services). Back to the
> [ros README](README.md).

## Services served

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
