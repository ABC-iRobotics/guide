# guide_core catalogue

> **Scope.** For task authors and tool writers who call the simulator node over ROS 2, and for GUIDE
> developers who add a service or topic. Every ROS service and topic of the `GUIDE` node. Source of
> truth: `guide_core/guide_core/ros/guide_ros.py` (`srv_name=` registrations, publishers,
> subscriptions) and `scripts/`. Back to the [guide_core README](README.md).

## Services

All names are relative to the node namespace `/Sim_<id>`. Message definitions live in
[`guide_msgs/srv`](../guide_msgs/srv) (catalogue: [guide_msgs](../guide_msgs/CATALOGUE.md)).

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

## Topics

| Topic | Direction | Type | QoS | Notes |
|---|---|---|---|---|
| `dataset_finalized` | publishes | `std_msgs/String` (JSON `{"scene", "path"}`) | depth 100, `TRANSIENT_LOCAL` | One per finalized dataset; `path` is `""` when nothing was recorded. |
| `/Sim_<id>/Scene_<i>/<robot>/motion_target` | subscribes, per OSCBF robot | `guide_msgs/MotionTarget` | depth 1, `KEEP_LAST` | Invalid, stale (stamped before the last Reset) or wrong-frame targets are dropped with a throttled warning. |
| `/Sim_<id>/clock` | publishes (OmniGraph) | `rosgraph_msgs/Clock` | Isaac default | Created at the first `Register` (`_cmd_create_clock`). |
| `/Sim_<id>/Scene_<i>/<robot>/joint_states` | publishes (OmniGraph) | `sensor_msgs/JointState` | Isaac default | Per robot, per rendered frame. |
| `/Sim_<id>/Scene_<i>/<robot>/joint_command` | subscribes (OmniGraph) | `sensor_msgs/JointState` | Isaac default | Only for robots with `controller: moveit`; absent under `oscbf`. |
| `/Sim_<id>/Scene_<i>/<topic>` | publishes (OmniGraph) | `sensor_msgs/Image` (`<topic>/compressed` unless `camera_encoding: rgb`) | Isaac default | Only with `camera_topics` or `publish_camera_topics`; rgb only. |

## Scripts

| Script | Use |
|---|---|
| `scripts/view_camera.py <topic> [--namespace /Sim_0/Scene_0] [--width 640] [--height 480] [--fps 30]` | Tk window on a camera topic through `irob_lerobot_ros` `ROS2Camera`: what the window shows is what a policy receives. Run with the pixi env's Python after sourcing ROS. |
