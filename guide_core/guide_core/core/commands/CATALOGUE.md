# guide_core command catalogue

> **Scope.** For GUIDE developers adding or changing an Isaac-side operation, and for task authors
> naming a command in an instruction file (`success.yaml`, `reset.yaml`, `randomize.yaml`). Every
> `_cmd_<name>` function in this folder. Source of truth: the `_cmd_*.py` modules here and
> `_registry.attach_cmd_functions`. Back to the [commands README](README.md).

Columns: **Command** is the name `call` and instructions use. **Arguments** lists every parameter
with its default. **State** is the asserted `IsaacState` set (blank = no assert). **Called by** names
the code in `guide_core` that calls it; *instruction* means it is meant for instruction files.

### Stage and lifecycle (`_cmd_stage.py`)

| Command | Arguments | Returns | State | Effect | Called by |
|---|---|---|---|---|---|
| `clear_world` | none | `None` | `PAUSED`, `STOPPED` | Clears the `World` scene and adds the default ground plane. | none |
| `add_scene` | `stage_config=None`, `root='/World'` | `None` | not `UNINITIALIZED`, `INITIALIZING`, `RUNNING`, `ERROR` | Opens a task's USD (`usd_path_absolute`, or `package` + `usd_path`) as a reference under `root`; state `LOADING`, then `READY` (or `ERROR` and re-raise). `stage_config=None` uses the runtime's `stage_config`. | `_cmd_register_scene` |
| `start` | none | `None` | `READY`, `PAUSED`, `STOPPED` | `World.play()`; state `RUNNING`. | `GUIDESimulator.play` |
| `pause` | none | `None` | `RUNNING` | `World.pause()`; state `PAUSED`. | none |
| `stop` | none | `None` | not `UNINITIALIZED`, `INITIALIZING`, `LOADING`, `SHUTTING_DOWN` | `World.stop()`; state `STOPPED`. | `GUIDESimulator.stop`, `_cmd_shutdown` |
| `shutdown` | none | `None` | | `stop`, then closes the `SimulationApp`; state `SHUTTING_DOWN`, then `UNINITIALIZED`. | `shutdown` service (`GUIDEROS`) |
| `add_physics_callback` | `callback_id`, `callback_fn` | `None` | | `World.add_physics_callback`; silently does nothing without a `World`. | none |

Helper: `__setup_stage(stage_config, root)`.

### Scene services (`_cmd_simulator.py`)

| Command | Arguments | Returns | State | Effect | Called by |
|---|---|---|---|---|---|
| `register_scene` | `package_name` | `(id, offset)` | | Adds the scene to the `SceneManager`, places its USD at `/Scene_<id>` with the scene's offset, builds it (`build_stage`, camera-transition check), then per robot: `create_robot_control` (joint-command subscriber only when `controller` is not `oscbf`), the OSCBF host (`_attach_oscbf`) under `controller: oscbf`, TF graphs; per camera: `create_camera` and a TF graph. Raises `RuntimeError` when the `SceneManager` refuses the scene. | `GUIDESimulator.register_scene` (`Register` service) |
| `randomize_scene` | `scene_id`, `seed=None`, `params=None`, `use_zone=False`, `zone=0`, `arrangement=None`, `zones=None` | the scene's `randomize_postprocess` result | | Draws a layout (`params` = a JSON `RandomizationRecord` to inject; `zone` only when `use_zone`), runs the scene's randomize instructions, refreshes every OSCBF host's obstacles, records the episode metadata. | `GUIDESimulator.randomize_scene` (`Randomize` service) |
| `reset_scene` | `scene_id` | `bool` (`reset_postprocess`) | | Runs the reset instructions, fires the scene's Replicator reset file if any, homes every OSCBF host and refreshes its obstacles. | `GUIDESimulator.reset_scene` (`Reset` service) |
| `is_success` | `scene_id` | the scene's `is_success_postprocess` result | | Runs the success instructions and hands their results to the scene. | `GUIDESimulator.is_success` (`IsSuccess` service) |

Helpers: `_execute_instruction_directly(instruction)`, `_execute_instructions_directly(instructions)`,
`_attach_oscbf(scene_id, articulation_root, namespace, robot, scene)` (see [control](../../control/README.md)).

### Robot, camera and ROS graphs (`_cmd_robot.py`)

| Command | Arguments | Returns | State | Effect | Called by |
|---|---|---|---|---|---|
| `create_clock` | `namespace=''`, `path=None` | `None` | `READY`, `PAUSED`, `STOPPED` | OmniGraph `/clock` publisher in `namespace`. | `GUIDEROS` at registration |
| `create_robot_control` | `namespace=''`, `articulation_root=''`, `path=None`, `default_joint_states=None`, `subscribe=True` | `None` | `READY`, `PAUSED`, `STOPPED` | Adds the articulation to the `World` once, then a joint-states graph: publishes `joint_states`; with `subscribe` also subscribes `joint_command` (the MoveIt path). | `_cmd_register_scene` |
| `create_camera` | `pose=None`, `camera_path='/Camera'`, `path=None`, `width=640`, `height=480`, `frame='sim_camera'`, `namespace=''`, `topic='/rgb'`, `rgb=True`, `encoding='rgb'`, `publish_fps=0.0` | `None` | `READY`, `PAUSED`, `STOPPED` | Creates the camera prim when `pose` is given, then a ROS camera graph at the given resolution; `encoding` other than `rgb` switches RGB to H.264 `CompressedImage`; `publish_fps` > 0 skips frames; clears the camera's `tickRate` so it ticks with the render loop. | `_cmd_register_scene` |
| `create_tf_graph` | `prim`, `path=None`, `parent_prim='/World'`, `namespace=''` | `None` | `READY`, `PAUSED`, `STOPPED` | OmniGraph TF publisher of `prim` relative to `parent_prim`. | `_cmd_register_scene` |
| `set_joint` | `articulation_root=''`, `joint_positions=None`, `joint_velocities=None`, `joint_efforts=None`, `joint_indices=None` | `None` | `READY`, `RUNNING`, `PAUSED`, `STOPPED` | Applies an `ArticulationAction` per given array (positions, velocities, efforts) to the articulation, adding and initialising it on first use. | instruction |

Helpers: `_finalize_graph`, `_set_render_resolution`, `_rgb_topic_for`, `_set_rgb_encoding`,
`_clear_tick_rate`, `_set_publish_rate`.

### Prims, attributes, poses and rigid bodies (`_cmd_prims.py`)

| Command | Arguments | Returns | Effect | Called by |
|---|---|---|---|---|
| `create_prim` | `prim_path`, `prim_type='Xform'`, `position=None`, `translation=None`, `orientation=None`, `scale=None`, `usd_path=None`, `semantic_label=None`, `semantic_type='class'`, `attributes=None` | `None` | Creates a prim (optionally referencing `usd_path`, with a semantic label and attributes). | instruction |
| `delete_prim` | `prim_path` | `None`, or a `PrimDoesNotExistError` object | Deletes the prim. | instruction |
| `get_prim_attribute_names` | `prim_path` | list of names | Lists the prim's attribute names. | instruction |
| `get_prim_attribute_value` | `prim_path`, `attribute_name` | the value | Reads one attribute. | instruction |
| `set_prim_attribute_value` | `prim_path`, `attribute_name`, `value` | `None` | Writes one attribute. | `AttributeRequest` service |
| `set_prim_visibility` | `prim_path`, `visibility` | `None` | Shows or hides one prim. | instruction |
| `get_visibilities` | `prim_path` | array | Visibility per matched prim. | instruction |
| `set_visibilities` | `prim_path`, `visibilities` | `None` | Visibility per matched prim (one bool broadcasts). | instruction |
| `get_world_poses` | `prim_path` | `Pose`, or a list of `Pose` | World pose per matched prim (one prim: a single `Pose`). | `PoseRequest` service; instruction |
| `set_world_poses` | `prim_path`, `pose` | `None` | Sets world poses (`Pose` or list). | `_cmd_register_scene`; instruction |
| `get_local_poses` | `prim_path` | `Pose`, or a list of `Pose` | Local pose per matched prim. | instruction |
| `set_local_poses` | `prim_path`, `pose` | `None` | Sets local poses. | instruction |
| `get_world_scales` | `prim_path` | array | World scale per matched prim. | instruction |
| `get_local_scales` | `prim_path` | array | Local scale per matched prim. | instruction |
| `set_local_scales` | `prim_path`, `scales` | `None` | Sets local scales (broadcasts). | instruction |
| `get_linear_velocities` | `prim_path` | array | Rigid-body linear velocity per prim. | instruction |
| `set_linear_velocities` | `prim_path`, `velocities` | `None` | Sets linear velocities (broadcasts). | instruction |
| `get_angular_velocities` | `prim_path` | array | Rigid-body angular velocity per prim. | instruction |
| `set_angular_velocities` | `prim_path`, `velocities` | `None` | Sets angular velocities (broadcasts). | instruction |
| `apply_force` | `prim_path`, `forces`, `is_global` | `None` | Applies forces (broadcasts), world or local frame. | instruction |
| `get_masses` | `prim_path` | array | Mass per rigid body. | instruction |
| `set_masses` | `prim_path`, `masses` | `None` | Sets masses (broadcasts). | instruction |
| `enable_rigid_body_physics` | `prim_path` | `None` | Turns rigid-body simulation on. | instruction |
| `disable_rigid_body_physics` | `prim_path` | `None` | Turns rigid-body simulation off. | instruction |
| `enable_gravities` | `prim_path` | `None` | Turns gravity on for the bodies. | instruction |
| `disable_gravities` | `prim_path` | `None` | Turns gravity off for the bodies. | instruction |

No command in this module asserts a state. Helpers: `__check_valid_prim`, `__size_to_num_of_prims`,
`__get_xform`, `__get_rigid`.

### Clash and containment (`_cmd_clash.py`)

| Command | Arguments | Returns | State | Effect | Called by |
|---|---|---|---|---|---|
| `get_scope` | none | `str` | | The clash scope: the clash detector's, or the stored one when Isaac has no `ClashDetector`. | none |
| `set_scope` | `scope` | `None` | | Stores the scope and passes it to the clash detector (created on first use). | `_cmd_is_prim_clashing` |
| `check_bounding_box_collision` | `prim_path`, `target_scope`, `tol=0.01`, `check_containment=False` | `bool` | | Oriented bounding boxes (falling back to axis-aligned) of `prim_path` and `target_scope`: overlap, or with `check_containment` whether `target_scope` contains `prim_path`, within `tol`. `False` when no box can be computed or `target_scope` is empty. | `CollisionRequest` service; the two commands below |
| `is_prim_clashing` | `prim_path`, `scope=None`, `tolerance=None`, `mesh_only=False` | `bool` | `RUNNING` | Mesh clash through the clash detector; when that finds none (or is missing), a bounding-box overlap with `scope` (or the stored scope). `mesh_only` skips the box fallback and raises `RuntimeError` without a clash detector. | instruction |
| `is_prim_contained` | `prim_path`, `scope=None`, `tolerance=None` | `bool` | `RUNNING` | Bounding-box containment of `prim_path` in `scope` (or the stored scope), `tolerance` default `0.0`. | instruction (`block_bin` `success.yaml`) |

Helper: `__init_clash_detector(tolerance=0.0)`.

### Success predicates (`_cmd_predicates.py`)

The maths lives in [`scene/predicates.py`](../../scene/README.md); these commands read the live
poses and joint positions and hand them over. The scene layer prefixes their prim arguments with
`/Scene_<id>` (`PREDICATE_PATHS`). Each returns a dict `{"success": bool, "reason": str}`; the
reason names the measured values, for the success log.

| Command | Arguments | Returns | Effect | Called by |
|---|---|---|---|---|
| `on` | `a`, `b`, `xy_tol=predicates.XY_TOL`, `contact=False` | `{success, reason}` | `a` rests on `b`: `b`'s origin no higher than `a`'s and the origins within `xy_tol` in xy; with `contact`, `a` must also touch `b`. | instruction |
| `on_region` | `obj`, `region`, `touch=None` | `{success, reason}` | `obj` rests on `region` (a site prim, or a table zone's hidden box); with `touch`, `obj` must touch that prim. | instruction |
| `in_region` | `obj`, `region` | `{success, reason}` | `obj`'s position lies in `region`'s box. | instruction |
| `joint_above` | `joint`, `value`, `inclusive=False` | `{success, reason}` | The joint's position (m or rad) is above `value`. | instruction |
| `joint_below` | `joint`, `value` | `{success, reason}` | The joint's position is below `value`. | instruction |

Helpers: `__pose`, `__region_bound`, `__region_box`, `__joint_position`, `__touching` (a mesh clash
within `TOUCH_TOL`; needs Isaac's clash detector).
