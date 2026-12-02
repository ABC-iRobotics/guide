# guide_core.scene

> **Scope.** For GUIDE developers changing how a scene loads, randomizes, resets, succeeds and records.
> Task authors write the files this package reads; their key tables are owned by
> [init.yaml](../../../docs/block_bin/init.md) and [instruction files](../../../docs/block_bin/instructions.md).

A scene is one task instance on the shared stage. This package loads a task's `Scene` class and config,
runs the episode lifecycle (randomize, reset, success), samples frames while recording, and writes them
through the recorder thread into a LeRobot dataset.

## Modules

| Module | Key symbols | Purpose |
|---|---|---|
| `scene_manager.py` | `SceneManager` (`add_scene`, `step`, `gate_render`, `start_recording`, `pause_recording`, `stop_recording`, `finalize_recording`, `finalize_all_recordings`, `set_prompt`, `randomize_*`, `reset_*`, `is_success_*`) | Owns all scenes of one simulator, one lock per scene, and the physics callback that captures frames. |
| `scene_orchestrator.py` | `SceneOrchestrator` (abstract), `depth_to_uint16_mm`, `eased_pose`, `segmentation_colors`, `load_color_table`, `lookup_color` | Per-scene config parsing, randomization, camera plan, render products, dataset feature masks, `record_step`, camera transition. Task `Scene` classes subclass it. |
| `scene_recorder.py` | `SceneRecorder` (thread), `camera_transition`, `register_guide_styles`, `write_language`, `dart_action`, `DEFAULT_FPS`, `PROMPT_STYLES` | Writer thread in the recorder process: queue to `LeRobotDataset`, episode sidecar, language columns. |
| `recipe_scene.py` | `RecipeScene`, `load_task`, `separated_by_radii` | A `Scene` whose behaviour is data: `config/task.yaml` plus `config/success.yaml`. A task's `scene.py` is `from guide_core.scene.recipe_scene import RecipeScene as Scene`. |
| `robot_profile.py` | `profile`, `resolve`, `mount`, `mount_pose`, `focal_length`, `WRIST_CAMERA` | Fill a `robots.<name>` entry from a `guide_motion` robot and reference it on the stage with its wrist camera. |
| `predicates.py` | `on`, `on_region`, `in_region`, `in_box`, `joint_above`, `joint_below`, `PREDICATE_PATHS` | Pure NumPy success tests with LIBERO's thresholds. |
| `extra_features.py` | `POSE`, `TWIST`, `WRENCH`, `key_info`, `with_info`, `tcp_wrench`, `check_layout`, `cartesian_robots` | Names, units and frames of the optional `observation.state` and `action` keys. |

## Scene lifecycle

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PREPARATION: start_recording
    PREPARATION --> RECORDING: warm-up passed
    RECORDING --> PAUSED: pause_recording
    PAUSED --> PREPARATION: start_recording
    RECORDING --> FINALIZING: stop_recording, finalize
    PREPARATION --> FINALIZING: stop_recording
    FINALIZING --> IDLE: recorder idle
```

`SceneState` is defined in [types](../types/README.md). `SceneManager.step(runtime)` returns the physics
callback; per scene and per physics substep it:

| State | Action |
|---|---|
| `PREPARATION` | Create render products on first visit; after more than 10 warm-up substeps call `scene.check_warmup()`, then `RECORDING` and `recorder.set_start_recording()`. Runs the camera transition. |
| `RECORDING` | Every `physics_hz / record_frequency` steps, under the scene lock, call `scene.record_step(step)` and `recorder.put_record_data(frame)`. |
| `FINALIZING` | Poll `recorder.is_idle()` at the record rate; then `IDLE`. |

The capture interval is measured on the physics clock (`round(1 / dt)` of the callback), so changing
`startup.physics_freq` does not change the recording rate. The rate is `dataset.fps` of the task, default
`DEFAULT_FPS = 10`.

### Randomize, reset, success

Each is a pre/post pair on `SceneManager` around instructions run by the runtime (see
[core](../core/README.md#command-registry)).

| Step | `SceneManager` | Scene hooks |
|---|---|---|
| Randomize | `randomize_preprocess` calls `scene.randomize(seed, inject, zone, arrangement, zones)` and returns `randomize_instructions`; `randomize_postprocess` stores the episode metadata sidecar | `randomize_preprocess(randomizer)`, `randomize_postprocess(result)` |
| Reset | `reset_preprocess`, `reset_postprocess` (coerces the answer to `bool`; the service field is a bool) | `reset_preprocess`, `reset_postprocess` |
| Success | `is_success_preprocess`, `is_success_postprocess` | `is_success_preprocess`, `is_success_postprocess` |

`SceneOrchestrator.randomize` draws the scene's discrete choices first, then each instruction's pose
distribution, then fires a Replicator-dialect `randomize.yaml`, and returns a `SceneContext`. Seed rules:
a `seed` gives a repeatable layout; without one the stream is `(scene_id, episode_index)` of the scene's
`SeedTree`. An `arrangement` pins Replicator distributions from the `<name>` line of `config/arrangements.yaml` and
excludes zones. Details of the randomization package: [types](../types/README.md).

## Files read from a task

| File | Read by |
|---|---|
| `config/init.yaml` | `SceneOrchestrator.__init__` (`usd_path`, `limits`, `origin`, `robots`, `cameras`, `camera_encoding`, `publish_camera_topics`, `dataset`, `obstacles`, `obstacle_update_hz`) |
| `config/reset.yaml`, `config/randomize.yaml` | `parse_instruction`, or kept as Replicator YAML when `replicator_guide.is_replicator_yaml` |
| `config/success.yaml` | `parse_instruction` |
| `config/scene.yaml` | `replicator_guide.check_scene_recipe` at construction, `build_stage` at registration |
| `config/task.yaml` | `RecipeScene` through `load_task`; keys `language`, `target`, `goal`, `separation` |
| `config/arrangements.yaml` (one line per id) | `SceneOrchestrator.arrangement_values` |

`parse_instruction` prefixes the kwargs `prim_path`, `articulation_root`, `scope` and the prim kwargs of
the success predicates (`PREDICATE_PATHS`) with `/Scene_<id>`. A scene class is found by
`SceneManager.add_scene` as a directory (`<dir>/<dir>/scene.py` or `<dir>/scene.py`), an installed ROS
package (`share/<pkg>/<pkg>/scene.py`) or a Python package (`<pkg>.scene`). Scenes are stacked along +y;
`_calculate_offset` places scene `i` from the `limits` of the earlier ones and subtracts `origin`.

## Recording

Frames are plain dicts (`observation`, `action`, `task`, `prompts`, `events`, optional `dart`,
`intervention`, `timestamp`). The recorder is a separate process ([core](../core/README.md#recorder-process)),
so the queue (`maxsize=60`) lives there.

| Rule | Where |
|---|---|
| A full queue drops the new frame and counts it; control signals (`FINALIZE_EPISODE`, `DISCARD_EPISODE`, `FINALIZE`, `SHUTDOWN`) evict a buffered frame instead of blocking | `SceneRecorder.put_record_data` |
| A capture and `stop_recording` or `pause_recording` exclude each other through the scene lock | `SceneManager.step`, `stop_recording` |
| Pause keeps the episode open; LeRobot numbers frames itself, so the pause leaves no time gap | `pause_recording` |
| Dataset directory: `<path>/dataset_<sim>_<scene>_<YYYY_mm_dd_HH_MM_SS>`; empty `path` means `~/dataset` | `SceneRecorder._initialize_dataset` |
| Sidecars: `meta/guide_info.json` once, `meta/guide_episodes.jsonl` per saved episode | `_write_run_info`, `_write_episode_meta` |
| `procedure` and `subtask` prompts go into LeRobot's `language_persistent` column after finalize; `event` and `dart` are event-only styles | `write_language`, `register_guide_styles` |
| Depth is stored as `uint16` millimetres, `+inf` becomes 0; instance masks are painted per tracked object | `depth_to_uint16_mm`, `colorize_instances` |

Camera streams per camera (`rgb` default on, `depth` and `instance` default off) and the feature-name rule
(`<key>`, `<key>_depth`, `<key>_instance`) are in `SceneOrchestrator.resolve_cameras`. Only `rgb` reaches ROS 2.

## Robot profiles

`robot_profile.resolve(entry)` returns an entry unchanged unless it has `profile`, `mount` or `in_scene`.
Otherwise defaults come from `guide_motion` (`joint_names`, `gripper_joint(s)`, `end_effector_name`,
`base_name`, `default_joint_states`, `controller: oscbf`) and keys the entry sets win. `guide_motion` is
imported lazily inside `_profile`, so a task without profile robots never imports it. `mount` writes USD
and needs `pxr`; `resolve` and `profile` do not.

## Used by

[`core`](../core/README.md) (`SceneManager` held by `GUIDESimulator`; the commands call
`SceneOrchestrator`), [`ros`](../ros/README.md) (recording and prompt services), [`control`](../control/README.md)
(`scene.motion_hosts`, read by `record_step` for the recorded action), [`types`](../types/README.md)
(randomization, geometry, state enums), task packages (subclass `SceneOrchestrator`; see the
[task guide](../../../docs/block_bin/block_bin.md)).

## Known gaps

- `SceneOrchestrator.__init__` opens `reset`, `randomize` and `success` files through `Path(f"{path}/...")`
  while the `path=None` branch reads `init.yaml` from package resources; with `path=None` the instruction
  files resolve to `None/config/...` and fail.
- `SceneManager.add_scene` appends the scene before the rest of `_cmd_register_scene` runs (stage reference,
  `build_stage`, graphs). A failure in those later steps makes `Register` answer `success = false` but leaves
  the scene in `SceneManager._scenes`; the next `Register` gets the next id.
- `SceneManager.step` reports a `record_step` failure with `print`, once per failed frame, and records
  nothing for it.
- `SceneManager.gate_render` and `set_render_products_enabled` are effectively off in production: any scene
  with a recorder annotator keeps its render products on. The gating code is kept for scenes without
  annotators.
- `SceneOrchestrator.get_start_state` reads `robots_views`, which `setup_dataset` creates and only
  `create_render_products` calls; before the first recording it returns `{}`.
- `RecipeScene` checks `separation` only against `randomize.yaml` presence, and `randomize` redraws up to
  `MAX_LAYOUT_DRAWS = 200` times, then logs a warning and uses the last layout.
- `robot_profile._FRANKA` hard-codes the Franka camera and TCP prim names until `description.json` carries
  them (marked `ponytail` in the source).
- `predicates.py` cites a path under a home directory in its module docstring for the LIBERO source; the
  reference is not in the repository.
