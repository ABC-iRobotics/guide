# guide_core.types

> **Scope.** For GUIDE developers using or changing the shared value types: geometry, bounding volumes,
> state enums and the reproducible-randomization engine.

Value types with no behaviour of their own beyond maths. The randomization subpackage is the single
authority for random draws in the framework.

## Modules

| Module | Key symbols | Purpose |
|---|---|---|
| `geometry.py` | `Point`, `Vector3`, `Rotation`, `Pose`, `Transform` | Immutable pose maths on NumPy and SciPy; `to_ros`/`from_ros` conversions; `Pose * Pose` composition and `inv()`. Used for `PoseRequest` and prim pose commands. |
| `conversion.py` | `ros_quat_to_scipy_rot`, `scipy_rot_to_ros_quat`, `vec3_to_ros_vec`, `vec3_to_ros_point`, `ros_to_vec3` | `geometry_msgs` and SciPy glue; re-exports the ROS `Point`, `Quaternion`, `Vector3` classes. |
| `bounding.py` | `AABB`, `OBB`, `BoundingVolumeOps` | Box types and overlap, containment, union, intersection through FCL (`python-fcl`); overlap rule `signed_distance <= tolerance`. Used by `_cmd_clash`. |
| `isaac_state.py` | `IsaacState` | Runtime states, see [core](../core/README.md). |
| `scene_state.py` | `SceneState` | `IDLE`, `PREPARATION`, `RECORDING`, `FINALIZING`, `PAUSED`; see [scene](../scene/README.md#scene-lifecycle). |
| `scene_context.py` | `SceneContext` | One episode's identity (`scene_id`, `episode_index`, `zone`, `arrangement`, `zones`) plus its `RandomizationRecord`; JSON round trip. |
| `randomization/` | below | Reproducible draws. |

`geometry` and `conversion` need `geometry_msgs` (a ROS install); `bounding` needs `python-fcl`; the
randomization package needs neither.

## `randomization/`

```mermaid
flowchart LR
    seed["SeedTree<br/>generator(*path)"] --> eng["Randomizer.draw"]
    dist["Distribution<br/>sample / decode"] --> eng
    inj["inject record"] --> eng
    eng --> rec["RandomizationRecord"]
    app["draw_instructions"] --> eng
    grid["Grid zones"] --> app
    rep["replicator_guide"] --> rec
```

| Module | Key symbols | Purpose |
|---|---|---|
| `seeding.py` | `SeedTree.create`, `SeedTree.generator` | The only place NumPy generators are made. One master seed per scene; generators for `(scene_id, episode_index)` or an explicit seed. |
| `distributions.py` | `Constant`, `UniformVec`, `AxisAngle`, `Categorical`, `PoseDist`, `from_spec`, `pose_from_yaml` | Immutable "what may vary"; each can `sample(rng)`, `to_spec()` and `decode(raw)` a recorded value. |
| `engine.py` | `Randomizer.draw(name, dist)` | Sample, or decode the injected value when the record names it; always records the result. |
| `record.py` | `RandomizationRecord`, `to_jsonable` | Seed plus realized values, JSON-serializable; goes into the episode sidecar. |
| `apply.py` | `draw_instructions`, `draw_name`, `is_prim_pattern` | Draw each instruction's `pose_dist` into a concrete pose; geometry is injected, so the module stays pure. |
| `grid.py` | `Grid`, `single_grid`, `zone_plan`, `grid_from_yaml` | 2-D zone cells over a position range, row-major from `(min-x, min-y)`; at most one grid-enabled instruction per scene. |
| `replicator_guide.py` | `is_replicator_yaml`, `build`, `fire`, `check_scene_recipe`, `run_scene_recipe`, `pinning`, `zone`, `axis_angle`, `fixture_pose`, `joint_state` | Replicator-YAML front-end: parses `randomize.yaml`, `reset.yaml` and `scene.yaml` once the scene is on the stage, registers `guide.*` functions, fires per episode and reads samples back. Isaac-side functions import `omni` inside. |
| `fixtures.py` | `world_weld`, `weld_world_pose`, `write_joint_state`, `prepare_joint` | `pxr` helpers: fixture welds and joint states written the way PhysX reads them. |
| `_quat.py` | `as_range`, `wxyz_to_xyzw`, `xyzw_to_wxyz` | Quaternion order helpers (SciPy is `xyzw`, Isaac `wxyz`). |

Rules a caller relies on:

| Rule | Detail |
|---|---|
| Seeded draw | `(seed, zone) -> pose` is deterministic; `SceneOrchestrator.randomize` uses `generator(seed)` when a seed is given, else `generator(scene_id, episode_index)`. |
| Injection | A `RandomizationRecord` passed as `params` to `_cmd_randomize_scene` replaces sampled values; the `Randomize` service does not expose it. Replicator samples are not replayed by injection; an arrangement pins them instead. |
| Zones | Numbered row-major, 0-indexed; `use_zone` gates zoning in the service so an unset field never targets zone 0. Concept: [zoned randomization](../../../docs/design/zoned-randomization.md). |
| Front-end | The Replicator dialect: [Replicator front-end](../../../docs/design/replicator-front-end.md). |

## Used by

[scene](../scene/README.md) (`SceneOrchestrator.randomize`, `SceneState`, `SceneContext`),
[core](../core/README.md) (`IsaacState`, `Pose`, bounding volumes in `_cmd_clash`),
[ros](../ros/README.md) (`Pose`), [tools](../tools/README.md) (reads the record's output).

## Known gaps

- `geometry.py` annotates with `conversion.RosPose` and `conversion.RosTransform`, but `conversion.py`
  imports only `RosPoint`, `RosQuaternion` and `RosVector3`; the names resolve only because
  `from __future__ import annotations` keeps the annotations as strings.
- `replicator_guide` keeps a module-level side channel (`_registered`) from `guide.*` calls back to the
  scene, so it is shared by every scene in the process, not kept per scene.
- `types/` has no package-level `__init__.py` or `__all__`; only `types/randomization` exports a public
  surface.
- `replicator_guide.py` still describes itself as a "spike" in its module docstring, though `SceneOrchestrator`
  and `RecipeScene` depend on it.
