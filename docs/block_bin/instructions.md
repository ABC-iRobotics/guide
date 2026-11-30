# `reset.yaml`, `randomize.yaml`, `success.yaml` — every key

[Docs](../README.md) › block_bin › **instruction files**

> **Scope** — *For task authors.* The complete reference for the three instruction files a task
> ships: the record they share, the `pose` schema with its random ranges and zone grid, how
> paths are prefixed, and every runtime command an instruction may name. Source of truth:
> `SceneOrchestrator.parse_instruction` in
> [`guide_core/guide_core/scene/scene_orchestrator.py`](../../guide_core/guide_core/scene/scene_orchestrator.py),
> `pose_from_yaml` in [`types/randomization/distributions.py`](../../guide_core/guide_core/types/randomization/distributions.py),
> `grid_from_yaml` / `single_grid` in [`types/randomization/grid.py`](../../guide_core/guide_core/types/randomization/grid.py),
> `draw_instructions` in [`types/randomization/apply.py`](../../guide_core/guide_core/types/randomization/apply.py),
> `_execute_instruction_directly` and the `_cmd_*` functions in
> [`guide_core/guide_core/core/commands/`](../../guide_core/guide_core/core/commands/).
> For where the files sit in a task, see [Writing and running a task](block_bin.md).

The three files have one grammar and one executor; they differ only in *when* they run and
what the scene does with the results:

| File | Runs on | Scene hooks around it | Results become |
|---|---|---|---|
| `reset.yaml` | `Reset` service only — nothing runs it implicitly | `reset_preprocess(instructions)` → `reset_postprocess(results)` | `Randomize.Response.success` of the `Reset` call |
| `randomize.yaml` | `Randomize` service, once per episode | `randomize_preprocess(randomizer)` → pose draws → `randomize_postprocess(results)` | `Randomize.Response.message` |
| `success.yaml` | `IsSuccess` service, at the end of an episode | `is_success_preprocess(instructions)` → `is_success_postprocess(results)` | `CheckSuccess.Response.success` |

Each file is parsed once, at registration, and then wrapped by the scene's two hooks every
time it runs:

```mermaid
flowchart LR
    yaml[(the .yaml)] -->|parse_instruction,<br/>once at registration| parsed[parsed instructions]
    parsed --> pre[scene pre-hook<br/>may rewrite the list]
    pre --> exec[runtime runs each cmd,<br/>in order]
    exec --> results[one result per instruction]
    results --> post[scene post-hook<br/>reduces them to the reply]
    post --> reply[service response]
```

For `randomize.yaml` the pose draws happen between the pre-hook and the run, which is why
`randomize_preprocess` receives the randomizer rather than the list: what it draws there
(block_bin picks the colour and the side) is known when `zone_target()` is asked which prim the
zone applies to. The other two pre-hooks receive the parsed list itself; block_bin's
`is_success_preprocess` rewrites `success.yaml`'s wildcard to the one block and bin the episode
chose.

## The instruction record

Each file is a mapping with one key, `instructions`, holding a list. An empty list is valid; an
empty file is read as an empty list.

```yaml
instructions:
  - cmd: 'set_local_poses'          # the runtime command, without its _cmd_ prefix
    kwargs:                          # keyword arguments, passed through
      prim_path: '/blocks/*'
      pose: { position: { value: [0.0, 0.0, 0.025] } }
```

| Key | Type | Required | Default | Effect |
|---|---|---|---|---|
| `cmd` | string | **yes** | — | dispatched as `_cmd_<cmd>` on the runtime; `sync` is a no-op. An unknown name fails at execution with `AttributeError`, not at load |
| `kwargs` | map | no | `{}` | keyword arguments; three keys are path-prefixed and one (`pose`) is parsed — see below |
| `args` | list | no | `[]` | positional arguments, before `kwargs` |
| `parallel` | bool | no | `false` | **ignored** — the live executor runs instructions strictly in order |
| `reset_on` | any | no | — | **ignored** on the live path |

Instructions run in file order, each one's return value collected into the results list the
post-hook receives.

## Path prefixing

Three `kwargs` are rewritten at load so the file can be written scene-relative:

| Kwarg | Written as | Executed as |
|---|---|---|
| `prim_path` | `/blocks/red_block` or a list | `/Scene_<id>/blocks/red_block` |
| `articulation_root` | `/fr3` | `/Scene_<id>/fr3` |
| `scope` | `/bin_*` | `/Scene_<id>/bin_*` |

Any other kwarg carrying a path is passed through untouched. A `prim_path` containing a
wildcard or other regex character is a **pattern**: at draw time it is expanded to the prims it
matches and each gets its own independent pose; `kwargs.prim_path` becomes the concrete list
and `kwargs.pose` a parallel list. Instructions without a `pose` are not expanded — the command
receives the pattern as written.

## The `pose` schema

A `pose` kwarg is parsed into a distribution, and the base pose replaces it in `kwargs`. Every
key is optional; an empty `pose: {}` is the identity.

```yaml
pose:
  position:
    value: [0.0, 0.0, 0.025]        # base position, metres
    random:                          # 3x2 offsets from value: [[x_min, x_max], [y_min, y_max], [z_min, z_max]]
      - [-0.25, 0.25]
      - [0.0, 0.4]
      - [0.0, 0.0]
    grid:                            # only with random; at most one instruction per scene
      enabled: true
      resolution: 0.1
  orientation:
    value: [0.0, 0.0, 0.0]           # base Euler XYZ, degrees
    random:
      axis: [0.0, 0.0, 1.0]          # any non-zero direction; normalised
      angle: [-180, 180]             # [min, max] degrees about it
```

| Key | Type | Default | Meaning |
|---|---|---|---|
| `position.value` | `[x, y, z]` m | `[0, 0, 0]` | the base; the pose used when there is no `random` |
| `position.random` | 3×2 matrix | — | uniform range **`value + min` .. `value + max`** per axis — offsets, not absolute bounds. A row `[0, 0]` pins that axis |
| `position.grid.enabled` | bool | `false` | makes this instruction's range the scene's zone grid. `ValueError` without `random`; `ValueError` if two instructions enable it |
| `position.grid.resolution` | float, m | `0.1` | cell size; cells are counted row-major from the minimum corner. `ValueError` if ≤ 0 |
| `orientation.value` | `[rx, ry, rz]` ° | `[0, 0, 0]` | base orientation, Euler XYZ |
| `orientation.random.axis` | `[x, y, z]` | `[0, 0, 1]` | rotation axis — any non-zero direction, normalised on load |
| `orientation.random.angle` | `[min, max]` ° | `[0, 0]` | the delta is drawn uniformly in this range about `axis` and composed onto the base; `[-180, 180]` is any yaw, `[0, 90]` a quarter turn one way. A scalar is rejected |

Draws are seeded per episode and recorded, so a layout can be reproduced — see
[design/zoned-randomization.md](../design/zoned-randomization.md).

## Zones

The single grid instruction defines the scene's zones. On a `Randomize` request with
`use_zone: true`, the instruction's prim named by the scene's `zone_target()` is drawn inside
cell `zone` instead of the full range; every other prim of that instruction, and every other
instruction, is drawn free. A scene whose `zone_target()` returns `None` zones *all* prims of
the grid instruction. How many zones there are, and how a `Demonstration` request's
`zones`/`counts` become per-episode zone numbers, is on
[Writing and running a task](block_bin.md#how-a-run-flows).

## The three block_bin files

`randomize.yaml`, head — the grid instruction; the bins are placed at fixed poses further down:

```yaml
instructions:
  - cmd: 'set_local_poses'
    kwargs:
      prim_path: '/blocks/*'
      pose:
        position:
          value: [0.0, 0.0, 0.025]
          random: [[-0.25, 0.25], [0.0, 0.4], [0.0, 0.0]]
          grid: { enabled: true, resolution: 0.1 }
        orientation:
          random: { axis: [0.0, 0.0, 1.0], angle: [-180, 180] }
```

`reset.yaml` — a `set_joint` entry, alongside `set_local_poses` entries with fixed `value`s:

```yaml
  - cmd: 'set_joint'
    kwargs:
      articulation_root: '/fr3'
      joint_positions: [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854, 0.0, 0.0]
      joint_velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      joint_efforts: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

`success.yaml`, whole — a template; the scene fills in the episode's block and bin:

```yaml
instructions:
  - cmd: 'is_prim_contained'
    kwargs:
      prim_path: '/blocks/*'
      scope: '/bin_*'
      tolerance: 0.0
```

## Command catalogue

Every runtime command an instruction may name, from the `_cmd_*` signatures. Kwargs are listed
as `name: type = default`; `prim_path` accepts a string or a list wherever the type says so.

### Prim poses and scales

| `cmd` | kwargs | Returns |
|---|---|---|
| `set_local_poses` | `prim_path: str \| list[str]`, `pose: Pose \| list[Pose]` (the `pose` schema above) | — |
| `set_world_poses` | `prim_path: str \| list[str]`, `pose: Pose \| list[Pose]` | — |
| `get_local_poses` | `prim_path: str \| list[str]` | `Pose \| list[Pose]` |
| `get_world_poses` | `prim_path: str \| list[str]` | `Pose \| list[Pose]` |
| `set_local_scales` | `prim_path: str \| list[str]`, `scales: list \| ndarray` | — |
| `get_local_scales` | `prim_path: str \| list[str]` | `ndarray` |
| `get_world_scales` | `prim_path: str \| list[str]` | `ndarray` |

### Visibility and attributes

| `cmd` | kwargs | Returns |
|---|---|---|
| `set_prim_visibility` | `prim_path: str`, `visibility: bool` | `bool` |
| `set_visibilities` | `prim_path: str \| list[str]`, `visibilities: bool \| list[bool]` | — |
| `get_visibilities` | `prim_path: str \| list[str]` | `list[bool]` |
| `get_prim_attribute_names` | `prim_path: str` | list of names |
| `get_prim_attribute_value` | `prim_path: str`, `attribute_name: str` | the value |
| `set_prim_attribute_value` | `prim_path: str`, `attribute_name: str`, `value` | — |
| `create_prim` | `prim_path: str`, `prim_type: str = 'Xform'`, `position`, `translation`, `orientation`, `scale`, `usd_path: str`, `semantic_label: str`, `semantic_type: str = 'class'`, `attributes: dict` | — |
| `delete_prim` | `prim_path: str` | — |

### Physics

| `cmd` | kwargs | Returns |
|---|---|---|
| `set_linear_velocities` | `prim_path: str \| list[str]`, `velocities: list \| ndarray` | — |
| `get_linear_velocities` | `prim_path: str \| list[str]` | `ndarray` |
| `set_angular_velocities` | `prim_path: str \| list[str]`, `velocities: list \| ndarray` | — |
| `get_angular_velocities` | `prim_path: str \| list[str]` | `ndarray` |
| `apply_force` | `prim_path: str \| list[str]`, `forces: ndarray`, `is_global: bool` | — |
| `set_masses` | `prim_path: str \| list[str]`, `masses: float \| ndarray` | — |
| `get_masses` | `prim_path: str \| list[str]` | `float \| ndarray` |
| `enable_rigid_body_physics` / `disable_rigid_body_physics` | `prim_path: str \| list[str]` | — |
| `enable_gravities` / `disable_gravities` | `prim_path: str \| list[str]` | — |

### Robot

| `cmd` | kwargs | Returns |
|---|---|---|
| `set_joint` | `articulation_root: str = ''`, `joint_positions: list[float]`, `joint_velocities: list[float]`, `joint_efforts: list[float]`, `joint_indices: list[int]` — each group optional, applied as its own articulation action | — |

### Queries — the success criteria

| `cmd` | kwargs | Returns |
|---|---|---|
| `is_prim_contained` | `prim_path: str`, `scope: str = the runtime's scope`, `tolerance: float = 0.0` | `bool` — the prim's bounding box lies inside a prim under `scope` |
| `is_prim_clashing` | `prim_path: str`, `scope: str = the runtime's scope`, `tolerance: float = 0.0` | `bool` — the prim's bounding box intersects one under `scope` |
| `check_bounding_box_collision` | `prim_path: str`, `target_scope: str`, `tol: float = 0.01`, `check_containment: bool = false` | `bool` — the primitive behind the two above |
| `set_scope` / `get_scope` | `scope: str` / — | — / `str` |

Both queries are box tests: a block pushed against a bin's wall can register as contained.

### Scene and runtime control — not for instruction files

`sync` is a no-op kept for ordering. The graph builders `create_camera`, `create_robot_control`,
`create_tf_graph`, `create_clock` and the lifecycle commands `randomize_scene`, `reset_scene`,
`is_success`, `register_scene`, `add_scene`, `clear_world`, `start`, `pause`, `stop`,
`shutdown`, `add_physics_callback` live on the same runtime and would be accepted by name.
They are what GUIDE calls *around* the instruction files; calling one from inside a file
re-enters the scene lifecycle.

## Known gaps

- Nothing in block_bin's demonstration loop calls `Reset`: `solve_task` creates the client and
  never uses it, and `Randomize` does not reset first. `reset.yaml` therefore only runs when a
  user or script calls `/Sim_*/Reset`; the arm returns to rest through the solver's own
  `MoveToRest` step, not through `set_joint`.
- `parallel:` and `reset_on:` are parsed and ignored; the batching executor that honoured them
  (`guide_simulator._create_batches`) is not on the live path.
- `success.yaml` is a template: block_bin's `is_success_preprocess` rewrites `prim_path`,
  `scope` and `tolerance` (to `0.05`) every episode, so the file alone does not state the
  criterion.
- An unknown `cmd` is only detected when the file runs.
- A `RandomizationRecord` stored by an older dataset (`meta/guide_info.json`) carries the
  former scalar `max_angle`; injecting such a record to reproduce a layout no longer decodes.
- The parsed lists are cached on the scene and mutated in place by every draw; a pattern
  `prim_path` survives because `draw_instructions` stashes the original under `_prim_pattern`.
