# guide_core commands

> **Scope.** For GUIDE developers adding or changing an Isaac-side operation, and for task authors
> naming a command in an instruction file (`success.yaml`, `reset.yaml`, `randomize.yaml`). The
> conventions for the functions in `guide_core/guide_core/core/commands/`; the list is in
> [CATALOGUE.md](CATALOGUE.md). Source of truth: the `_cmd_*.py` modules in this folder, `_registry.attach_cmd_functions`, `IsaacSimRuntime.call`
> and `IsaacSimRuntime._process_commands` (`../runtime.py`).

A command is a function `_cmd_<name>(self, ...)` in one of the `_cmd_*.py` modules. At start-up
`attach_cmd_functions` binds every function of these modules onto the `IsaacSimRuntime` instance
(see [Command registry](../README.md#command-registry)), so `self` is the runtime. Every command runs
on the Isaac loop thread, the only thread allowed to touch the stage. There are two ways to reach one,
both by the name without the `_cmd_` prefix:

```mermaid
flowchart LR
    R["ROS service callback<br/>(guide_ros.GUIDEROS)"] --> S["GUIDESimulator.call(name)"]
    S --> Q["IsaacSimRuntime.call<br/>queue + reply"]
    Q --> C["_cmd_&lt;name&gt;<br/>(loop thread)"]
    Y["instruction file<br/>{cmd, args, kwargs}"] --> E["_execute_instruction_directly"]
    E --> C
```

| Path | How a result comes back |
|---|---|
| `call(name, timeout, *args, **kwargs)` | Through `_process_commands`: a `None` result becomes `True`, a raised exception is logged and `call` returns `None`, an exception object returned as a value also makes `call` return `None`. An unknown name answers `RuntimeError("Unknown command: ...")`, so `call` returns `None`. |
| Instruction `{cmd: <name>, args: [...], kwargs: {...}}` | `_execute_instruction_directly` calls `_cmd_<name>` inline and keeps the raw result; the list of results goes to the scene's `*_postprocess` hook. `cmd: sync` is a no-op that yields `None`. A raised exception aborts the whole randomize, reset or success check. |

Example, `guide_tasks/block_bin/config/success.yaml`:

```yaml
instructions:
  - cmd: 'is_prim_contained'
    kwargs:
      prim_path: '/blocks/*'
      scope: '/bin_*'
      tolerance: 0.0
```

## Conventions

| Topic | Rule |
|---|---|
| Runtime state | Commands that need a state `assert` it; the states are `IsaacState` (see [types](../../types/README.md)). A failed assert is a raised exception (see the table above). |
| `prim_path` in the `_cmd_prims.py` view commands | A prim path expression handed to Isaac's `XFormPrim` (poses, scales, visibilities) or `RigidPrim` (velocities, forces, masses, gravity). It may match several prims; results then come back one per prim. |
| Broadcast | A setter given one value (scalar, one-element list or array) while the expression matches several prims applies it to every prim (`__size_to_num_of_prims`). |
| Poses | `guide_core.types.geometry.Pose` (`Point` + `Rotation`), see [types](../../types/README.md). Isaac's `w, x, y, z` quaternions are rolled to SciPy's `x, y, z, w` on the way out. |
| Helpers | Functions whose name does not start with `_cmd_` (`_finalize_graph`, `__get_xform`, ...) are bound too, but are not commands: `call` and instructions only resolve `_cmd_<name>`. |

## Catalogue

Every command, with arguments, state asserts and callers, is in [CATALOGUE.md](CATALOGUE.md).

## Adding a command

1. Add `def _cmd_<name>(self, ...)` to the `_cmd_*.py` module of its topic (a new module must start
   with `_cmd` to be picked up).
2. `assert` the runtime states it needs; raise on failure rather than returning an error object.
3. Add its row to [CATALOGUE.md](CATALOGUE.md).

## Known gaps

- Through `call`, a command that returns `None` answers `True`. The view commands in
  `_cmd_prims.py` log a bad prim path and return `None`, so a failed `set_world_poses` or
  `set_masses` reaches a ROS caller as success.
- `delete_prim`, `get_prim_attribute_names`, `get_prim_attribute_value`,
  `set_prim_attribute_value` and `set_prim_visibility` *return* exception objects instead of
  raising. `call` turns those into `None`, but an instruction file keeps the exception object as a
  result value, which the scene's postprocess hook may read as truthy.
- `check_bounding_box_collision` answers `False` when no bounding box can be computed, so a typo in
  a path reads as "no collision" or "not contained".
- `add_physics_callback` does nothing, silently, before a `World` exists.
- `__setup_stage` prints the whole stage config to stdout on every registration.
- `clear_world`, `pause`, `add_physics_callback` and `get_scope` have no caller in `guide_core`.
