# recipe

> **Scope** - *For task authors (format, editor) and GUIDE developers (loader, registry,
> solver).* How a YAML recipe becomes a checked GUIDE-EX tree, what each key means, how the
> generic solver runs it, and the recipe editor. Up: [GUIDE-EX README](../../README.md). Across:
> [core](../core/readme.md), [steps](../steps/readme.md), [sequences](../sequences/readme.md),
> [subtasks](../subtasks/readme.md), [tasks](../tasks/readme.md), [utility](../utility/readme.md),
> [node catalogue](../CATALOGUE.md), [recipe catalogue](CATALOGUE.md).

## Modules

| File | Symbols | Role |
|---|---|---|
| `loader.py` | `load`, `recipes_dir`, `robot_values` | recipe to tree, checked |
| `registry.py` | `Registry`, `RecipeTemplate`, `RecipeError`, `node`, `default_registry`, `load_defaults` | what a `ref` names: `@node` leaves and YAML templates |
| `values.py` | `convert`, `to_pose` | typed `static_args` (poses) |
| `solve.py` | `main`, `serve`, `build_tree`, `solve_episode`, ... | run a task's `Episode.yaml` on its scene |
| `catalogue.py` | `write`, `render`, `entries` | generates `CATALOGUE.md` and `catalogue.json` |
| `editor.py` | `Editor`, `main` | tkinter recipe editor |
| `__main__.py` | | the `python -m guide_ex.recipe` subcommands ([recipe catalogue](CATALOGUE.md#command-line-entry-points)) |

```mermaid
flowchart LR
    Y[recipe YAML] --> R[read_spec]
    V[values] --> I[resolve ${...}]
    R --> I
    I --> B[build: refs, when, overrides]
    G[Registry] --> B
    B --> C[_check: levels, recover]
    C --> T[node tree]
```

## Recipe file

A recipe file holds one node, a mapping. It is either a leaf use (`ref` naming an `@node` class),
a template use (`ref` naming another recipe), or a composite (`node_type`). Exactly one of `ref`
and `node_type` is given.

| Key | On | Meaning |
|---|---|---|
| `ref` | any | name of a leaf class or a recipe (its file stem) |
| `node_type` | composite | one of the [composite kinds](CATALOGUE.md#composite-kinds) |
| `name` | composite | required; the node's name |
| `alias` | any | the node's name in the tree and in override paths (default: class or recipe name) |
| `level` | composite | one of `UTILITY`, `PHYSICAL_PROCESS`, `PRIMITIVE`, `STEP`, `SEQUENCE`, `SUBTASK`, `TASK`, `PROCEDURE`, `SERVICE`; a leaf may restate its class's level, nothing else |
| `children` | composite | list of node specs; an item may carry `recover:` |
| `mode`, `condition_expr`, `max_loops` | composite | `normal`, `condition`, `loop`; Python expression over the context; loop limit (default 10) |
| `true_branch`, `false_branch` | composite | node specs run by `condition` mode |
| `resume_target`, `max_retries` | `RecoveryNode` | `resume_target` required (a sibling of the failed child); `max_retries` default 3 |
| `fallbacks` | composite | legacy `{Child: node}`, loads as `recover: [{fail: any, node}]` |
| `dynamic_map` | any | `run()` argument to parent-context key |
| `static_args` | any | fixed `run()` arguments; mappings of `position` and/or `orientation` become poses |
| `output_map` | any | output key to context key |
| `overrides` | composite, or a `ref` to a recipe | replacement nodes by dotted path |
| `when` | any | `true` or `false` (usually an interpolation); a false node is dropped |
| `branches`, `prefix` | `ParallelExecuter` | see [core](../core/readme.md#parallelexecuter) |

An unknown key, a leaf given composite keys, a missing `name`, a bad `level`, an uncompilable
`condition_expr`, or a leaf input that is no `run()` argument (or a required one left unmapped)
raises `RecipeError` naming the file and node path. A leaf with `**kwargs` skips the input check.

```yaml
node_type: CompositeNode
name: Place
level: SUBTASK
dynamic_map: {robot: robot, goal: goal}
children:
  - {ref: TopDownPose, alias: GetBinPose, dynamic_map: {prim: goal}, output_map: {pose: bin_pose}}
  - ref: MoveToCartesianPose
    dynamic_map: {robot: robot, target_pose: bin_approach_pose}
    static_args: {speed: 0.5, cartesian: true}
```

(excerpt of `subtasks/Place.yaml`).

### Poses in static_args

`values.convert` turns a mapping whose keys are within `{position, orientation}` into a `Pose`.
The orientation forms (`euler`, `quat`, `rotvec`) are in the [recipe catalogue](CATALOGUE.md#pose-orientation-forms).

### Refs and overrides

A `ref` to a template merges the siblings of `ref` over the template's spec (`OmegaConf.merge`),
so `alias`, `static_args`, `dynamic_map` and `overrides` can adjust it. A template that refs
itself through any chain is refused.

`overrides` maps a dotted path of node names (aliases) below the node to a replacement spec.
Children, recovery nodes and branches are searched; a path naming no node is refused. The level check runs on the tree after overrides are applied.

```yaml
ref: PickAndPlace
overrides:
  PickRecovery: {ref: RegraspTurned, alias: PickRecovery,
                 static_args: {turn: {orientation: {euler: ['z', -1.5707963267948966]}}}}
  PickRecovery.GetTargetPose: {ref: ClearanceTargetPose}
```

(`guide_tasks/block_bin/config/recipes/Episode.yaml`, abridged).

### Values

`${...}` interpolations (OmegaConf) resolve against `values`, the plain-data mapping passed to
`load(values=...)`, and against the recipe's own keys with relative forms (`${....static_args.grip}`).
`${oc.select:path,default}` reads an optional value (for example `episode.fresh`, `miss.grasp`).
Mapping keys may interpolate too. The library reads two roots, built by `solve.recipe_values` or
`robot_values`:

| Root | Keys | From |
|---|---|---|
| `robot` | `gripper_joint`, `home` (`"<joint>.pos"` to angle, from `default_joint_states`) | the resolved `init.yaml` robot entry |
| `episode` | `camera_hold`, `hold_seconds`, optional `fresh` | `init.yaml` `dataset.camera_transition` |

A task's solver adds its own roots (cube_stack: `cube`, `plan`, `tower`).

### Registry

`load_defaults()` imports every Python module under `steps`, `utility` and `sequences` (so each
`@node` registers) and adds every `*.yaml` under `steps`, `sequences`, `subtasks`, `tasks` and
`utility` as a template named by file stem. A name registered twice from different sources is a
`RecipeError`. `load(search_paths=[dir])` adds a task's recipes for that load only. `recipes_dir`
finds a task package's `config/recipes` in the source tree or the installed share.

### Checks at load

After building, `load` verifies the whole tree: every child strictly below its parent (UTILITY
ranks as the nodes it runs), every `recover:` key names a child, every recover node is a
`RecoveryNode` whose `resume_target` is a child, and every branch or recovery node is at most at
its container's level. A top node whose `when` is false is an error.

## Solver

`python -m guide_ex.recipe.solve --task <task dir>` runs a recipe-built task: per attempt it
randomises the scene, settles, loads the task's `config/recipes/Episode.yaml` through `build_tree`
with the library's context and values, and runs it.

| Flag | Default | Meaning |
|---|---|---|
| `--task` | required | task directory (holds `config/init.yaml`, `config/recipes/`) |
| `--namespace` | `/Sim_0/Scene_0` | scene namespace |
| `--episodes` | 1 | successful episodes wanted |
| `--attempts` | 3 | attempts allowed per episode |
| `--dataset` | `~/dataset/<task dir name>` | dataset directory |
| `--arrangement` | free draw | one `config/arrangements.yaml` id to start from |
| `--arrangements` | none | comma list, one episode each (overrides `--episodes`) |

A task with its own solver is a module of hooks served by `solve.serve` (`NOISE`, optional
`SETTLE_S`, `slots`, `values`, optional `context` and `info`; the module docstring lists them).
A `RecipeError` ends the run and never counts as a failed attempt.

## Editor

```bash
cd guide_ex && python -m guide_ex.recipe edit
```

Run from `guide_ex/` so it edits the source tree. Requires `tkinter` and `ruamel.yaml`
(round-trip: comments and layout survive).

| Area | Does |
|---|---|
| Left: catalogue | leaves and library recipes by level; click describes, double-click opens, drag adds to the tree (top or bottom of a row: before or after; middle of a composite: last child) |
| Middle: editor | New (in memory until the first Save), Open, Save, Save as, Check; the tree shows the open recipe with referenced recipes expanded and overrides applied (grey inherited, blue overridden); select a row to edit `alias`, `dynamic_map`, `static_args`, `output_map` |
| Edit of an inherited row | becomes an override in the nearest node of the file; a composite that is a ref or inherited is copied into the file first (asked) |
| Source, Timeline, Values | the YAML (or a leaf's Python) as text; what each node reads and gives with the context after it; the roots of the `${...}` interpolations |
| Remove node / Delete | removes a node; on an override, reverts it |
| Save | checks the recipe with `load()` and rewrites the catalogue |
| Right | the selected node's description and the timeline |

## Catalogue

`python -m guide_ex.recipe catalogue` (from `guide_ex/`) rewrites [CATALOGUE.md](../CATALOGUE.md)
and `catalogue.json`: every `@node` leaf and library recipe with inputs, outputs, description,
source and users. `test_recipe_catalogue.py` fails while the files differ from a fresh render.

## Known gaps

- The `guard` recover trigger is refused ("not implemented yet").
- `solve.py` is documented as task-agnostic but holds block_bin constants: `REST` (rest pose) and
  the `robot_prim` rule `<profile>_rightfinger` in `context()`.
- `LEAF_PACKAGES` scans `sequences/` for `@node` classes, but none exist there.
- `ParallelExecuter` is not in the catalogue (not an `@node`).
- `setup.py` lists only `omegaconf` and `setuptools` in `install_requires`; `ruamel.yaml` (the editor) is declared in `package.xml` and `pixi.toml` only.
