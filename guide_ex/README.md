# GUIDE-EX

> **Scope** - *For task authors and GUIDE developers.* What GUIDE-EX is, how its node tree is
> layered and run, how recipes build trees, how failures recover, and where each node lives.
> Source of truth: `guide_ex/guide_ex/core` (execution), `guide_ex/guide_ex/recipe` (loader,
> registry, solver, editor), the level folders `steps`, `sequences`, `subtasks`, `tasks`,
> `utility`. Part of [GUIDE](../README.md); the documentation map is [docs/README.md](../docs/README.md).

GUIDE-EX (*EX* for execution) is GUIDE's task layer: a demonstration is a tree of nodes, one
layer per scale of meaning, written as YAML recipes and run by plain Python objects. The nodes are
not ROS 2 nodes: a tree runs synchronously on the calling thread and reaches the simulator only
through the robot object in its context. The full execution model (constructor parameters, the
map-in/run/map-out cycle, layer rules) is in
[docs/guide_ex/execution-model.md](../docs/guide_ex/execution-model.md); this README does not
repeat it.

## Contents

| Folder | Holds | Readme |
|---|---|---|
| `guide_ex/core` | `BaseNode`, `CompositeNode`, `RecoveryNode`, `ParallelExecuter`, events | [core](guide_ex/core/readme.md) |
| `guide_ex/recipe` | YAML loader, `@node` registry, solver, catalogue, editor | [recipe](guide_ex/recipe/README.md) |
| `guide_ex/steps` | STEP leaves and recipes | [steps](guide_ex/steps/readme.md) |
| `guide_ex/sequences` | SEQUENCE recipes | [sequences](guide_ex/sequences/readme.md) |
| `guide_ex/subtasks` | SUBTASK recipes | [subtasks](guide_ex/subtasks/readme.md) |
| `guide_ex/tasks` | TASK recipes | [tasks](guide_ex/tasks/readme.md) |
| `guide_ex/utility` | UTILITY leaves and recipes | [utility](guide_ex/utility/readme.md) |
| `guide_ex/CATALOGUE.md` | generated list of every leaf and library recipe | [CATALOGUE.md](guide_ex/CATALOGUE.md) |
| `guide_ex/core/CATALOGUE.md`, `guide_ex/recipe/CATALOGUE.md` | hand-written: composite kinds, modes, enums, events; CLI, recover triggers | [core](guide_ex/core/CATALOGUE.md), [recipe](guide_ex/recipe/CATALOGUE.md) |
| `test` | pytest suite | below |

## Layers

Scale of meaning, highest first. The organisation owns SERVICE and PROCEDURE; GUIDE-EX owns TASK
to STEP plus UTILITY; software and physics own the rest (`core.states.Layer`).

| Level | Value | Meaning | Recorded language level |
|---|---|---|---|
| SERVICE | 7 | the organisation's offer | none |
| PROCEDURE | 6 | the whole job, e.g. "Stack the cubes." | `procedure` style |
| TASK | 5 | one transfer or machine operation, e.g. "Put the red cube on the blue cube." | LeRobot `task` |
| SUBTASK | 4 | a meaningful part of a task: pick, place, return home | `subtask` style |
| SEQUENCE | 3 | a trajectory or an evasion within a subtask | none |
| STEP | 2 | one motion, gripper command or scene query | none |
| PRIMITIVE | 1 | the software below a step: the robot's controller (OSCBF in the physics step, or MoveIt under `controller: moveit`), the gripper action, simulator services | none |
| PHYSICAL_PROCESS | 0 | contact, gravity, the object moving | none |
| UTILITY | -1 | moves no robot: pose math, waits, prompts, recording | none |

Node kinds:

- Leaf: a Python class registered with `@node` (`guide_ex.recipe.node`), at a fixed level.
- `CompositeNode`: runs `children` in order in one `mode`: `normal`; `condition` (then
  `true_branch` or `false_branch` by `condition_expr`); `loop` (children again until
  `condition_expr` holds, at most `max_loops`, default 10).
- `RecoveryNode`: a composite named in a child's `recover:` item; resumes its parent at
  `resume_target`.
- `ParallelExecuter`: runs `branches` at once, one thread each ([core](guide_ex/core/readme.md)).

The composite modes, enum values and event kinds are in the [core catalogue](guide_ex/core/CATALOGUE.md).

### Hierarchy rule

A child sits strictly below its parent. Exactly three exceptions exist:

1. UTILITY. A UTILITY leaf runs nothing and may sit anywhere. A `ParallelExecuter` ranks as its
   branches: each branch must stand strictly below the executer's parent.
2. A recovery node (the `node` of a `recover:` item) may sit at its parent's level.
3. A `true_branch` or `false_branch` may sit at its parent's level.

`recipe.load()` checks the whole tree, overrides applied, and raises `RecipeError` naming the node
path when the rule breaks. `CompositeNode.__init__` repeats the check as `ValueError`.

```mermaid
flowchart TD
    P["StackingDemonstration (PROCEDURE, condition)"] -->|true| B["BuildTower (PROCEDURE, loop)"]
    P -->|false| X["AlreadyStacked (UTILITY, NodeException)"]
    B --> N["NextCube (TASK, condition)"]
    N -->|true| F["Finish (TASK)"]
    N -->|false| T["PutOn (TASK)"]
    T --> S["Pick, PlaceOn (SUBTASK)"]
    S --> Q["LocateCube, CarryToSupport, Release (SEQUENCE)"]
    Q --> E["MoveToCartesianPose, SetGripperState (STEP)"]
```

The diagram is `guide_tasks/cube_stack/config/recipes` (`Episode.yaml`, `BuildTower.yaml`): a
procedure continues as a loop through a same-level `true_branch`, and a task-level choice runs one
of two tasks through branches (exceptions 3). Names under SUBTASK are the library's
(`subtasks/Pick.yaml`, `subtasks/PlaceOn.yaml`) or the task's own.

## Recipes

A recipe is a YAML file holding one node. The library's recipes sit beside the leaves of their
level, one per `<level folder>/<Name>.yaml`, named by file stem; a task adds its own under
`guide_tasks/<task>/config/recipes/`, whose top file is `Episode.yaml`. Full format, `ref`
resolution, `overrides`, `${...}` values and the solver: [recipe README](guide_ex/recipe/README.md).

A task reuses the library by reference and overrides what differs, for example block_bin's whole
episode (`guide_tasks/block_bin/config/recipes/Episode.yaml`):

```yaml
ref: PickAndPlace
overrides:
  Pick: {ref: Pick, static_args: {lift: {position: [0.0, 0.0, 0.28]}}}
  GetTargetPose: {ref: ClearanceTargetPose}
```

Before adding a node or recipe, run the reuse gate (parametrise an existing node, then compose
existing ones, then design a generic one); the [catalogue](guide_ex/CATALOGUE.md) lists what exists.

## Node lifecycle and recovery

Per node, `BaseNode.execute` maps the parent context into `run()` arguments (`dynamic_map`,
`static_args`), calls `run()`, and maps outputs back (`output_map`). A composite runs its
children, merges each child's outputs into its context, and returns `DemoStatus.PERFECT` or
`FAILURE` (`RECOVERY` exists in the enum, no code sets it).

```mermaid
flowchart LR
    C[child runs] --> M{recover item matches?}
    M -->|no, FAILURE| A[parent FAILURE]
    M -->|no, PERFECT| N[next child]
    M -->|yes, retries left| R[RecoveryNode runs]
    M -->|yes, none left| A
    R -->|success| U[resume at resume_target]
    R -->|failure| A
```

A child names its recoveries in a `recover:` list on its entry in the parent's `children`:

```yaml
children:
  - ref: MoveToCartesianPose
    alias: MoveToRest
    dynamic_map: {robot: robot, target_pose: rest_pose}
    recover:
      - {fail: any, node: {ref: RetryViaHome, alias: RestViaHome, resume_target: MoveToRest, max_retries: 1}}
  - ref: Pick
    recover:
      - {post: grasp_success, node: {ref: RegraspTurned, alias: PickRecovery}}
```

The triggers (`fail: any`, `fail: "<text>"`, `post: "<expr>"`, the refused `guard`) and the `node` key are listed in the [recipe catalogue](guide_ex/recipe/CATALOGUE.md#recover-triggers).

The first matching item runs. Retries (`max_retries` of its node, default 3) are counted per item
over the parent's whole run, loop passes included; spent retries end the parent in FAILURE, and a
later item is not tried. A failed recovery node fails the parent. The legacy
`fallbacks: {Child: node}` still loads as `recover: [{fail: any, node}]`.

Events while a tree runs (`core.events`): `fail:<path>` or `post:<path>` when an item triggers,
`recover:<path>` after its node succeeded, `miss:<path>[:<key>]` from `MissPose`; `<path>` is the
node names from the root joined by `:`. `solve.recorded_events` stamps them on the next recorded
frame. `solve.without_recoveries` strips recover items except those whose node name ends in
`Contact` or `ByJoints`. A policy takeover (`solve.takeover`, `core.composite_node.HandBackAfter`) enters the
tree at a subtask and raises `HandBack` once that subtask is accepted.

## Editor

```bash
cd guide_ex && python -m guide_ex.recipe edit
```

A tkinter recipe editor (needs `ruamel.yaml`; run from `guide_ex/` so it edits the source tree,
not the installed copy). Details: [recipe README](guide_ex/recipe/README.md#editor).
`python -m guide_ex.recipe catalogue` regenerates [CATALOGUE.md](guide_ex/CATALOGUE.md) and
`catalogue.json`.

## Tests

`guide_ex/test`, pytest. Run from `guide_ex/`:

```bash
pytest test
```

| Files | Cover |
|---|---|
| `test_recipe_loader.py`, `test_recipe_blocks.py`, `test_recipe_registry.py`, `test_recipe_library.py`, `test_recipe_put_on.py`, `test_recipe_motion_flags.py` | loading, errors, registry, every library recipe at its folder's level, the paper's Fig. 3 (`test/data/fig3_pick_and_place.yaml`) |
| `test_recipe_solve.py`, `test_recipe_editor.py`, `test_recipe_catalogue.py` | solver, editor, catalogue freshness |
| `test_recover.py`, `test_events.py`, `test_hand_back.py`, `test_parallel.py`, `test_node_fixes.py` | recovery, events, takeover, parallel execution |
| `test_cartesian_move.py`, `test_gripper_width.py`, `test_chain.py`, `test_clearance_yaw.py`, `test_miss_pose.py`, `test_recording.py` | single nodes |
| `test_copyright.py`, `test_flake8.py`, `test_pep257.py` | ament lint |

## Known gaps

- `DemoStatus.RECOVERY` is defined but never produced.
- The `guard` recover trigger is parsed and refused (`recipe.loader._recover`).
- A `loop` composite without `condition_expr`, or whose condition never holds, ends in FAILURE
  after `max_loops` passes.
- `ParallelExecuter` is built by `node_type: ParallelExecuter`, not `@node`, so
  [CATALOGUE.md](guide_ex/CATALOGUE.md) does not list it; see the
  [core catalogue](guide_ex/core/CATALOGUE.md#composite-kinds).
- CATALOGUE.md does not show recipe static_args defaults (catalogue.py); they are in the recipe
  YAML files under `guide_ex/guide_ex/<level folder>/`.
- `NodeException` has no docstring and takes `**kwargs`, so the loader's input check skips it and
  the catalogue shows an empty description.
- The package declares `console_scripts: []`; the solver and editor run as modules.
- Planned pages `docs/guide_ex/guide_ex.md` and `docs/guide_ex/steps.md` do not exist yet.
