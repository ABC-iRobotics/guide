# guide_tasks

> **Scope** - *For task users and task authors.* Which tasks GUIDE ships and on which branch each
> lives, what a task package contains and how to add one. Source of truth: the packages under
> `guide_tasks/` and, for tasks on other branches, the branches linked below.

A task is an ordinary ROS 2 package: a scene (USD, a `Scene` class, four YAML files) and a
solver that runs a [GUIDE-EX](../guide_ex/README.md) tree. [`guide_core`](../guide_core/README.md)
loads the scene into Isaac Sim; the solver answers `generate_demonstration`.

## Task index

Branch rules: see *Branches* in the [root README](../README.md#branches). A task merges into
`dev` after it has produced a dataset of at least 100 episodes; its version is tagged
`<task>/vX.Y.Z` on its branch.

| Task | Robot | What | Where |
|---|---|---|---|
| [`block_bin`](block_bin/README.md) | Franka FR3 | put a block in a bin | `dev` (this tree) |
| [`cube_stack`](cube_stack/README.md) | Franka FR3 | stack four cubes in a drawn order, with procedure, task and subtask prompts | `dev` (this tree); developed on [`task/cube_stack`](https://github.com/ABC-iRobotics/guide/tree/task/cube_stack/guide_tasks/cube_stack) |
| `peg_transfer` | dVRK (da Vinci) | peg transfer | branch [`task/peg_transfer`](https://github.com/ABC-iRobotics/guide/tree/task/peg_transfer/guide_tasks/peg_transfer) |
| `libero` | Franka FR3 | LIBERO suites in Isaac | branch [`task/libero`](https://github.com/ABC-iRobotics/guide/tree/task/libero/guide_tasks/libero) |

`peg_transfer` and `libero` are not in this tree; check out their branch to run them.

## What a task package contains

`block_bin` as the example:

```
guide_tasks/block_bin/
|-- block_bin/
|   |-- scene.py              Scene(SceneOrchestrator): the task's hooks into the simulator
|   `-- solve_task.py         hooks for guide_ex.recipe.solve; the generate_demonstration service
|-- config/
|   |-- recipes/Episode.yaml  the GUIDE-EX tree
|   |-- variants/             --recipe names (planned misses)
|   |-- init.yaml             USD, robot, cameras, dataset features
|   |-- randomize.yaml        what is randomized each episode (+ the zone grid)
|   |-- reset.yaml            where everything goes on Reset
|   `-- success.yaml          the success check
|-- launch/bringup.launch.py  the solver per scene
|-- assets/                   the scene USD and its parts
|-- test/                     ament lint tests; test_dry_run.py: the tree on a fake robot
|-- package.xml
`-- setup.py
```

| File | Read by | Contract |
|---|---|---|
| `config/init.yaml` | GUIDE at `Register` | scene, robots, cameras, dataset: [init.yaml reference](../docs/block_bin/init.md) |
| `config/randomize.yaml`, `reset.yaml` | GUIDE at `Randomize` / `Reset` | [instruction files](../docs/block_bin/instructions.md); zones: [zoned randomization](../docs/design/zoned-randomization.md) |
| `config/success.yaml` | GUIDE at `IsSuccess` | the same instruction format |
| `block_bin/scene.py` | GUIDE | a `SceneOrchestrator` subclass named `Scene` |
| `config/recipes/*.yaml`, `solve_task.py` | the solver | GUIDE-EX recipes: [execution model](../docs/guide_ex/execution-model.md) |

## Adding a task

1. Copy the closest package (`block_bin` for a new scene, `cube_stack` for a multi-step
   procedure) under a new name and rename the package in `package.xml`, `setup.py`, `setup.cfg`
   and `resource/`.
2. Provide the scene: a USD in `assets/` (or `usd_path: package://<pkg>/<path>` to reuse
   another task's) and the four YAMLs. Write `Scene` for the draws, the task prompt and the zone
   target.
3. Write the tree as a recipe. Before adding any node or recipe, reuse or parametrise what
   `guide_ex` already has ([catalogue](../guide_ex/guide_ex/CATALOGUE.md)); add a task-local one
   only when none fits.
4. Build and run: `colcon build --packages-select <task>`, register with
   `ros2 service call /Sim_0/Register guide_msgs/srv/RegisterScene "{path: '<task>'}"`, launch
   its bring-up, call `generate_demonstration`.
5. A new task lives on its own `task/<name>` branch off `dev` until it has recorded a dataset
   of at least 100 episodes.

Full walk-through: [Writing and running a task](../docs/block_bin/block_bin.md).

## Known gaps

- Only `block_bin` and `cube_stack` are present on this branch; `peg_transfer` and `libero`
  have no README linked from here because they are not in this tree.
