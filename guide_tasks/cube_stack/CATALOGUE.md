# cube_stack catalogue

> **Scope** - *For task authors* who pick a recipe or a variant for the `cube_stack` task.
> It lists every choosable item of this task, one row each. Source of truth:
> `config/recipes/*.yaml` (recipes) and `config/variants/*.yaml` (variants). Purpose, settings
> and the recipe tree are in the [README](README.md).

## Recipes

Files in `config/recipes/`, loaded by `solve_task` on guide_ex's library (9 files). "Used by"
names the node that references the recipe; `solve_task` is the serving hook module.

| Name (node) | Level | File | What it does | Used by |
|---|---|---|---|---|
| `StackingDemonstration` | PROCEDURE | `Episode.yaml` | Setup, recording start, then `BuildTower`, or `AlreadyStacked` (fails) if the tower already stands | `solve_task` |
| `Unclutch` | SUBTASK | `StackUnclutch.yaml` | Home joints, then a pose about 10 cm lower, offset and turned per episode (`${unclutch.*}`), hand opened | `Episode.yaml` |
| `BuildTower`, `NextCube` | PROCEDURE, TASK | `BuildTower.yaml` | The loop: each pass measures the tower, `NoDrop` fails the episode if the count of standing cubes falls, then `Finish` or `StackPutOn`; `max_loops: ${tower.max_loops}` | `Episode.yaml` |
| `MeasureTower` (`GetPrimPoses`) | leaf | `MeasureTower.yaml` | Poses of the cubes in `order` into `tower_poses` | `Episode.yaml`, `BuildTower.yaml`, `SceneOracle.yaml` |
| `TowerHeight` (`ChainLength`) | leaf | `TowerHeight.yaml` | `built` (cubes standing on each other from the bottom) and `done`, tolerance `${tower.stacked}` | `Episode.yaml`, `BuildTower.yaml`, `SceneOracle.yaml` |
| `PutOn` | TASK | `StackPutOn.yaml` | Selects the cube, support and prompts (`GetItem`), locates the cube (`TopDownPose`), tilts the grasp, runs `StackPick` and the library `PlaceOn`, with the recover lists; overrides `PlaceOn.MeasureSupport` for free-yaw placing | `BuildTower.yaml` |
| `Pick` | SUBTASK | `StackPick.yaml` | Open hand, face the narrow side toward the tower, 27.5 cm over the cube, 6 cm hover, slow descent to 1 cm, close to 0.01 m per finger, lift, fail `NotHolding` unless the fingers touch the cube | `StackPutOn.yaml` |
| `Finish` | TASK | `Finish.yaml` | `Return home.` prompt, `GoHome`, 2 s settle, `CheckSuccess`, `StopEpisode` | `BuildTower.yaml` |
| `SceneOracle` | SUBTASK | `SceneOracle.yaml` | Measurement tree for `cube_stack.oracle`; not part of the episode | `cube_stack.oracle` |

## Variants

Files in `config/variants/` (5 files), chosen with `--recipe NAME[,NAME...]` (default
`flawless`); several names are taken in turn, one per episode. Form `fixed` sets `miss`
directly; `planned` draws failures per episode from `failures` and `stages`.

| Name | Form | What changes |
|---|---|---|
| `flawless` | fixed, `miss: {}` | No planned miss |
| `light_fail` | fixed | Pre-grasp and pre-place may end off the goal (the descent corrects them); the release lands 1.2-1.8 cm off, the cube stands askew, tolerance tightened to 8 mm, the loop places it again |
| `hard_fail` | fixed | Grasp closes on air 4.5-6 cm beside the cube (`Regrasp`); release 3-4 cm off, the cube falls, the loop picks it up again |
| `retry` | planned | Every episode fails 1-3 times (40/35/25 %) at distinct cells: `pick_aim`, `air_grasp`, `place_aim`, `askew`, `fall` |
| `retry_mixed` | planned | As `retry` without the aim stages; 40 % of episodes do not fail (counts 0-3, weights 0.40/0.30/0.20/0.10) |
