# subtasks

> **Scope** - *For task authors.* The SUBTASK layer: a meaningful part of a task, such as picking
> an object up or placing it, made of sequences, steps and utilities. Up:
> [GUIDE-EX README](../../README.md). Across: [sequences](../sequences/readme.md),
> [tasks](../tasks/readme.md), [catalogue](../CATALOGUE.md).

The library's five subtasks are YAML recipes in this folder. A task adds its own under its
`config/recipes/`, for example cube_stack's `StackPick` (named `Pick` in its tree) and
`StackUnclutch`.

| Recipe | Kind | Inputs | Outputs | Does | Used by |
|---|---|---|---|---|---|
| `Pick` | CompositeNode, condition `grasp_success` | `robot`, `sim_namespace`, `scene_namespace`, `robot_prim`, `target`, `cube_pose`, `rest_pose`; static `approach` (10 cm), `grasp` (1 cm), `lift` (20 cm), `settle=0.5`, `grasp_speed=0.2`; values `miss.pre_grasp`, `miss.grasp`, `miss.seed` | `grasp_success` | approach over the target, descend to grasp, close (width 0.01), wait, lift (recovering through `RetreatViaRest`), check `IsPrimClashing`; `NodeException` `NoGrasp` unless the fingers hold it | `PickAndPlace`, `PutOn` |
| `Place` | CompositeNode | `robot`, `sim_namespace`, `scene_namespace`, `goal` | none | drop what is held into the goal container: `TopDownPose` of `goal`, 15 cm over it, open, wait 0.5 s | `PickAndPlace` |
| `PlaceOn` | CompositeNode | `robot`, `sim_namespace`, `scene_namespace`, `scene_id`, `robot_prim`, `scene_pose_inv`, `top`, `support`, `place` | none | announce `place` (`SetPrompt`), measure the support (`TopDownPose`, `in_frame`, `heading_axis: auto`), `CarryToSupport`, `Release` | `PutOn` |
| `GoToRest` | CompositeNode | `robot`, `rest_pose`; static `release=false`, `drop` (0.1 m lower), `settle=1.0`, `perturb=false` | none | move to the rest pose (recovering through `RetryViaHome`, one retry), settle; with `release`, also drop lower and open the hand | `PickAndPlace` |
| `RegraspTurned` | RecoveryNode, `resume_target: Pick` | `robot`, `sim_namespace`, `scene_namespace`, `target`; static `turn` (90 deg about z) | `cube_pose` | a failed `Pick`'s recovery: measure the target again, open, turn the grasp by `turn`; the parent resumes at `Pick` | `PickAndPlace` |

Retry demonstrations: `Pick` passes its approach and grasp poses through `MissPose` (values
`miss.pre_grasp`, `miss.grasp`), so a grasp can close on air and `NoGrasp` sends the caller to its
recovery; unset values leave the poses unchanged.

## Known gaps

- `RegraspTurned` hard-codes `resume_target: Pick`, so the subtask it recovers must be named
  `Pick` (cube_stack's `StackPick` carries that name for this reason).
- `Pick`, `Place` and `PlaceOn` embed cube-sized offsets in `static_args`; other objects override
  them.
