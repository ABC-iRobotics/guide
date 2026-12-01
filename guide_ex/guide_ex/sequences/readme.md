# sequences

> **Scope** - *For task authors.* The SEQUENCE layer: a trajectory or an evasion within a
> subtask, made of steps and utilities. Up: [GUIDE-EX README](../../README.md). Across:
> [steps](../steps/readme.md), [subtasks](../subtasks/readme.md), [catalogue](../CATALOGUE.md).

All five library sequences are YAML recipes in this folder. There is no Python sequence leaf; one
would go here, registered with `@node` (`recipe.registry.LEAF_PACKAGES` already scans this
folder). A task adds its own sequences under its `config/recipes/`, for example block_bin's
`ClearanceTargetPose`.

| Recipe | Kind | Inputs | Outputs | Does | Used by |
|---|---|---|---|---|---|
| `TopDownPose` | CompositeNode | `robot`, `sim_namespace`, `scene_namespace`, `prim`; static `in_frame=false`, `heading_axis=x`, `symmetry=4`, `grip` (gripper down); `frame_inv` when `in_frame` | `pose` | a prim's pose as a top-down grasp: `GetPrimPose`, optional `InFrame` (`TransformPose`), `Flatten` (`ProjectRotationToBaseZ`, `heading_axis` `auto` picks the flattest axis), `Symmetrise` (`ReduceRotationToSymmetry`), `GripperDown` (`TransformPose` by `grip`) | `PickAndPlace`, `Place`, `PlaceOn`, `PutOn`, `RegraspTurned` |
| `CarryToSupport` | CompositeNode, condition `holding` | `robot`, `robot_prim`, `scene_namespace`, `sim_namespace`, `support_pose`, `top` | none | go 0.1665 m over the support's pose (10 cm over where the cube rests) with a `RetryViaHome` recovery, check `IsPrimClashing`, `NodeException` `DroppedInTransit` unless still held | `PlaceOn` |
| `Release` | CompositeNode | `robot`, `support`, `support_pose`, `over_support_pose`; values `miss.pre_place`, `miss.place`, `miss.seed` | none | pre-place pose 0.1065 m and place pose 0.0665 m over the support (each through `MissPose`), move to pre-place, lower slowly, open (`SetGripperState` width 0.04), settle 1 s, rise to `over_support_pose`; each move recovers through `RetryViaHome` | `PlaceOn` |
| `RetreatViaRest` | RecoveryNode, `resume_target: CheckClash` | `robot`, `rest_pose` | none | `Pick`'s recovery when the straight lift cannot run: up through the high rest pose, then resume at the grasp check | `Pick` |
| `RetryViaHome` | RecoveryNode, `max_retries: 2` | `robot`; static `back=false`; `back_over` when `back` | none | recover a refused move: `MoveHome` (`ToHome`), then with `back: true` move back over `back_over` (`BackOver`), then the caller's `resume_target` retries the move | `CarryToSupport`, `GoToRest`, `Release` |

`RetryViaHome` takes its `resume_target` and `max_retries` from the `recover:` item that refs it:

```yaml
recover:
  - {fail: any, node: {ref: RetryViaHome, alias: RestViaHome, resume_target: MoveToRest, max_retries: 1}}
```

## Known gaps

- `RetreatViaRest` hard-codes `resume_target: CheckClash`, a child name that only `Pick` has; a
  caller without that child is refused at load.
- Heights in `CarryToSupport` and `Release` are cube-sized constants (a 0.0515 m cube); a task
  with another object overrides the `TransformPose` children.
