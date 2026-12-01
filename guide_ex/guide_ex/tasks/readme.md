# tasks

> **Scope** - *For task authors.* The TASK layer: one transfer or machine operation, such as
> moving a cube into a bin, made of subtasks. It sits below the organisation's PROCEDURE and
> SERVICE. Up: [GUIDE-EX README](../../README.md). Across:
> [subtasks](../subtasks/readme.md), [recipe](../recipe/README.md), [catalogue](../CATALOGUE.md).

The library's tasks are YAML recipes in this folder. A task package's top recipe is its
`config/recipes/Episode.yaml`; block_bin's is `ref: PickAndPlace` with overrides.

| Recipe | Inputs | Outputs | Children | Does |
|---|---|---|---|---|
| `PickAndPlace` | `robot`, `sim_namespace`, `scene_namespace`, `scene_id`, `robot_prim`, `target`, `goal`, `rest_pose`, `dataset_path`; value `episode.fresh` (default true), `episode.camera_hold`, `episode.hold_seconds` | none | `Unclutch` (`GoToRest`, only when `episode.fresh`), `StartEpisode`, `GetTargetPose` (`TopDownPose`), `CameraHold`, `Pick` (recover: `RegraspTurned` as `PickRecovery`), `Place`, `Return` (`GoToRest`), `CheckSuccess`, `StopEpisode` | put the target into the goal container as one recorded episode |
| `PutOn` | `robot`, `sim_namespace`, `scene_namespace`, `scene_id`, `robot_prim`, `target`, `top`, `support`, `pick`, `place`, `rest_pose`, `scene_pose_inv` | none | `AnnouncePick` (`SetPrompt`), `GetTargetPose` (`TopDownPose`), `Pick`, `PlaceOn` | put the target (`top`, once held) on a support; no recording, the episode around it is the task's |

A task fits the grasp to its object by overriding nodes by dotted path, for example `PutOn`'s
`GetTargetPose.GripperDown`, `Pick.CloseGripper` and `PlaceOn.MeasureSupport.GripperDown`
(`overrides:`, [recipe README](../recipe/README.md#overrides)).

## Known gaps

- The generic solver (`recipe/solve.py`) fills `rest_pose` with block_bin's constant (`REST`).
