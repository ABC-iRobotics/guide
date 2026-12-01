# GUIDE-EX

GUIDE-EX (version 2.1.0) turns a demonstration into a tree of nodes, one layer per level of
meaning, built from YAML recipes (`guide_ex.recipe.load`). Each layer has a folder with its
own readme: `guide_ex/steps`, `sequences`, `subtasks`, `tasks`, `utility`; the execution model
is in `guide_ex/core`, every leaf and library recipe in `guide_ex/CATALOGUE.md`.

## Layers and node types

| Level | Meaning | Language level (recorded prompt) |
|---|---|---|
| SERVICE | the organisation's offer | - |
| PROCEDURE | the whole job, e.g. "Stack the cubes." | `procedure` style |
| TASK | one transfer or machine operation, e.g. "Put the red cube on the blue cube." | LeRobot `task` |
| SUBTASK | a meaningful part of a task: pick, place, return home | `subtask` style |
| SEQUENCE | a trajectory or an evasion within a subtask | - |
| STEP | one motion, gripper command or scene query | - |
| PRIMITIVE, PHYSICAL_PROCESS | the software and physics below a step | - |
| UTILITY | moves no robot: pose math, waits, prompts, recording, checks | - |

Node types:

- leaf: a Python class registered with `@node`, at its class's level.
- `CompositeNode`: runs its `children` in order, in one `mode`: `normal`; `condition` (after
  the children, run `true_branch` or `false_branch` by `condition_expr`); `loop` (run the
  children again until `condition_expr` holds, at most `max_loops`).
- `RecoveryNode`: a composite run from a child's `recover:` list (below); it resumes its parent
  at `resume_target`.
- `ParallelExecuter`: runs `branches` at once, one thread each (`guide_ex/core/readme.md`).

### The hierarchy rule (strict)

Every plan follows the hierarchy: a child is strictly below its parent. There are exactly three
exceptions, and no others:

1. A UTILITY node ranks as the largest node it runs. A UTILITY leaf runs none, so it may sit
   anywhere. A `ParallelExecuter` ranks as its largest branch, so each branch must stand where
   the executer stands.
2. A recovery node (the `node` of a `recover:` item) may be at its parent's level.
3. A `true_branch`/`false_branch` may be at its parent's level. The branch carries on the
   parent's meaning, it does not nest a new one. This is how a procedure continues as a loop
   (`BuildTower` below) and how a task-level choice runs one of two tasks (`NextCube`).

`load()` checks the whole tree, overrides applied, and refuses a plan that breaks the rule with
a `RecipeError` naming the node and its path. The solver builds every tree through `load()`;
a `RecipeError` ends the run, it never counts as a failed attempt. A leaf's level is its
class's: a recipe cannot restate it.

## Example: cube_stack's episode tree

The tree `solve.build_tree` loads for a 4-cube tower, recovery nodes left out (`true:` and
`false:` mark branches). `[level, type]`; the loop body is shown once.

```text
StackingDemonstration  [PROCEDURE, CompositeNode, condition `not done`]
  Unclutch  [SUBTASK, CompositeNode, normal]
    MoveHome  [STEP, leaf MoveToJointConfiguration]
    UnclutchPose  [UTILITY, leaf TransformPose]
    UnclutchTurn  [UTILITY, leaf TransformPose]
    MoveToUnclutch  [STEP, leaf MoveToCartesianPose]
    OpenGripper  [STEP, leaf SetGripperState]
    OpenGripperSettle  [UTILITY, leaf WaitForSeconds]
  LocateScene  [SEQUENCE, CompositeNode, normal]
    GetScenePose  [STEP, leaf GetPrimPose]
    InvertScenePose  [UTILITY, leaf InvertPose]
  AnnounceFirst  [UTILITY, leaf SetPrompt]
  StartRecording  [UTILITY, leaf StartRecording]
  MeasureTower  [STEP, leaf GetPrimPoses]
  TowerHeight  [UTILITY, leaf ChainLength]
  true: BuildTower  [PROCEDURE, CompositeNode, loop `done`]
    NextCube  [TASK, CompositeNode, condition `done`]
      MeasureTower  [STEP, leaf GetPrimPoses]
      TowerHeight  [UTILITY, leaf ChainLength]
      TowerIntact  [UTILITY, leaf NoDrop]
      true: Finish  [TASK, CompositeNode, normal]
        AnnounceFinish  [UTILITY, leaf SetPrompt]
        GoHome  [SUBTASK, CompositeNode, normal]
          MoveToHome  [STEP, leaf MoveToCartesianPose]
          WaitForTower  [UTILITY, leaf WaitForSeconds]
        CheckSuccess  [STEP, leaf IsTaskSuccessful]
        StopRecording  [UTILITY, leaf StopRecording]
      false: PutOn  [TASK, CompositeNode, normal]
        NextTop  [UTILITY, leaf GetItem]
        NextSupport  [UTILITY, leaf GetItem]
        NextTask  [UTILITY, leaf GetItem]
        NextPick  [UTILITY, leaf GetItem]
        NextPlace  [UTILITY, leaf GetItem]
        NextSetDown  [UTILITY, leaf GetItem]
        AnnounceTask  [UTILITY, leaf SetPrompt]
        LocateCube  [SEQUENCE, CompositeNode, normal]
          GetPose  [STEP, leaf GetPrimPose]
          InFrame  [UTILITY, leaf TransformPose]
          Flatten  [UTILITY, leaf ProjectRotationToBaseZ]
          Symmetrise  [UTILITY, leaf ReduceRotationToSymmetry]
          GripperDown  [UTILITY, leaf TransformPose]
        TiltGrasp  [UTILITY, leaf TransformPose]
        Pick  [SUBTASK, CompositeNode, condition `holding`]
          AnnouncePick  [UTILITY, leaf SetPrompt]
          GetTowerPose  [STEP, leaf GetPrimPose]
          TowerInScene  [UTILITY, leaf TransformPose]
          GraspAlongTower  [UTILITY, leaf FaceNarrowSide]
          OverCubePose  [UTILITY, leaf TransformPose]
          MoveOverCube  [STEP, leaf MoveToCartesianPose]
          PreGraspPose  [UTILITY, leaf TransformPose]
          MissPreGrasp  [UTILITY, leaf MissPose]
          MoveToPreGrasp  [STEP, leaf MoveToCartesianPose]
          GraspPose  [UTILITY, leaf TransformPose]
          MissGrasp  [UTILITY, leaf MissPose]
          MoveToGrasp  [STEP, leaf MoveToCartesianPose]
          CloseGripper  [STEP, leaf SetGripperState]
          CloseGripperSettle  [UTILITY, leaf WaitForSeconds]
          LiftCube  [STEP, leaf MoveToCartesianPose]
          CheckHolding  [STEP, leaf IsPrimClashing]
          false: NotHolding  [UTILITY, leaf NodeException]
        PlaceOn  [SUBTASK, CompositeNode, normal]
          AnnouncePlace  [UTILITY, leaf SetPrompt]
          MeasureSupport  [SEQUENCE, CompositeNode, normal]
            GetPose  [STEP, leaf GetPrimPose]
            InFrame  [UTILITY, leaf TransformPose]
            Flatten  [UTILITY, leaf ProjectRotationToBaseZ]
            GetLikePose  [STEP, leaf GetPrimPose]
            LikeInFrame  [UTILITY, leaf TransformPose]
            CopyYaw  [UTILITY, leaf CopyYaw]
            Symmetrise  [UTILITY, leaf ReduceRotationToSymmetry]
            KeepTurn  [UTILITY, leaf ReduceRotationToSymmetry]
            GripperDown  [UTILITY, leaf TransformPose]
          CarryToSupport  [SEQUENCE, CompositeNode, condition `holding`]
            OverSupportPose  [UTILITY, leaf TransformPose]
            MoveOverSupport  [STEP, leaf MoveToCartesianPose]
            CheckStillHolding  [STEP, leaf IsPrimClashing]
            false: DroppedInTransit  [UTILITY, leaf NodeException]
          Release  [SEQUENCE, CompositeNode, normal]
            PlacePose  [UTILITY, leaf TransformPose]
            PrePlacePose  [UTILITY, leaf TransformPose]
            MissPrePlace  [UTILITY, leaf MissPose]
            MissPlace  [UTILITY, leaf MissPose]
            MoveToPrePlace  [STEP, leaf MoveToCartesianPose]
            LowerOntoSupport  [STEP, leaf MoveToCartesianPose]
            OpenGripper  [STEP, leaf SetGripperState]
            OpenGripperSettle  [UTILITY, leaf WaitForSeconds]
            RetreatFromTower  [STEP, leaf MoveToCartesianPose]
  false: AlreadyStacked  [UTILITY, leaf NodeException]
```

- `StackingDemonstration` (PROCEDURE, condition): setup, recording start and the first prompt,
  then `BuildTower` unless the tower already stands.
- `BuildTower` (PROCEDURE, loop until `done`): the same procedure, continued as a loop. One
  composite has one mode, so the setup-and-check and the loop are two nodes at one level.
- `NextCube` (TASK, condition `done`): one pass of the loop is one task. It measures the tower
  and runs either `PutOn` (the next placement) or `Finish` ("Return home."), both TASK.
- `PutOn` -> `Pick`, `PlaceOn` (SUBTASK) -> `LocateCube`, `MeasureSupport`, `CarryToSupport`,
  `Release` (SEQUENCE) -> steps and utilities.

## Recoveries and events

### Recover lists

A child names its own recoveries: a `recover:` list on its entry in the parent's `children`.
Each item has one trigger and the `node` (a `RecoveryNode`) that fixes it, with a one-line
comment saying which case it covers and what the fix is:

```yaml
children:
  - ref: MoveToCartesianPose
    alias: MoveToRest
    dynamic_map: {robot: robot, target_pose: rest_pose}
    recover:
      # no straight-line IK from a wrist at its limits: home by joints, retry once
      - {fail: any, node: {ref: RetryViaHome, alias: RestViaHome, resume_target: MoveToRest, max_retries: 1}}
  - ref: Pick
    recover:
      # e.g. lifted without the target (grasp_success false): turn the grasp 90 deg, pick again
      - {post: grasp_success, node: {ref: RegraspTurned, alias: PickRecovery}}
```

- Triggers: `fail: any` (any FAILURE) or `fail: "<text>"` (the failure's `error_message` holds
  the text; a composite passes its failed child's message up); `post: "<expression>"` (a Python
  expression over the parent's context, the child's outputs included, read after a PERFECT
  result; recover when it is false). `guard` (a check before the child runs) is reserved: the
  loader refuses it until it is implemented.
- The recovery node reads what it needs from the context and measures the rest itself (a fresh
  pose, the gripper state): the failed child hands it nothing.
- Order: the first item whose trigger matches runs. Its retries are its own (`max_retries` of its
  node, counted over the parent's whole run). Spent retries end the parent in FAILURE; a later
  item is not tried. A failed recovery node also fails the parent.
- After the node the parent resumes at its `resume_target`, a sibling of the child.
- Legacy: a parent's `fallbacks: {Child: node}` still loads, as `recover: [{fail: any, node}]`
  on that child.
- Events: `fail:<path>` or `post:<path>` when an item triggers, `recover:<path>` once its node
  succeeded (`<path>` = the node names from the root, `:`-joined). `MissPose` reports
  `miss:<path>[:<key>]`.
- `solve.without_recoveries` drops every item but those whose node name ends in a kept suffix
  (`Contact`, `ByJoints`).

