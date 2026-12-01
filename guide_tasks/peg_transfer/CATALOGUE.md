# peg_transfer catalogue

> **Scope** - *For task authors* who pick a robot, recipe, variant or prompt of the
> `peg_transfer` task. It lists every choosable item of this task, one row each. Source of
> truth: `config/init.yaml` (robots), `config/recipes/*.yaml`, `config/variants/*.yaml`,
> `peg_transfer/solve_task.py` (`SUBTASKS`). Purpose, settings and the recipe tree are in the
> [README](README.md).

## Robots

Three robots, all in the scene USD (`robots.<name>.in_scene: true`). Robot profiles are
`guide_motion/guide_motion/robots/psm` and `.../ecm`.

| `init.yaml` key | Profile | Prim path | Joints in `default_joint_states` | Role |
|---|---|---|---|---|
| `psm1` | `psm` | `/PSM1/psm` | 6 arm + 2 jaws | giver or receiver; its pegs are 0-5, image right |
| `psm2` | `psm` | `/PSM2/psm` | 6 arm + 2 jaws | giver or receiver; its pegs are 6-11, image left |
| `ecm` | `ecm` | `/ECM/ecm` | 4 | holds the camera, no gripper; its joint targets are jittered per episode |

## Recipes

Files in `config/recipes/` (12 files), loaded from `Episode.yaml`. Arms are addressed by role
(`giver`, `receiver`). `Reach` and `Finish` are `ParallelExecuter` blocks inside `Transfer.yaml`
that run two of the recipes below, one arm each.

| Name (node) | Level | File | What it does | Used by |
|---|---|---|---|---|
| `PegTransfer` | PROCEDURE | `Episode.yaml` | Setup before the first frame, `Transfer`, then `CheckSuccess` and `StopEpisode` | `solve_task` |
| `Transfer` | TASK | `Transfer.yaml` | The block move: `Reach`, `PickBlock`, `LiftOff`, `HandOver`, `Finish`, `ReturnToStart`, with the recoveries | `Episode.yaml` |
| `GiverApproach` | SEQUENCE | `GiverApproach.yaml` | Giver opens its jaws and reaches the block | `Transfer.yaml` (`Reach`) |
| `ReceiverToExchange` | SEQUENCE | `ReceiverToExchange.yaml` | Receiver moves to the exchange point | `Transfer.yaml` (`Reach`) |
| `PickBlock` | SUBTASK | `PickBlock.yaml` | Closes the giver's jaws on the block and checks `IsHeld`, else `NotHolding` | `Transfer.yaml` |
| `LiftOff` | SUBTASK | `LiftOff.yaml` | Lifts the block off the peg | `Transfer.yaml` |
| `HandOver` | SUBTASK | `HandOver.yaml` | Level turn to the marker, receiver takes the block, giver lets go and backs off | `Transfer.yaml` |
| `GiverReturns` | SEQUENCE | `GiverReturns.yaml` | Giver back home by a pose move | `Transfer.yaml` (`Finish`) |
| `PlaceOnPeg` | SEQUENCE | `PlaceOnPeg.yaml` | Receiver turns down over the peg, touches, checks `OnPeg` (`IsSeated`), lowers, releases wide, retreats | `Transfer.yaml` (`Finish`) |
| `ReturnToStart` | SUBTASK | `ReturnToStart.yaml` | Receiver back home; by joints if the IK refuses the flipped wrist branch | `Transfer.yaml` |
| `OpenJaw` (`SetGripperState`) | leaf | `OpenJaw.yaml` | Opens a PSM's jaws to `${jaw.open}` | `GiverApproach.yaml`, `HandOver.yaml`, `PlaceOnPeg.yaml`, `Transfer.yaml` |
| `CloseJaw` (`SetGripperState`) | leaf | `CloseJaw.yaml` | Closes a PSM's jaws to `${jaw.closed}` | `PickBlock.yaml`, `HandOver.yaml` |

## Subtask prompts and recoveries

Prompts are `solve_task.SUBTASKS`; each recovery announces itself.

| Subtask prompt | Recipe | Recovery (name, retries, resumes at) |
|---|---|---|
| `Reach for the block.` / `Move to the exchange point.` | `GiverApproach` / `ReceiverToExchange` | `MoveToGraspContact`: descent stalled on contact, close there (1) |
| `Pick up the block.` | `PickBlock` | `Regrasp` (2, `PickBlock`): reopen, rise, back over the block, descend; prompt `Open and grasp it again.` |
| `Lift it off the peg.` | `LiftOff` | none |
| `Hand it over.` | `HandOver` | `Rereceive` (2, `Receive`): prompt `Open and take it again.`; `ApproachReceiveByJoints`, `MoveToReceiveContact`, `TurnLevelContact`, `GiverBacksOffContact` (1 each) |
| `Place it on the peg.` | `PlaceOnPeg` | `Replace` (2, `TouchPose`): prompt `Lift it and place it again.`; `TurnDownContact`, `LowerContact`, `SeatContact` (1 each) |
| `Return to start.` | `GiverReturns` / `ReturnToStart` | `ReceiverHomeByJoints` (1): move home by joints after the IK refused the pose |

## Variants

Files in `config/variants/` (4 files), chosen with `--recipe NAME[,NAME...]` (default
`flawless`). A planned miss hits a distinct (stage, slot) cell, once.

| Name | Misses per episode (weights) | What changes |
|---|---|---|
| `flawless` | none | `miss: {}`; runs without recoveries |
| `light_fail` | exactly 1 | One stage drawn at random, then its recovery |
| `mixed` | 0 / 1 / 2 (60 / 30 / 10 %) | Distinct stages, each recovered |
| `retry_mixed` | 1 / 2 (60 / 40 %) | Distinct stages, each recovered |

Stages of the planned variants (tip frames: x is the jaws' closing axis, y along the wall, z up
the shaft):

| Stage | `MissPose` target (recipe) | Offset | Result | Recovery |
|---|---|---|---|---|
| `grasp` | `grasp` (`GiverApproach`) | `y`, 18-22 mm | the jaws close past the wall's end, on air | `Regrasp` |
| `handover` | `receive` (`HandOver`) | `y`, 18-22 mm | the receiver closes on air | `Rereceive` |
| `place` | `place` (`PlaceOnPeg`) | `xy`, 4.5-5.5 mm | the hole is off the peg and the block lands on its top | `Replace` |
