# steps

> **Scope** - *For task authors and GUIDE developers.* The STEP layer: one motion, gripper
> command or scene query each, carried out by basic software (PRIMITIVE: MoveIt or the OSC
> controller, the gripper action, the simulator's ROS services). Up:
> [GUIDE-EX README](../../README.md). Across: [sequences](../sequences/readme.md),
> [utility](../utility/readme.md), [catalogue](../CATALOGUE.md).

## Leaves

All are `BaseNode` classes at `Layer.STEP`, registered with `@node`.

| Node | File | Inputs (default) | Outputs | Does |
|---|---|---|---|---|
| `MoveToCartesianPose` | `manipulation/cartesian_move.py` | `robot`, `target_pose`, `speed=1.0`, `cartesian=False`, `min_fraction=0.95`, `perturb=False`, `precise_end=True`, `aim=False` | none | Cartesian move. `speed` is MoveIt's velocity scale or, with controller oscbf, a cruise speed of `speed` x 0.5 m/s. `cartesian` asks for a straight line; with MoveIt a line computable for less than `min_fraction` is refused before the arm moves. `perturb` adds an aim error (DART-style), `precise_end=False` skips settling so the next pose move blends in, `aim` (with `precise_end` false) misses horizontally and the next move corrects it; these three act only with the robot's motion noise on (controller oscbf) |
| `MoveToJointConfiguration` | `manipulation/joint_move.py` | `robot`, `target_configuration`, `speed=1.0` | none | joint move; the configuration is keyed `"<joint>.pos"`, every arm joint |
| `SetGripperState` | `end_effector/gripper_control.py` | `robot`, `gripper_goal_pos=None`, `width=None` | none | `gripper_goal_pos` maps gripper joints to targets; `width` instead sets the first gripper joint |
| `GetPrimPose` | `simulation/isaac/prim.py` | `robot`, `sim_namespace`, `scene_namespace`, `prim_path` | `pose` | a prim's pose in the robot's base frame |
| `GetPrimPoses` | `simulation/isaac/prim.py` | `robot`, `sim_namespace`, `scene_namespace`, `prim_paths` | `poses` | the same for several prims, in order; FAILURE if one is missing |
| `IsPrimClashing` | `simulation/isaac/prim.py` | `robot`, `sim_namespace`, `scene_namespace`, `prim1_path`, `prim2_path` | `has_collided` | whether the simulator finds the two bounding boxes clashing |
| `IsTaskSuccessful` | `simulation/success.py` | `robot`, `sim_namespace`, `scene_id` | `success`, `reason` | asks the scene's success criterion; a criterion that does not hold is PERFECT with `success` false |

## Recipes

YAML presets of the leaves above, in this folder; both load at level STEP.

| Recipe | Inputs | Outputs | Does |
|---|---|---|---|
| `MoveHome` | `robot`, `${robot.home}` | none | `MoveToJointConfiguration` to the robot's home joints at speed 1.0: the one well-posed start for a 7-DoF arm |
| `CheckSuccess` | `robot`, `scene_id`, `sim_namespace` | `task_success`, `task_reason` | `IsTaskSuccessful` with outputs renamed; `StopEpisode` saves on `task_success` |

`${robot.home}` comes from `recipe.robot_values` ([recipe README](../recipe/README.md#values)).
The generated [catalogue](../CATALOGUE.md) lists the same nodes with their users.

## Known gaps

- The Isaac-specific leaves sit under `simulation/isaac/`; `GetPrimPose` and siblings annotate
  `robot` as `Node` although they need a `ROS2Robot`.
- Leaf docstrings carry no class-level description, so the catalogue shows the first paragraph of
  `run()`'s docstring.
