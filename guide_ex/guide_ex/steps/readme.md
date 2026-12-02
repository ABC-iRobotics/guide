# steps

> **Scope** - *For task authors and GUIDE developers.* The STEP layer: one motion, gripper
> command or scene query each, carried out by basic software (PRIMITIVE: MoveIt or the OSC
> controller, the gripper action, the simulator's ROS services). Up:
> [GUIDE-EX README](../../README.md). Across: [sequences](../sequences/readme.md),
> [utility](../utility/readme.md), [catalogue](../CATALOGUE.md).

## Contents

Leaves are `BaseNode` classes at `Layer.STEP`, registered with `@node`; they live in
`manipulation/`, `end_effector/` and `simulation/` (the Isaac-specific ones under
`simulation/isaac/`). Recipes are YAML presets of those leaves in this folder, named by file stem
(`MoveHome.yaml`, `CheckSuccess.yaml`); both load at level STEP.

The list of nodes, with inputs, outputs, description, source file and users, is in the generated
[catalogue](../CATALOGUE.md): rows with Level `STEP`. A recipe's `${robot.home}` comes from
`recipe.robot_values` ([recipe README](../recipe/README.md#values)); the recipe YAML files hold
the details the catalogue shortens.

## Known gaps

- The Isaac-specific leaves sit under `simulation/isaac/`; `GetPrimPose` and siblings annotate
  `robot` as `Node` although they need a `ROS2Robot`.
- Leaf docstrings carry no class-level description, so the catalogue shows the first paragraph of
  `run()`'s docstring.
