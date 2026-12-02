# tasks

> **Scope** - *For task authors.* The TASK layer: one transfer or machine operation, such as
> moving a cube into a bin, made of subtasks. It sits below the organisation's PROCEDURE and
> SERVICE. Up: [GUIDE-EX README](../../README.md). Across:
> [subtasks](../subtasks/readme.md), [recipe](../recipe/README.md), [catalogue](../CATALOGUE.md).

The library's tasks are YAML recipes in this folder (`<Name>.yaml`). A task package's top recipe
is its `config/recipes/Episode.yaml`; block_bin's is `ref: PickAndPlace` with overrides.

The list, with inputs, description and users, is in the generated [catalogue](../CATALOGUE.md):
rows with Level `TASK`. Static-arg defaults, recipe values and child lists are in the recipe YAML
files.

A task fits the grasp to its object by overriding nodes by dotted path, for example `PutOn`'s
`GetTargetPose.GripperDown`, `Pick.CloseGripper` and `PlaceOn.MeasureSupport.GripperDown`
(`overrides:`, [recipe README](../recipe/README.md#overrides)).

## Known gaps

- The generic solver (`recipe/solve.py`) fills `rest_pose` with block_bin's constant (`REST`).
