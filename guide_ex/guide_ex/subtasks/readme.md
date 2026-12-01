# subtasks

> **Scope** - *For task authors.* The SUBTASK layer: a meaningful part of a task, such as picking
> an object up or placing it, made of sequences, steps and utilities. Up:
> [GUIDE-EX README](../../README.md). Across: [sequences](../sequences/readme.md),
> [tasks](../tasks/readme.md), [catalogue](../CATALOGUE.md).

The library's subtasks are YAML recipes in this folder (`<Name>.yaml`). A task adds its own
under its `config/recipes/`, for example cube_stack's `StackPick` (named `Pick` in its tree) and
`StackUnclutch`.

The list, with inputs, outputs, description and users, is in the generated
[catalogue](../CATALOGUE.md): rows with Level `SUBTASK`. Static-arg defaults and child lists are
in the recipe YAML files.

Retry demonstrations: `Pick` passes its approach and grasp poses through `MissPose` (values
`miss.pre_grasp`, `miss.grasp`), so a grasp can close on air and `NoGrasp` sends the caller to its
recovery; unset values leave the poses unchanged.

## Known gaps

- `RegraspTurned` hard-codes `resume_target: Pick`, so the subtask it recovers must be named
  `Pick` (cube_stack's `StackPick` carries that name for this reason).
- `Pick`, `Place` and `PlaceOn` embed cube-sized offsets in `static_args`; other objects override
  them.
