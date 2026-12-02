# block_bin catalogue

> **Scope** - *For task users and authors.* The recipes and variants (`--recipe` names) the
> `block_bin` package offers. Hand-written; source of truth: `config/recipes/*.yaml` and
> `config/variants/*.yaml`. Back to the [block_bin README](README.md).

## Recipes

| Recipe | Level | What it is |
|---|---|---|
| `config/recipes/Episode.yaml` | TASK | the tree: guide_ex's `PickAndPlace` with overrides: a 28 cm lift in `Pick`, a -90 degree regrasp turn in `PickRecovery`, and `ClearanceTargetPose` as `GetTargetPose` (also inside `PickRecovery`) |
| `config/recipes/ClearanceTargetPose.yaml` | SEQUENCE | the library's top-down pose with the finger axis chosen for the most room to the other blocks |

## Variants

`solve_task --recipe NAME[,NAME...]` takes these, one file each in `config/variants/`; a list is
taken in turn.

| Name | What it does |
|---|---|
| `flawless` | no planned misses; a failing step discards the episode (recoveries stripped, Contact closes kept) |
| `light_fail` | one planned miss: the pre-grasp hover beside the block (`pick_aim`, 1-2.5 cm in x/y); the descent corrects it |
| `retry` | one planned miss: the grasp beside the block along the fingers' free axis (`air_grasp`, 4.5-6 cm); the hand closes on air and `PickRecovery` retries |
| `retry_mixed` | 1 or 2 misses (60 / 40 %) from `pick_aim` and `air_grasp` |
