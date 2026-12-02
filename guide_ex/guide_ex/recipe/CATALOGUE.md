# recipe catalogue

> **Scope** - *For task authors and GUIDE developers.* The choosable values the recipe tooling
> accepts: command-line entry points, recover triggers, composite `node_type` values and pose
> orientation forms. Hand-written; source of truth: `recipe/__main__.py`, `recipe/solve.py`,
> `recipe/loader.py` (`_recover`, `node_type`), `recipe/values.py` (`convert`). Back to the
> [recipe README](README.md). The generated list of leaves and library recipes is the
> [node catalogue](../CATALOGUE.md).

## Command-line entry points

Run from `guide_ex/`.

| Command | Does |
|---|---|
| `python -m guide_ex.recipe catalogue` | rewrites [CATALOGUE.md](../CATALOGUE.md) and `catalogue.json` |
| `python -m guide_ex.recipe edit` | opens the tkinter recipe editor |
| `python -m guide_ex.recipe.solve --task <task dir>` | runs a task's `Episode.yaml` on its scene; flags in the [README](README.md#solver) |

## Recover triggers

Keys of an item in a child's `recover:` list (the format and the retry rules are in the
[GUIDE-EX README](../../README.md#node-lifecycle-and-recovery)).

| Key | Meaning |
|---|---|
| `fail: any` | any FAILURE result |
| `fail: "<text>"` | FAILURE whose `error_message` contains the text |
| `post: "<expr>"` | child ended PERFECT and the Python expression over the parent's context is false |
| `guard` | reserved; the loader refuses it |
| `node` | a `RecoveryNode`; measures what it needs itself, the failed child hands it nothing |

## Composite `node_type` values

| `node_type` | Built as |
|---|---|
| `CompositeNode` | children run in one `mode` |
| `RecoveryNode` | a composite with `resume_target` and `max_retries` |
| `ParallelExecuter` | `branches` run at once |

Details in the [core catalogue](../core/CATALOGUE.md#composite-kinds).

## Pose orientation forms

`values.convert` turns a `static_args` mapping with keys within `{position, orientation}` into a
`Pose`. `orientation` is exactly one of:

| Form | Value |
|---|---|
| `euler` | `[axes, angle...]`, radians, e.g. `['xyz', 3.14, 0, 0]` |
| `quat` | `[x, y, z, w]` |
| `rotvec` | `[x, y, z]` |
