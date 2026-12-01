# core catalogue

> **Scope** - *For task authors and GUIDE developers.* The composite kinds, execution modes,
> enum values and event kinds of `guide_ex/guide_ex/core`, none of which are `@node` leaves, so
> the generated [node catalogue](../CATALOGUE.md) does not list them. Hand-written; source of
> truth: `core/states.py` (`Layer`, `DemoStatus`, `ExecutionMode`), `core/composite_node.py`,
> `core/parallel.py`, `core/events.py`, `recipe/loader.py` (`node_type`). Back to the
> [core readme](readme.md).

## Composite kinds

The `node_type` values of a recipe file (see the [recipe README](../recipe/README.md#recipe-file)).

| `node_type` | Class | Level | Does |
|---|---|---|---|
| `CompositeNode` | `core.composite_node.CompositeNode` | set by `level:` | runs `children` in one `mode` |
| `RecoveryNode` | `core.composite_node.RecoveryNode` | set by `level:` | a composite named in a child's `recover:` item; resumes its parent at `resume_target` |
| `ParallelExecuter` | `core.parallel.ParallelExecuter` | UTILITY (ranks as its branches) | runs `branches` at once, one thread each; rules in the [core readme](readme.md#parallelexecuter) |

## Modes

`ExecutionMode` values of a `CompositeNode`:

| Mode | After the children |
|---|---|
| `normal` | PERFECT |
| `condition` | evaluate `condition_expr` over the context, run `true_branch` or `false_branch` if given; a branch that does not end PERFECT fails the composite; no `condition_expr` is FAILURE |
| `loop` | stop PERFECT when `condition_expr` holds; else repeat, FAILURE at `max_loops` passes |

Conditions are `eval`ed with no builtins over the context plus `_iteration`.

## Enums

| Enum | Values |
|---|---|
| `Layer` (`IntEnum`) | `UTILITY` -1, `PHYSICAL_PROCESS` 0, `PRIMITIVE` 1, `STEP` 2, `SEQUENCE` 3, `SUBTASK` 4, `TASK` 5, `PROCEDURE` 6, `SERVICE` 7 |
| `DemoStatus` | `PERFECT`, `RECOVERY` (never produced), `FAILURE` |
| `ExecutionMode` | `normal`, `condition`, `loop` |

## Events

| Event | Emitted by |
|---|---|
| `fail:<path>`, `post:<path>` | `CompositeNode.run`, when a recover item triggers |
| `recover:<path>` | `CompositeNode.run`, after the recovery node succeeded |
| `miss:<path>[:<key>]` | `utility.pose.MissPose` |
