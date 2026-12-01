# core

> **Scope** - *For GUIDE developers.* The classes every GUIDE-EX node builds on: layers, the
> node base class, composites and recovery, events, and parallel execution. Up:
> [GUIDE-EX README](../../README.md). Across: [recipe](../recipe/README.md) (builds these
> classes from YAML), [utility](../utility/readme.md). Narrative:
> [execution model](../../../docs/guide_ex/execution-model.md).

## Files

| File | Symbols | Role |
|---|---|---|
| `states.py` | `Layer`, `DemoStatus`, `ExecutionMode`, `ExecutionResult` | `Layer` is an `IntEnum`, `UTILITY` (-1), `PHYSICAL_PROCESS` (0) up to `SERVICE` (7); `DemoStatus` is `PERFECT`, `RECOVERY`, `FAILURE`; `ExecutionMode` is `normal`, `condition`, `loop`; `ExecutionResult(status, error_message, outputs)` |
| `base_node.py` | `BaseNode`, `BRANCH` | `execute(context)` maps inputs (`dynamic_map`, `static_args`), claims robots inside a parallel branch, calls `run(**inputs)`, maps outputs (`output_map`); a UTILITY node returns only the outputs `output_map` names, others rename and keep the rest |
| `composite_node.py` | `CompositeNode`, `RecoveryNode`, `Recover`, `ranked`, `is_subtask`, `HandBack`, `HandBackAfter`, `hand_back` | children in `normal`, `condition` or `loop` mode; recovery; level checks; policy takeover |
| `events.py` | `sink`, `path`, `emit`, `where` | events a running tree reports; `sink` is set by the runner |
| `parallel.py` | `ParallelExecuter` | branches at the same time |

## Constructor parameters

| Class | Parameter | Default | Effect |
|---|---|---|---|
| `BaseNode` | `name`, `alias`, `dynamic_map`, `static_args`, `output_map` | `None` | `alias` becomes the node's `name`; `dynamic_map` maps a `run()` argument to a context key |
| `CompositeNode` | `children`, `recover`, `overrides`, `mode`, `condition_expr`, `true_branch`, `false_branch`, `max_loops` | `normal`, `10` | see below |
| `RecoveryNode` | `resume_target`, `max_retries` | `3` | the sibling the parent resumes at; retries over the parent's whole run |

Level checks in `CompositeNode.__init__` (`ValueError`, "Architecture Violation"): a child
(`ranked(child)`) must be strictly below the composite; a recovery node, branch or override may
not be above it. `ranked` returns the node itself, or for a UTILITY node the nodes it runs (a
`ParallelExecuter`'s branches), so a UTILITY leaf ranks as nothing.

## Modes

| Mode | After the children |
|---|---|
| `normal` | PERFECT |
| `condition` | evaluate `condition_expr` over the context, run `true_branch` or `false_branch` if given; a branch that does not end PERFECT fails the composite; no `condition_expr` is FAILURE |
| `loop` | stop PERFECT when `condition_expr` holds; else repeat, FAILURE at `max_loops` passes |

Conditions are `eval`ed with no builtins over the context plus `_iteration`.

## Recover items

`Recover(node, fail, post)` is one item of a child's `recover:` list (format in the
[GUIDE-EX README](../../README.md#node-lifecycle-and-recovery)). After a child returns,
`CompositeNode.run` takes the first item that `matches` its result, counts a retry for that
item, emits `fail:<path>` or `post:<path>`, runs the `RecoveryNode`, emits `recover:<path>`, and
continues at `resume_target`. A `resume_target` that is no child ends the run in FAILURE.

## Events

`events.sink` is a callable or `None` (dropped). `events.path` is a context variable holding the
composite chain being executed; `CompositeNode.execute` pushes its name, and parallel branches
inherit the parent's chain. `where(*names)` joins the chain and names with `:`.

| Event | Emitted by |
|---|---|
| `fail:<path>`, `post:<path>` | `CompositeNode.run`, when a recover item triggers |
| `recover:<path>` | `CompositeNode.run`, after the recovery node succeeded |
| `miss:<path>[:<key>]` | `utility.pose.MissPose` |

`solve.recorded_events` sends each to the recorder, which stamps it on the next frame as the
`event` language style and lists it in `meta/guide_episodes.jsonl`.

## Takeover

`composite_node.hand_back` (a `HandBackAfter`) is set by `solve.takeover` around the expert's
run. The composite skips SUBTASK children before the target subtask (the policy did them) and
raises `HandBack` (a `BaseException`, so no `except Exception` turns it into a failure) once the
target subtask is accepted.

## ParallelExecuter

Runs N branch recipes at once, one thread each, for arms that must move together (for example two
PSMs). A tree without one is unaffected. Level `UTILITY`; built by the loader from
`node_type: ParallelExecuter`.

```yaml
node_type: ParallelExecuter
name: TurnAndReach
prefix: {psm2: Right, psm1: Left}   # robot context key -> image side, in prompt order
dynamic_map: {psm1: psm1, psm2: psm2, sim_namespace: sim_namespace, scene_id: scene_id}
branches:
  - ref: TurnBlock            # maps robot: psm2 inside
  - ref: MoveToExchange       # maps robot: psm1 inside
```

| Aspect | Rule |
|---|---|
| Level | ranks as its branches; each branch must be strictly below the parent (a SUBTASK branch under a SEQUENCE is refused). At the root it is unconstrained |
| Context | each branch gets a shallow copy (robots shared). Afterwards only keys a branch added or changed (a different object) merge back. On a clash the first branch in declaration order wins and a warning is logged |
| Result | waits for every branch, no cross-cancel. PERFECT only if all succeed, else FAILURE naming the failed branches. A branch that depends on another belongs in a new parallel block after this one |
| Robots | a leaf in a branch claims every input with `send_action` for its branch at every enclosing executer; another branch's leaf taking a claimed robot fails before its `run()`. Outside an executer a no-op |
| Prompts | a `SetPrompt` in a branch fills its branch's slot; the executer sends the joined task and subtask, each part prefixed with the side of the one prefixed robot its branch holds ("Right: Turn the block level. Left: Move to the exchange point."), in `prefix` order, then unprefixed parts in declaration order. A nested executer writes its join into its parent's slot |

## Known gaps

- `DemoStatus.RECOVERY` is never produced.
- `BaseNode.node_type` holds the node's `name` argument (the class name for a leaf), not a type
  tag.
- `CompositeNode` constructor `overrides` and the loader's overrides take different paths: the
  loader calls `_apply_override` after construction, and `recipe.loader._check` repeats the level
  check.
- `ParallelExecuter._flush`: a branch that never prompts holds its siblings' prompts until it
  ends (marked `ponytail:` in the code).
