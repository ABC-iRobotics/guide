# GUIDE-EX, the execution model

[Docs](../README.md) › guide_ex › **GUIDE-EX, the execution model**

> **Scope** — *For GUIDE developers.* How a GUIDE-EX node tree runs: the three core classes,
> how values move between nodes, the layer rules, the three execution modes, and what happens
> when a node fails. Source of truth: [`guide_ex/guide_ex/core/base_node.py`](../../guide_ex/guide_ex/core/base_node.py),
> [`composite_node.py`](../../guide_ex/guide_ex/core/composite_node.py),
> [`states.py`](../../guide_ex/guide_ex/core/states.py).
> For composing a tree as a task author, see `guide_ex.md` *(planned)*.

GUIDE-EX — *EX* for *execution* — is GUIDE's execution model: the layered tree of nodes that
turns a task description into robot actions, and the rules for how values, failures and
recoveries move through that tree. The `guide_ex` package is its implementation.

Its nodes are not ROS 2 nodes. The package has no executor, no callback groups and an empty
`console_scripts`; a tree is plain Python objects executed synchronously, on the calling
thread, inside whatever process built it — for `block_bin` that is the `solve_task` node's main
thread. A node talks to Isaac only through service clients it borrows from the `ROS2Robot`
handed to it in the context.

## Three classes

```mermaid
classDiagram
    class BaseNode {
        +level: Layer
        +name / node_type
        +dynamic_map, static_args, output_map
        +execute(context) ExecutionResult
        +run(**inputs) ExecutionResult
    }
    class CompositeNode {
        +children, fallbacks, mode
        +condition_expr, true_branch, false_branch, max_loops
    }
    class RecoveryNode {
        +resume_target: str
        +max_retries: int
    }
    BaseNode <|-- CompositeNode
    CompositeNode <|-- RecoveryNode
    BaseNode <|-- MoveToCartesianPose : STEP
    BaseNode <|-- GetPrimPose : STEP
    BaseNode <|-- TransformPose : UTILITY
```

| Class | Role | `run()` does |
|---|---|---|
| `BaseNode` | a leaf — one action or one calculation | whatever the subclass implements |
| `CompositeNode` | an ordered list of children with a mode and fallbacks | executes the children, then evaluates the mode |
| `RecoveryNode` | a composite that runs when a named sibling fails | the same, plus tells the parent where to resume |

Every node carries a `Layer` (an `IntEnum`). The ladder runs from what the world does up to
what an organisation offers; GUIDE-EX owns the middle — the levels a single task decomposes
into.

| Layer | Value | Carried out by | Meaning |
|---|---|---|---|
| `SERVICE` | 7 | an organisation | the catalogue of procedures it can perform — a capability |
| `PROCEDURE` | 6 | an organisation | a long-horizon workflow across tasks, with the space and logistics that implies |
| `TASK` | 5 | GUIDE-EX | one complete job with a success criterion — operating a machine, transferring a load |
| `SUBTASK` | 4 | GUIDE-EX | a meaningful part of a task — the pick, the place |
| `SEQUENCE` | 3 | GUIDE-EX | a coherent motion or manoeuvre — a trajectory, an evasion |
| `STEP` | 2 | GUIDE-EX | one action or one query |
| `PRIMITIVE` | 1 | basic software — MoveIt, the robot's own controller | a motion plan, a gripper command |
| `PHYSICAL_PROCESS` | 0 | reality, or the simulator standing in for it | contact, gravity, the object actually moving |
| `UTILITY` | −1 | GUIDE-EX | a pure calculation — may sit at any level |

Levels −1 to 5 are the hierarchical decomposition of a task, and the tree a task builds spans
them. Below `STEP` is what a step *asks for*; above `TASK` is the organisation of tasks rather
than their execution. No `guide_ex` class carries level 0, 1, 6 or 7 — they are in the enum so
the ordering rules below can name them.

### Constructor parameters

Every knob the three classes take. A leaf step takes the `BaseNode` set (its own `__init__`
fixes `name`); a composite takes both sets; a recovery adds two more.

| Class | Parameter | Type | Default | Effect |
|---|---|---|---|---|
| `BaseNode` | `name` | str | — | the node *type* name; what `node_type` reports |
| | `alias` | str | `None` → `name` | the node's identity in the tree: `fallbacks` keys and `resume_target` refer to it |
| | `dynamic_map` | `{kwarg: context key}` | `{}` | inputs taken from the parent context at run time |
| | `static_args` | `{kwarg: value}` | `{}` | inputs fixed at implementation |
| | `output_map` | `{output key: context key}` | `{}` | renames outputs on the way out; filters them for `UTILITY` nodes |
| | `logger` | logging.Logger | module logger | where `[STARTING]`, `[WARN]`, `[FATAL]` lines go |
| `CompositeNode` | `level` | `Layer` | — | the layer; validated against every child, fallback and branch |
| | `children` | `list[BaseNode]` | `[]` | run in order |
| | `fallbacks` | `{child name: RecoveryNode}` | `{}` | what runs when that child fails |
| | `overrides` | `{dotted path: BaseNode}` | `None` | replaces nodes by path after construction |
| | `mode` | `normal` \| `condition` \| `loop` | `normal` | what happens after the children |
| | `condition_expr` | str | `None` | evaluated on the local context (`condition`: branch test; `loop`: exit test) |
| | `true_branch`, `false_branch` | `BaseNode` | `None` | run after a `condition` composite's children, by the expression's value |
| | `max_loops` | int | `10` | `loop` mode: how many times the children may run before `FAILURE` |
| `RecoveryNode` | `resume_target` | str | — | the sibling (by alias) the parent continues from after a successful recovery |
| | `max_retries` | int | `3` | how often the parent may run this recovery for the same child |

## One execution: map in, run, map out

`BaseNode.execute(context)` is a template. It never changes, and it is what a composite calls
on each child. The context it draws from is the context it writes back to — one execution is
one refresh of the parent's context:

```mermaid
flowchart LR
    ctx[(parent context)] -->|dynamic_map| inputs
    static[static_args] --> inputs
    inputs --> run["run(**inputs)"]
    run --> out[result.outputs]
    out -->|output_map| ctx
```

| Attribute | Maps | Fixed when | Rule |
|---|---|---|---|
| `static_args` | kwarg → literal | at implementation, in the tree's source | applied first |
| `dynamic_map` | kwarg → **context key** | at run time, from the context | overrides `static_args`; a missing key raises `KeyError("[<name>] expects '<key>' from parent context, but it is missing.")` |
| `output_map` | **output key** → context key | at implementation | renames on the way out |

The context starts as what the caller hands the root — `block_bin` seeds it with the robot,
the namespaces, the target and goal prims and the rest pose — and every node that runs may add
to it or overwrite a key through its outputs. Static arguments never change once the tree is
built; dynamic ones are whatever the context holds at the moment the node executes.

Two asymmetries are easy to miss:

- **`UTILITY` nodes filter, everything else passes through.** With an `output_map`, a utility
  returns *only* the mapped keys; any other layer returns unmapped keys under their own name.
  Without an `output_map`, every layer returns everything.
- **A composite starts from what it mapped, not from its parent's whole context.** Its
  `local_context` is seeded with its own resolved inputs, so a subtask with no `dynamic_map`
  begins empty. This is why `block_bin`'s root task is built with
  `dynamic_map={key: key for key in global_context}` and why the `RetreatViaRest` recovery
  maps `robot` and `rest_pose` for itself. On the way back up, a composite returns its *entire*
  `local_context` — inputs plus every child output — so keys produced deep in a subtask are
  visible to the parent's later children.

Inside a composite, each child's outputs are merged into `local_context` before the next child
runs, so a step sees everything its earlier siblings produced.

## Layer rules

Checked once, in `CompositeNode.__init__`; a violation raises
`ValueError("[Architecture Violation] …")` while the tree is being built, never mid-run.

| Relation | Allowed level |
|---|---|
| child of a composite | strictly lower — except `UTILITY`, allowed anywhere |
| `RecoveryNode` in `fallbacks` | up to the **same** level as the container |
| `true_branch` / `false_branch` | up to the same level |
| a node in `overrides` | up to the same level |

## Three modes

`mode` is one of `normal`, `condition`, `loop` (`ExecutionMode`). Children always run first;
the mode decides what happens after.

| Mode | After the children | Result |
|---|---|---|
| `normal` | nothing | `PERFECT` |
| `condition` | `eval(condition_expr)` on `local_context`; run `true_branch` or `false_branch` if given | `PERFECT` unless the branch fails; `FAILURE` if `condition_expr` is missing |
| `loop` | `eval(condition_expr)` is the **exit** test; otherwise run the children again | `PERFECT` on exit; `FAILURE` once the children have run `max_loops` times without it |

`condition_expr` is evaluated with empty `__builtins__` and the context as locals, plus
`_iteration`; `"grasp_success"` and `"_iteration < 3"` are both valid. It is a convenience, not
a sandbox. `block_bin`'s `Pick` subtask is a `condition` composite: `CheckClash` writes
`grasp_success`, the expression reads it, and the `false_branch` is a `NodeException` that fails
the subtask so the task-level fallback can retry the whole pick.

## Failure and recovery

A child returning `DemoStatus.FAILURE` is handled by the composite that owns it:

```mermaid
flowchart TD
    fail[child fails] --> has{"child.name in fallbacks?"}
    has -- no --> abort[composite returns FAILURE]
    has -- yes --> retries{"retries left for this child?"}
    retries -- no --> abort
    retries -- yes --> run[run the RecoveryNode]
    run --> ok{recovered?}
    ok -- no --> abort
    ok -- yes --> resume["jump to child named resume_target, continue"]
```

`fallbacks` is keyed by the failing child's **name** — the `alias` if one was given — and
`resume_target` names a sibling in the *same* composite. Retries are counted per child and reset
every time the composite runs. Note the asymmetry: a recovery that *itself* fails aborts the
composite at once; the retry budget is only spent when the recovery succeeds and the resumed
child fails again. The worked example from `block_bin`:

```python
fallbacks={
    "MoveToCubeRetreat": RecoveryNode(
        name="RetreatViaRest", level=Layer.SEQUENCE,
        children=[MoveToCartesianPose(alias="MoveToRestRetreat",
                                      dynamic_map={"robot": "robot", "target_pose": "rest_pose"},
                                      static_args={"speed": 1.0})],
        dynamic_map={"robot": "robot", "rest_pose": "rest_pose"},
        resume_target="CheckClash",
    ),
}
```

If the straight-up retreat cannot execute, lift through the rest pose instead and resume at
the grasp check — the arm reaches the bin *through* the rest pose rather than sweeping across at
grasp height.

`DemoStatus.RECOVERY` exists in the enum but nothing produces or reads it; a recovered run
reports `PERFECT`.

## Lifecycle

Construct → `execute(context)` → `ExecutionResult` → discard. `block_bin` builds the whole tree
inside `solveTask()` for every episode; nothing persists between episodes, nothing runs
asynchronously, and there is no shutdown hook. A node instance may appear in two places of the
same tree (block_bin reuses its `GetTargetPose` sequence inside `PickRecovery`) because `run()`
keeps no state between calls.

`overrides` replaces nodes by dotted path after construction — `{"Pick.MoveToCube": other}`
swaps the `MoveToCube` child of `Pick`. No shipped task uses it.

## Writing a step

A step is a `BaseNode` subclass with a class-level `level` and a `run()` whose keyword
arguments are its inputs. `WaitForSeconds` is the whole pattern:

```python
class WaitForSeconds(BaseNode):
    level = Layer.UTILITY

    def __init__(self, alias=None, dynamic_map=None, static_args=None, output_map=None):
        super().__init__("WaitForSeconds", alias, dynamic_map, static_args, output_map)

    def run(self, seconds: float, timer=time) -> ExecutionResult:
        timer.sleep(seconds)
        return ExecutionResult(status=DemoStatus.PERFECT)
```

- The first `super().__init__` argument is the **type name**; `alias` is what fallbacks and
  `resume_target` refer to. Forward all four maps, or the node cannot be wired.
- Return outputs as a dict: `ExecutionResult(DemoStatus.PERFECT, outputs={"pose": pose})`.
  Name them for what they are; the author renames them with `output_map`.
- Use `Layer.STEP` when the node acts on the robot or simulator, `Layer.UTILITY` when it only
  computes — that decides both where it may sit and how its outputs are filtered.
- Take the robot as an input (`dynamic_map={"robot": "robot"}`) rather than holding one; steps
  that need Isaac reuse the clients on it (`robot.pose`, `robot.collision`) — see
  [troubleshooting/service-reply-hang.md](../troubleshooting/service-reply-hang.md) for why a
  second client on the same service breaks reply routing.

## Known gaps

- `MoveToJointTrajectory.run` always returns `FAILURE` ("not yet implemented").
- `overrides` is exercised by no shipped task; the leaf no-op that makes it work was added
  alongside this documentation.
- The `readme.md` files under `guide_ex/tasks`, `subtasks`, `sequences` describe layers that
  ship no classes; tasks compose those layers inline with `CompositeNode(level=…)`.
