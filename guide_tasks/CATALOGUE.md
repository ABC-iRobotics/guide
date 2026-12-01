# guide_tasks catalogue

> **Scope** - *For task users and task authors.* Which tasks GUIDE ships, their robot and which
> branch each lives on. Hand-written; source of truth: the packages under `guide_tasks/` and the
> branches linked below. Back to the [guide_tasks README](README.md).

| Task | Robot | What | Where |
|---|---|---|---|
| [`block_bin`](block_bin/README.md) | Franka FR3 | put a block in a bin | `dev` (this tree) |
| [`cube_stack`](cube_stack/README.md) | Franka FR3 | stack four cubes in a drawn order, with procedure, task and subtask prompts | `dev` (this tree); developed on [`task/cube_stack`](https://github.com/ABC-iRobotics/guide/tree/task/cube_stack/guide_tasks/cube_stack) |
| `peg_transfer` | dVRK (da Vinci) | peg transfer | branch [`task/peg_transfer`](https://github.com/ABC-iRobotics/guide/tree/task/peg_transfer/guide_tasks/peg_transfer) |
| `libero` | Franka FR3 | LIBERO suites in Isaac | branch [`task/libero`](https://github.com/ABC-iRobotics/guide/tree/task/libero/guide_tasks/libero) |

`peg_transfer` and `libero` are not in this tree; check out their branch to run them.
