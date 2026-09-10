# GUIDE documentation

One folder per component. Pages are written for one of two readers:

| Tag | Reader | What the page answers |
|---|---|---|
| **User** | someone writing or running a task | *what do I create, what does each file do, how do I run it* |
| **Developer** | someone changing GUIDE itself | *how does it execute, what is the contract, where is it in the code* |

Every page opens with a **Scope** block naming its reader and the source-of-truth files, and
ends with **Known gaps** when the code and the intended surface still disagree.

## Start here

| I want to… | Read |
|---|---|
| write a new task and run demonstrations | [block_bin — Writing and running a task](block_bin/block_bin.md) *(User)* |
| understand how a task's node tree executes | [guide_ex — Execution model](guide_ex/execution-model.md) *(Developer)* |
| install the framework | [../INSTALLATION.md](../INSTALLATION.md) |
| understand zoned randomization | [design/zoned-randomization.md](design/zoned-randomization.md) |
| debug a hanging service reply | [troubleshooting/service-reply-hang.md](troubleshooting/service-reply-hang.md) |

## Planned pages

Not written yet; listed so cross-references have a stable target name.

- `block_bin/init.md` — `init.yaml` reference *(User)*
- `block_bin/instructions.md` — `reset` / `randomize` / `success` files *(User)*
- `block_bin/scene.md` — the `scene.py` contract *(User)*
- `block_bin/evaluation.md` — evaluating a policy in the scene *(User)*
- `block_bin/solver.md` — inside `solve_task.py` *(Developer)*
- `guide_ex/guide_ex.md` — composing a task tree *(User)*
- `guide_ex/steps.md` — catalogue of shipped steps *(User)*
- `guide_core/guide_core.md`, `scene-lifecycle.md`, `ros-services.md`, `recording.md` *(Developer)*
- `irob_lerobot_ros/irob_lerobot_ros.md` — the robot adapter *(User, Developer)*
- `robot-stack/robot-stack.md` — what the Franka / pymoveit2 forks change *(Developer)*

## Conventions

- Contracts are tables; usage is one short real snippet. Never a whole file.
- Code is referenced by path and symbol (`SceneOrchestrator.parse_instruction`), not line number.
- Links, not repetition: a concept lives on one page and is linked from the others.
- Diagrams are Mermaid, so they render here and on the wiki, and read as text.
- Basenames are unique across `docs/` so the tree can be mirrored to a flat GitHub wiki unchanged;
  `_Sidebar.md` is that wiki's navigation. Each page opens with a breadcrumb back to this index.
