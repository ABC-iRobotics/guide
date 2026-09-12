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
| know every key `init.yaml` accepts | [block_bin — init.yaml](block_bin/init.md) *(User)* |
| know every key and command the instruction files accept | [block_bin — instruction files](block_bin/instructions.md) *(User)* |
| understand how a task's node tree executes | [guide_ex — GUIDE-EX, the execution model](guide_ex/execution-model.md) *(Developer)* |
| install the framework | [../INSTALLATION.md](../INSTALLATION.md) |
| understand zoned randomization | [design/zoned-randomization.md](design/zoned-randomization.md) |
| debug a hanging service reply | [troubleshooting/service-reply-hang.md](troubleshooting/service-reply-hang.md) |

## Page map

Every page and the links between them. Shaded by what changed in the round that produced
this commit; the `/guide-docs` refresh regenerates it.

```mermaid
flowchart LR
    classDef new fill:#dce7d3,stroke:#456f2e,color:#131a1d
    classDef modified fill:#f0e3ce,stroke:#96601b,color:#131a1d
    classDef unchanged fill:#e9edee,stroke:#c9d3d4,color:#131a1d

    README[README · index]:::modified
    sidebar[_Sidebar]:::modified
    bb[block_bin/block_bin · User]:::modified
    init[block_bin/init · User]:::new
    instr[block_bin/instructions · User]:::new
    exec[guide_ex/execution-model · Developer]:::modified
    zoned[design/zoned-randomization]:::unchanged
    hang[troubleshooting/service-reply-hang]:::unchanged

    README --> bb & init & instr & exec & zoned & hang
    sidebar --> bb & init & instr & exec & zoned & hang
    bb --> init & instr & exec & zoned
    init --> bb
    instr --> bb & zoned
    exec --> hang
```

Legend: green = new this round, amber = modified, grey = untouched.

## Planned pages

Not written yet; listed so cross-references have a stable target name.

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
- Every file a page documents gets a complete key or flag table: name, type, required, default,
  who reads it, what it controls.
- Code is referenced by path and symbol (`SceneOrchestrator.parse_instruction`), not line number.
- Links, not repetition: a concept lives on one page and is linked from the others.
- Diagrams are Mermaid, so they render here and on the wiki, and read as text.
- Basenames are unique across `docs/` so the tree can be mirrored to a flat GitHub wiki unchanged;
  `_Sidebar.md` is that wiki's navigation. Each page opens with a breadcrumb back to this index.
