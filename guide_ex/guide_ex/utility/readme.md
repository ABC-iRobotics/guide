# utility

> **Scope** - *For task authors and GUIDE developers.* UTILITY nodes (`Layer.UTILITY`): pose
> math, waits, prompts, recording and checks. They move no robot, so any composite may hold them
> (exception 1 of the hierarchy rule), and given an `output_map` they return only the outputs it
> names. Up: [GUIDE-EX README](../../README.md). Across: [steps](../steps/readme.md),
> [core](../core/readme.md) (`ParallelExecuter`), [catalogue](../CATALOGUE.md).

## Contents

Leaves are `BaseNode` classes at `Layer.UTILITY`, registered with `@node`, one module per theme:
`pose.py`, `rotation.py`, `collection.py`, `wait.py`, `recording.py`, `exception.py`. Recipes are
YAML presets in this folder, named by file stem (`StartEpisode.yaml`, `StopEpisode.yaml`,
`CameraHold.yaml`).

The list, with inputs, outputs, description and source, is in the generated
[catalogue](../CATALOGUE.md): rows with Level `UTILITY`. `ParallelExecuter` is also UTILITY but
not an `@node`; it is in the [core catalogue](../core/CATALOGUE.md#composite-kinds). Recipe YAML
files hold the details the catalogue shortens.

## Known gaps

- `NodeException` has no docstring and takes `**kwargs`: the loader's input check is skipped for
  it and the catalogue description is empty.
- `ChooseClearanceYaw` and `MissPose` carry task-specific defaults (block size, finger geometry,
  Franka joint 7) in a generic layer.
- The `MissPose` node keeps what it missed on the instance, so a tree reused across episodes
  keeps its misses; its docstring expects a tree built per episode.
