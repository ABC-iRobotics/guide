# guide_core.tools

> **Scope.** For task authors who want to replay a recorded episode's layout, and GUIDE developers who
> maintain the sidecar format.

One command-line tool, `guide_core.tools.arrangement`. It has no ROS or Isaac dependency (stdlib and
PyYAML).

## Modules

| Symbol | Purpose |
|---|---|
| `episode_line(dataset_dir, episode_index)` | The `meta/guide_episodes.jsonl` line of one episode; the last one wins if the episode was written twice. |
| `arrangement(line)` | `{name: value}` of every `replicator/<name>` draw in the line. Raises `ValueError` for a distribution with several samples, or for a line without Replicator draws. |
| `main(argv)` | CLI; exit status `2` with nothing written on a refusal. |

## Usage

```bash
python -m guide_core.tools.arrangement <dataset_dir> <episode_index> <task>/config/arrangements.yaml <id>
```

The tool appends `<id>: {...}` to the task's `config/arrangements.yaml`; then call `Randomize` with `arrangement: <id>`
(see the [Randomize service](../../CATALOGUE.md#services)). `SceneOrchestrator.arrangement_values` reads that file
and `replicator_guide.pinning` pins the named distributions. An arrangement fixes the layout, so it excludes
`zone` and `zones`.

| Input | Source |
|---|---|
| `meta/guide_episodes.jsonl` | Written per saved episode by `SceneRecorder._write_episode_meta` ([scene](../scene/README.md#recording)); the `values` field holds `replicator/<name>` keys. |
| Output | YAML mapping `{named distribution: value}`, keys sorted. |

## Used by

[scene](../scene/README.md) consumes the output; [types](../types/README.md) (`replicator_guide`) pins it.
Design background: [Replicator front-end](../../../docs/design/replicator-front-end.md).

## Known gaps

- Draws that did not go through Replicator (no `replicator/` prefix, for example block_bin's colour) are
  not part of an arrangement, so the tool cannot reproduce a legacy-dialect layout.
- A distribution that drew several samples (one per prim) is refused; the task must give each prim its own
  named distribution first.
- `tools` has no `__init__.py`; `python -m guide_core.tools.arrangement` works only through namespace-package
  resolution, so the package must be installed or on `PYTHONPATH`.
