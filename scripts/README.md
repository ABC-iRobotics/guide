# scripts

> **Scope** - *For users who post-process recorded datasets.* The repository's stand-alone
> command-line scripts. Source of truth: `scripts/slice_joint_space.py`.

| Script | Purpose |
|---|---|
| `slice_joint_space.py` | Copy a LeRobot dataset with `observation.state` and `action` cut down to chosen dimensions (default: the arm joints and the gripper). |

## `slice_joint_space.py`

The recorder writes a 14-dimension state and action: the end-effector pose (`x y z rx ry rz`),
the 7 arm joints and the gripper. A joint-space policy wants only the joint positions.
`lerobot-edit-dataset` can drop a whole feature but not slice dimensions out of one, so the script
rewrites the parquet columns and every piece of metadata that mirrors their width. Videos and
tasks are copied untouched.

```bash
python scripts/slice_joint_space.py SRC DST
python scripts/slice_joint_space.py SRC DST --keep '^joint\d+\.pos$'    # no gripper
```

| Argument | Default | Meaning |
|---|---|---|
| `src` | required | source dataset directory (has `meta/info.json`) |
| `dst` | required | destination directory; created by copying `src`, so it must not exist |
| `--keep REGEX` | `^(joint\d+\|gripper)\.pos$` | regex over the names of `observation.state`; matching dimensions are kept |

Indices come from the `names` in `meta/info.json`, not a hard-coded slice (the recorder's
config lists the joints first but writes them last). The script stops, without writing, when
`observation.state` and `action` have different names, when `--keep` matches nothing or every
dimension. It rewrites `data/**/*.parquet`, the per-episode stats in `meta/episodes/**`,
`meta/info.json` (shape and names) and `meta/stats.json`, then loads the result through
`LeRobotDataset` and asserts the new widths (needs `lerobot`, `numpy`, `pyarrow`; all in the pixi
environment).

## Known gaps

- The script's docstring calls the 6 leading dimensions "cartesian velocity"; the recorder
  writes the end-effector pose there (see the root README, *Recorded data*).
- Datasets that record extra keys (`<joint>.vel`, `<joint>.eff`) lose them under the default
  `--keep`; the regex has to list them.
