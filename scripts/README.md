# scripts

> **Scope** - *For users installing GUIDE or post-processing recorded datasets.* The repository's
> stand-alone command-line scripts. Source of truth: `scripts/install.sh`,
> `scripts/slice_joint_space.py`.

| Script | Purpose |
|---|---|
| `install.sh` | Interactive installer: the README's Prerequisites and Installation steps with questions up front, progress and a log. |
| `slice_joint_space.py` | Copy a LeRobot dataset with `observation.state` and `action` cut down to chosen dimensions (default: the arm joints and the gripper). |

## `install.sh`

Run from a GUIDE clone at `<workspace>/src/guide` (README, Installation step 1); the workspace is
the clone's grandparent directory.

```bash
~/ros2_ws/src/guide/scripts/install.sh            # asks, then installs
~/ros2_ws/src/guide/scripts/install.sh --dry-run  # asks, then prints the plan and the step bodies
```

| Option | Effect |
|---|---|
| `-y`, `--yes` | Take every default answer; also the behaviour when stdin is not a terminal. |
| `--dry-run` | Print the plan and each step's commands instead of running them. |

| Question (default) | Step it adds |
|---|---|
| System packages with apt, rosdep, pixi (yes) | The README *Prerequisites* block, run through `docker/readme_steps.sh`; asks for the sudo password first. |
| `lr061` environment (no) | `pixi install --locked -e lr061`. |
| `~/.colcon/defaults.yaml` (yes; asked only when the file is missing) | `-DPython3_EXECUTABLE=/usr/bin/python3` ([INSTALLATION.md](../INSTALLATION.md) §3). |
| Cyclone DDS settings in the shell rc file (no; asked only when not there yet) | Sources ROS and the workspace and exports `RMW_IMPLEMENTATION` and `CYCLONEDDS_URI`. |
| Test suite (no) | The [INSTALLATION.md](../INSTALLATION.md) §7 `pytest` command. |

Always run: clone `franka_description` and `topic_based_ros2_control` (skipped when present), the
four submodules, `pixi install --locked`, `colcon build`. Each step prints `[n/N] <step> ... <s>`;
its output goes to `<workspace>/log/guide_install_<time>.log`, and a failed step prints the
log's last 25 lines.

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

- `install.sh` repeats the README's Installation commands. The Docker build tests the README's
  blocks, not the script, so a change to one has to be copied to the other by hand.

- The script's docstring calls the 6 leading dimensions "cartesian velocity"; the recorder
  writes the end-effector pose there (see the root README, *Recorded data*).
- Datasets that record extra keys (`<joint>.vel`, `<joint>.eff`) lose them under the default
  `--keep`; the regex has to list them.
