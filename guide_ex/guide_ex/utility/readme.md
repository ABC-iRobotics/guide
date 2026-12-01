# utility

> **Scope** - *For task authors and GUIDE developers.* UTILITY nodes (`Layer.UTILITY`): pose
> math, waits, prompts, recording and checks. They move no robot, so any composite may hold them
> (exception 1 of the hierarchy rule), and given an `output_map` they return only the outputs it
> names. Up: [GUIDE-EX README](../../README.md). Across: [steps](../steps/readme.md),
> [core](../core/readme.md) (`ParallelExecuter`), [catalogue](../CATALOGUE.md).

## Leaves

| Node | File | Inputs (default) | Outputs | Does |
|---|---|---|---|---|
| `TransformPose` | `pose.py` | `l_pose`, `r_pose` | `pose` | composes two poses or transforms, `l_pose * r_pose` |
| `InvertPose` | `pose.py` | `pose` | `pose` | inverts a pose or transform |
| `ChainLength` | `pose.py` | `poses`, `offset`, `tolerance=(0.02, 0.02, 0.01)` | `length`, `complete` | how many of `poses`, from the first, follow one another at a fixed offset (a stack, a row); stops at the first gap |
| `MissPose` | `pose.py` | `pose`, `miss=None`, `seed=0`, `forget=0.02`, `key=None` | `pose` | an intentional miss for retry demonstrations: `miss = {p, axes, r}` or `{at: {key: {axes, r}}}` moves the pose off its goal once; a pose within `forget` m of one already missed passes unchanged; emits `miss:<path>[:<key>]` |
| `ProjectRotationToBaseZ` | `rotation.py` | `pose`, `heading_axis='x'` | `pose`, `yaw` | keeps position, replaces orientation by the yaw of `heading_axis` (`auto`: the flattest axis) for a top-down grasp |
| `ReduceRotationToSymmetry` | `rotation.py` | `pose`, `symmetry=1`, `heading_axis='x'` | `pose`, `yaw` | wraps the yaw into `[-pi/n, pi/n]` for an n-fold symmetric object |
| `ChooseClearanceYaw` | `rotation.py` | `pose`, `others`, `block_size=0.0515`, `finger_gap=0.08`, `pad_depth=0.018`, `pad_width=0.02`, `q7_home=pi/4`, `q7_limit=2.8`, `same_block=0.01`, `enough=0.02` | `pose`, `clearance` | picks the finger axis (yaw or yaw + 90 deg) whose pads stay farther from the other blocks, if joint 7 can make the turn |
| `GetItem` | `collection.py` | `items`, `index`, `shift=0` | `item` | `items[index + shift]`; FAILURE outside the list |
| `WaitForSeconds` | `wait.py` | `seconds`, `timer=time` | none | waits; `timer` is an object with `sleep(seconds)` (a recipe maps a robot there so the wait runs on its clock) |
| `StartRecording` | `recording.py` | `robot`, `sim_namespace`, `scene_id`, `path=''`, `timeout_sec=60.0` | none | starts or resumes recording a LeRobot episode; returns once cameras are warm |
| `StopRecording` | `recording.py` | `robot`, `sim_namespace`, `scene_id`, `save_episode=True`, `timeout_sec=60.0` | none | stops, saves or discards the episode; returns once written |
| `SetPrompt` | `recording.py` | `robot`, `sim_namespace`, `scene_id`, `task=''`, `subtask=''`, `timeout_sec=30.0` | none | sets the task and subtask prompt every later frame carries; inside a `ParallelExecuter` branch it fills the branch's slot |
| `NodeException` | `exception.py` | `**kwargs` | none | always fails, to trigger a recovery or end a branch |

## Recipes

| Recipe | Inputs | Does |
|---|---|---|
| `StartEpisode` | `robot`, `sim_namespace`, `scene_id`, `dataset_path` | `StartRecording` at `dataset_path`, `timeout_sec: 240` |
| `StopEpisode` | `robot`, `sim_namespace`, `scene_id`, `task_success` | `StopRecording` with `save_episode` from `task_success`, `timeout_sec: 300` |
| `CameraHold` | `robot`, `${episode.camera_hold}`, `${episode.hold_seconds}` | `WaitForSeconds` (`WaitForCameras`) while the camera transition runs; present only when `episode.camera_hold` is true |

`ParallelExecuter` is also UTILITY and lives in `core/parallel.py`.

## Known gaps

- `NodeException` has no docstring and takes `**kwargs`: the loader's input check is skipped for
  it and the catalogue description is empty.
- `ChooseClearanceYaw` and `MissPose` carry task-specific defaults (block size, finger geometry,
  Franka joint 7) in a generic layer.
- The `MissPose` node keeps what it missed on the instance, so a tree reused across episodes
  keeps its misses; its docstring expects a tree built per episode.
