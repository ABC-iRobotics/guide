# guide_motion

> **Scope.** For developers who plan or control a robot arm in GUIDE, add a robot description, or install and test the motion layer. It covers the plain-Python package `guide_motion`: targets, the Pink IK planner, the OSCBF controller, perturbed-route noise and the robot descriptions. The Isaac physics-step host that runs the controller is `guide_core/guide_core/control/oscbf_host.py`, not this package. Per-robot folders are in [guide_motion/robots/README.md](guide_motion/robots/README.md).

`guide_motion` imports neither Isaac nor ROS. A caller (the host, the ROS node, a test) builds a `Model` from a robot description, asks `planner.plan` for a list of `Target`s 50 ms apart, and feeds them one by one to `Controller.step`, which returns joint torques (or joint velocities) from a small safety-filtered QP.

```mermaid
flowchart LR
    D[robots/NAME/ URDF + XRDF + description.json] --> M[model.Model]
    M --> P[planner.plan]
    N[noise.Noise Route] -.optional route.-> P
    T[targets.Target] --> P
    P -->|list of Target, 20 Hz| H[targets.TargetHolder]
    H --> C[control.Controller.step]
    M --> C
    O[oscbf submodule] --> C
    C -->|torque or velocity| R[robot, caller owned]
```

## Install

`guide_motion` is installed editable by the repo root `pixi.toml` (path dependency with the `test` extra), see [INSTALLATION.md](../INSTALLATION.md). Initialise the OSCBF submodule before `pixi install`:

```bash
git submodule update --init guide_motion/external/oscbf
```

| Fact | Where | Why |
|---|---|---|
| `COLCON_IGNORE` | `guide_motion/COLCON_IGNORE` | Colcon skips the folder: the package is plain Python, installed through `pyproject.toml`, not an ament package. Edits take effect without a build. |
| `package-dir = {"" = "."}` | `[tool.setuptools]` in `pyproject.toml` | The editable install is a plain `.pth` entry. With the default import hook, `import guide_motion` from the repo root found the folder as a namespace package and skipped `__init__.py`. |
| Package data | `[tool.setuptools.package-data]` | `robots/*/*` ships with the package. |
| Pinned JAX stack | `dependencies` in `pyproject.toml` | `jax==0.4.30`, `jaxlib==0.4.30`, `cbfpy==0.1.0`, `qpax==0.1.4`, plus `pin` and `pin-pink` for the planner. Python `>=3.12`. |

### OSCBF submodule and symlink

| Item | Value |
|---|---|
| Submodule | `guide_motion/external/oscbf`, upstream [StanfordASL/oscbf](https://github.com/StanfordASL/oscbf) (MIT), declared in `.gitmodules`. |
| Pinned commit | `6082329f8e1d61ee8e875a63a5cd80a14d513e12` (stated in the `pyproject.toml` header comment). |
| Symlink | `guide_motion/oscbf` -> `external/oscbf/oscbf`. `[tool.setuptools.packages.find]` includes `oscbf*`, so the `.pth` entry puts OSCBF's Python package on the path through the symlink. |
| Not a pip dependency | OSCBF's own metadata pins `cbfpy==0.0.1` (numpy<2) and pulls pybullet and matplotlib. Its core runs on `cbfpy 0.1.0` and numpy 2.3.1. |
| Licence | `license-files = ["external/oscbf/LICENSE"]` ships OSCBF's MIT notice in any wheel. |

The third-party code is never edited here. See the upstream README for OSCBF itself.

## Modules

| Module | Public surface | Role |
|---|---|---|
| `guide_motion/__init__.py` | (side effect only) | Sets `JAX_PLATFORMS=cpu`, `JAX_ENABLE_X64=1` and `XLA_FLAGS=--xla_cpu_multi_thread_eigen=false` with `os.environ.setdefault`. Values set before the import win. Importing the package changes JAX for the whole process. |
| `targets.py` | `Target`, `TargetHolder`, `delta_action_to_target`, `from_libero_normalized`, `to_libero_normalized`, `POSE`, `TWIST`, `JOINTS`, `MAX_DPOS`, `MAX_DROT`, `OPEN_WIDTH` | What one 20 Hz step hands the controller. Metric units everywhere. |
| `model.py` | `Model`, `GRAVITY` | Kinematics (Pinocchio, fingers locked), OSCBF dynamics (built lazily) and collision spheres of one robot. |
| `planner.py` | `plan`, `profile`, `omega`, `PlanningError`, `DT`, `MAX_SPEED`, `SPEED` | Pink IK planner and speed profile. |
| `control.py` | `Controller`, `GAINS`, `BARRIERS`, `box_sdf`, `enable_compilation_cache`, `INFEASIBLE_TOL`, `CACHE_DIR` | OSCBF controller: one QP per step. |
| `noise.py` | `NoiseParams`, `Noise`, `Route`, `transport` | Seeded, smooth aim error for DART-style perturbed demonstrations. |
| `description.py` | `ROBOTS`, `ROBOTS_DIR`, `PIPELINE_VERSION`, `build`, `main`, helpers | Offline pipeline: Isaac USD -> URDF + XRDF + `description.json` + `<robot>.usda`. Only `main()` starts Isaac Kit. |

### Targets

`Target` is a frozen dataclass in the robot base frame.

| Field | Default | Meaning |
|---|---|---|
| `mode` | `POSE` | `POSE` = 0, `TWIST` = 1, `JOINTS` = 2 (the same numbers as `guide_msgs/MotionTarget` `MODE_*`). |
| `position` | zeros(3) | m. |
| `rotation` | identity 3x3 | Tool orientation. |
| `twist` | zeros(6) | `[v m/s, w rad/s]`, `TWIST` mode. |
| `joints` | empty | rad, arm joints. For `POSE`: the optional posture the null space is pulled to. |
| `gripper_width` | NaN | m, absolute. NaN leaves the gripper as it is. |
| `clean` | NaN(3) | m, `POSE`: the unperturbed path's point. |

| Function or class | Contract |
|---|---|
| `delta_action_to_target(action, measured_pose)` | robosuite `OSC_POSE` goal in metres: `action = [dx dy dz, rx ry rz, gripper width]`, clamped per axis to `MAX_DPOS` (0.05 m) and `MAX_DROT` (0.5 rad), applied to the measured pose. Raises `ValueError` on a non-finite action. |
| `from_libero_normalized(a)` / `to_libero_normalized(a)` | Inverse pair between LIBERO's `[-1, 1]` action and the metric one (gripper -1 open .. +1 closed <-> width, `OPEN_WIDTH` 0.08 m). |
| `TargetHolder(stale_after=0.25)` | Single-slot latest target. `put(target)` from the ROS thread, `get(now)` from the physics callback returns `(target or None, stale)`. Stale = nothing new for `stale_after` s, or the clock ran backwards. |

### Planner

`plan(model, goal, q, speed=SPEED/MAX_SPEED, route=None, v0=0.0, stop=True)` returns `Target`s 50 ms apart (`DT`), the last one the goal.

| Goal mode | Result |
|---|---|
| `POSE` | Straight line (slerp for orientation), each waypoint tracked by Pink IK under the URDF joint limits. Each target carries its IK configuration in `joints`. With `route`, the target follows the `noise.Route` and carries its clean point in `clean`. |
| `JOINTS` | Joint-space interpolation. Raises `PlanningError` outside the URDF limits. |
| `TWIST` | Returned unchanged as `[goal]`. |

`speed` is GUIDE-EX's value in (0, 1]; cruise speed is `speed * MAX_SPEED` (0.5 m/s). Arrival decays as `v_max (1 - e^(-d/lam))`, the start ramps mirrored, both capped by the URDF velocity and XRDF acceleration limits. Non-finite input raises `PlanningError`; `speed <= 0` raises `ValueError`. Other constants: `V_FLOOR` 5 mm/s, `POS_TOL` 1 mm, `ROT_TOL` 0.5 deg, `EXTRA_STEPS` 20.

### Controller

`Controller(model, mode="torque", gains=None, barriers=None, q_rest=None, obstacle_boxes=0)`; `mode` is `"torque"` or `"velocity"`. Gains merge as `GAINS[mode]`, then `model.gains[mode]` (from `description.json`), then the `gains` argument. Barriers merge the same way over `BARRIERS`.

| Method | Contract |
|---|---|
| `warm_up()` | Compiles the step, returns seconds taken. Without it the first physics step stalls. |
| `step(target, q, qd)` | Torques (torque mode) or joint velocities (velocity mode). `JOINTS` targets use a joint-space task; `POSE` targets use the pose task with `target.joints` as posture. Below 6 DOF only `JOINTS` is accepted (`ValueError` otherwise). An infeasible or non-finite QP counts in `events["infeasible"]`; torque mode then returns gravity compensation with damping, velocity mode returns zeros. Output is clipped to effort or velocity limits. |
| `set_obstacles(poses, half_extents, margins)` | Places the `obstacle_boxes` boxes (base frame); shapes `(B,4,4)`, `(B,3)`, `(B,)`. No recompile. |
| `barrier_values(q)` | Every barrier `h(q)`; all > 0 means inside the safe set. |

| `GAINS` key | Mode | Default |
|---|---|---|
| `kp`, `kd` | torque | 150, 2 sqrt(150) |
| `kp_null`, `kd_null` | torque | 10, 2 sqrt(10) |
| `kp_joint`, `kd_joint` | torque | 150, 2 sqrt(150) |
| `kp_pos`, `kp_rot` | velocity | 50, 20 |
| `kp_null`, `kp_joint` | velocity | 10, 20 |

| `BARRIERS` key | Default | Meaning |
|---|---|---|
| `workspace` | `[[-1,1],[-1,1],[-0.05,1.3]]` | Tool box in the base frame, m. |
| `singularity` | `1e-3` | Product of the Jacobian's singular values must stay above it. |
| `min_group_gap` | `2` | Self-collision between link groups at least this many joints apart. |
| `softmin_beta` | `1000.0` | 1/m, sharpness of the soft minimum over sphere gaps. |

`enable_compilation_cache(path=CACHE_DIR)` turns on JAX's persistent cache (`~/.cache/guide_motion/jax`); it must run before any JAX computation in the process.

### Model

`Model.load(robot)` takes a folder name under `guide_motion/robots` or a directory path; a known name wins over a same-named directory in the cwd. It reads `<name>.urdf`, `<name>.xrdf` and the optional `description.json`.

| Member | Meaning |
|---|---|
| `arm_joints`, `nq_arm` | From the XRDF `cspace.joint_names`. |
| `lower`, `upper`, `max_effort`, `max_velocity`, `home` | Limits from the URDF, home from XRDF `default_joint_positions`. |
| `tool_frame`, `ee_offset`, `base_link` | First XRDF `tool_frames` entry (must be rigid on the last joint), its placement, the URDF root link. |
| `gripper_joints`, `gripper_scale`, `gripper_unit` | Width `w` maps to `joint_i = scale_i * w`; from `description.json` `gripper`, `null` means no gripper. |
| `gains`, `barriers` | Per-robot overrides read from `description.json`. |
| `sphere_*`, `ignore`, `add_spheres(link, centers, radii)` | Self-collision spheres from the XRDF; a controller built after `add_spheres` sees them. |
| `manipulator` | OSCBF's JAX model, built lazily (only the control process imports JAX). |
| `ee_pose(q)`, `tcp_twist(q, qd)`, `ee_speed(q, qd)` | Pinocchio kinematics at the tool frame. |
| `set_mass_properties(masses, coms, inertias, extra_links=None)` | Uses the simulator's masses; returns `False` when nothing changed. |
| `set_gravity(gravity)` | Base-frame gravity for a tilted mount; returns `False` when unchanged. |

### Noise

`Noise(NoiseParams)` draws seeded perturbed routes (`Noise.episode(*key, clean=False)`, `Noise.move()`, `Noise.route(...)`). A key repeats its routes. The planner follows a `Route` through `plan(route=...)`.

| `NoiseParams` field | Default | Meaning |
|---|---|---|
| `sigma` | 0.012 | m, largest std of the deviation. |
| `decay` | 0.03 | m, convergence length at `v_ref`. |
| `v_ref` | 0.1 | m/s. |
| `ell` | 0.15 | m, correlation length of the bias. |
| `spacing` | 0.05 | m, control point spacing mid-move. |
| `min_spacing` | 0.1 | Spacing at a precise end, share of `spacing`. |
| `width` | 0.35 | Mid-move Gaussian std, share of the move. |
| `p_perturb` | 0.6 | Chance a move asked to be perturbed is. |
| `blend` | 0.04 | m, corner cut at a free junction. |
| `speed_scale` | (0.7, 1.3) | Per-move speed factor range. |
| `aim` | 0.03 | m, horizontal miss radius of an aimed free end. |
| `aim_ramp` | 0.1 | m, length over which the miss builds and fades. |
| `seed` | `None` | Master seed; `None` draws one. |

## Robot descriptions

Each folder under `guide_motion/robots/` is one robot profile, see [robots/README.md](guide_motion/robots/README.md). `description.py` builds them from Isaac's robot USD; the `ROBOTS` dict there is the only per-robot table. `PIPELINE_VERSION` (currently 2) is stored in each `description.json` and checked by `test_robots.py`. `main()` needs Isaac Kit and runs once per robot, see the module docstring for the command.

## Used by

| Consumer | Uses |
|---|---|
| `guide_core/guide_core/control/oscbf_host.py` | `Model`, `Controller`, `plan`, `Target`, `TargetHolder`, `description`. |
| `guide_core/guide_core/ros/guide_ros.py` | `Target` and the mode constants (message to `Target`). |
| `guide_core/guide_core/scene/robot_profile.py` | `description.ROBOTS_DIR`, `Model.load`, `description.json`, `<p>.usda`. |

## Tests

```bash
cd ~/ros2_ws/src/guide
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .pixi/envs/default/bin/python -m pytest -q guide_motion/test
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` keeps the ROS pytest plugins out. The files under `guide_motion/test/`:

| File | Covers |
|---|---|
| `test_targets.py` | Action conversion, `TargetHolder`. |
| `test_planner.py` | Profile, IK plans, errors. |
| `test_control.py`, `test_obstacles.py`, `test_oscbf.py` | Controller, obstacle barriers, OSCBF dynamics against Pinocchio. |
| `test_noise.py` | Routes and seeding. |
| `test_model.py` | `Model` loading and dynamics. |
| `test_description.py` | The description pipeline (no Isaac), using `test/data/`. |
| `test_robots.py` | Committed robots load, are collision-free at home, files exist. |

## Known gaps

- `description.py` hard-codes `FRANKA_DESCRIPTION = ~/ros2_ws/src/franka_description` and its docstring command uses `~/ros2_ws/src/guide/.pixi/...`. Rebuilding a description on another layout needs `--franka-description`; the module docstring path is not portable.
- `Model.__init__` assumes a Franka hand (`<prefix>_finger_joint1`, scale 0.5) when `description.json` has no `gripper` key. A non-Franka robot without that key gets a wrong gripper silently.
- `Model.load` falls back to `Path(robot)` whenever the named folder lacks its URDF or XRDF; a typo in a robot name surfaces as a missing-file error in the cwd, not as "unknown robot".
- `planner.py` uses one turn-to-metres ratio for every speed (marked `ponytail:` in code): at speed 1.0 the hand turn rate (5 rad/s) exceeds Franka's 2.5 rad/s Cartesian limit.
- `TargetHolder.get` updates `_seen` and `_fresh_at` without the lock; it is safe only with a single consumer thread.
- The `guide_motion/external/oscbf` directory is empty in a checkout without `git submodule update --init`; `control.py` and `Model.manipulator` then fail on `import oscbf`, and the `oscbf` symlink dangles.
- No docs page under `docs/` owns the motion layer yet; this README is the only reference besides the specs under `docs/superpowers/`.
