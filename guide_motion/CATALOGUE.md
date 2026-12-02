# guide_motion catalogue

> **Scope.** For developers who plan or control a robot arm in GUIDE and need the choosable modes.
> Target and planner goal modes and controller modes. Source of truth: `guide_motion/guide_motion/targets.py`
> (`POSE`, `TWIST`, `JOINTS`), `planner.py` (`plan`), `control.py` (`Controller`). Robot profiles have
> their own [catalogue](guide_motion/robots/CATALOGUE.md). Back to the [guide_motion README](README.md).

## Target and goal modes

`Target.mode` (`POSE` = 0, `TWIST` = 1, `JOINTS` = 2) selects what a target asks for; the planner
handles a goal of each mode as follows.

| Goal mode | Result |
|---|---|
| `POSE` | Straight line (slerp for orientation), each waypoint tracked by Pink IK under the URDF joint limits. Each target carries its IK configuration in `joints`. With `route`, the target follows the `noise.Route` and carries its clean point in `clean`. |
| `JOINTS` | Joint-space interpolation. Raises `PlanningError` outside the URDF limits. |
| `TWIST` | Returned unchanged as `[goal]`. |

## Controller modes

`Controller(model, mode=...)`.

| Mode | Output | Gains used (see README `GAINS`) | Infeasible or non-finite QP |
|---|---|---|---|
| `"torque"` | Joint torques, clipped to effort limits. | `kp`, `kd`, `kp_null`, `kd_null`, `kp_joint`, `kd_joint` | Gravity compensation with damping. |
| `"velocity"` | Joint velocities, clipped to velocity limits. | `kp_pos`, `kp_rot`, `kp_null`, `kp_joint` | Zeros. |
