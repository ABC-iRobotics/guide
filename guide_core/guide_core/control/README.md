# guide_core.control

> **Scope.** For GUIDE developers changing how a robot is driven inside the simulator. The controller
> itself (`Controller`, `Model`, planner, targets) lives in `guide_motion`, not here.

One module, `oscbf_host.py`: `OscbfHost` runs `guide_motion`'s OSCBF controller inside Isaac's physics
step for one robot that has `controller: oscbf`. Unlike the rest of the package it imports Isaac Sim,
`warp`, `pxr` and `guide_motion` at module top, so it loads only inside a running Isaac process (tests
stub those: `test/test_oscbf_host.py`).

## Modules

| Symbol | Purpose |
|---|---|
| `OscbfHost` | Per-robot host: holds the target slot, registers the physics callbacks, attaches on the first substep after play, writes efforts or velocity targets. |
| `obstacle_config(scene, oscbf)` | Merge the scene's `obstacles` and the robot's `oscbf.obstacles` with `OBSTACLE` defaults; validate. Returns `(entries, update_hz)`. |
| `prim_boxes`, `prepare_obstacle` | Boxes of an obstacle prim (per collider or one oriented box); optionally make its rigid body kinematic. |
| `include_attached_bodies`, `attached_spheres` | Fold bodies hung off the robot by fixed joints (a wrist camera) into its articulation and cover them with collision spheres. |
| `apply_mass_overrides` | Copy mass, centre of mass and inertia from the `guide_motion` robot layer onto a scene that embeds the bare asset. |
| Constants | `DYNAMICS_TOL = 1e-3`, `HOME_SPEED = 1.0`, `RATE = {torque: 60, velocity: 60}` Hz, `OBSTACLE` defaults. |

## Data flow

```mermaid
flowchart LR
    topic["motion_target topic"] --> ros["guide_ros subscriber<br/>(filter)"]
    ros --> holder["TargetHolder<br/>single slot"]
    pre["PHYSICS_PRE_STEP"] --> ctl["OscbfHost._control"]
    holder --> ctl
    ctl --> drives["efforts / velocity targets"]
    ctl --> rec["joint_target, clean_target<br/>(read by the recorder)"]
```

`_subscribe_motion_target` in [ros](../ros/README.md) validates a `MotionTarget` and puts it in
`OscbfHost.holder` (stale after 0.25 s). On every `PHYSICS_PRE_STEP` `_on_step` attaches once, then runs
`_control`: read `q`, `qd`, take the latest target, step the controller, write the drives.

| Behaviour | Detail |
|---|---|
| Rate | Controller steps every `round(1 / (dt * rate))` substeps; in torque mode the last effort is rewritten on the substeps between. |
| Stale target | After 0.25 s without a target the host holds the latched pose (or joints for an arm under 6 DOF). |
| Attach | Reads PhysX mass properties, recompiles if they differ from the description, checks the controller's `M` and `g` against PhysX within `DYNAMICS_TOL`, moves the arm to `q_rest` if outside the barriers, switches drives to effort or velocity. |
| Refusal | Any failed check or exception sets `diagnostics["refused"]`, puts the arm back on position drives and stops controlling; the robot stays position-driven. `Register` reports it in `message`. |
| Reset | `home()` plans a joint path to `q_rest` at `HOME_SPEED` and holds it; `reset_time` lets the ROS layer drop targets published before the Reset. |
| Stop | `_on_stop` clears the attach state and swaps the holder; a home hold survives. |
| Recorded action | `joint_target`, `clean_target`, `clean_rotation` are set every controller step and read by `SceneOrchestrator.record_step`. |

## Configuration (`robots.<name>.oscbf` in a task's `init.yaml`)

`_attach_oscbf` in [core](../core/README.md) reads these; the surrounding `init.yaml` is documented in
[init.yaml](../../../docs/block_bin/init.md).

| Key | Default | Meaning |
|---|---|---|
| `robot` | `fr3` (filled by `robot_profile.resolve` to the profile name) | `guide_motion` robot to load. |
| `mode` | `torque` | `torque` (effort drives) or `velocity` (force drives with damping). |
| `gains` | none | Controller gains, passed to `Controller`. |
| `rate` | `RATE[mode]` = 60 Hz | Controller step rate in Hz. |
| `barriers` | none | Barrier settings, passed to `Controller`. |
| `obstacles` | none | Per-robot obstacle entries, merged after the scene's `obstacles`. |
| `obstacle_update_hz` | scene's `obstacle_update_hz`, else `0` | Obstacle pose refresh while playing; `0` refreshes at registration, play, Randomize and Reset only. |

An obstacle entry takes `path` (required, scene-relative), `shape` (`collision` or `obb`, default
`collision`), `margin` (m, default `0.01`) and `kinematic` (default `false`); other keys raise.

## Used by

`_attach_oscbf` in [core](../core/README.md) builds the host at registration; [ros](../ros/README.md)
subscribes its topic and reads `holder`, `reset_time`, `diagnostics`, `model`; [scene](../scene/README.md)
reads `joint_target` and the clean targets; `SceneManager`'s Randomize and Reset commands call
`refresh_obstacles` and `home`.

## Known gaps

- `OscbfHost.__init__` indexes `RATE[mode]` when no `rate` is given, so an unknown `mode` raises
  `KeyError` there; with a `rate` it is not validated before `Controller`.
- `_attach` reads the private `_physics_articulation_view` of the articulation for a faster path; an Isaac
  update that renames it silently falls back to the slower API I/O (and refuses robots with extra links).
- `_on_stop` has a race it marks with `ponytail`: a target put while the holder is swapped lands in the old
  slot and is lost until the next one.
- `OscbfHost.__init__` keeps constructing after `_refuse` in the mass-override branch; a refused host still
  compiles the controller and registers its callbacks, which then return early.
