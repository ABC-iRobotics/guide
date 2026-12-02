"""guide_motion's OSCBF controller inside Isaac's physics step, for one robot (S2b spec 4.3).

Before each physics substep (SimulationManager PHYSICS_PRE_STEP, main thread): read q and
qd, take the latest target from a single-slot holder that GUIDE's ROS thread writes, step
the controller, write joint efforts (torque) or velocity targets (velocity). Nothing goes
over ROS per substep; states return over the existing per-frame /joint_states.
"""

import itertools
import json

import numpy as np
import warp as wp
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils.stage import get_current_stage
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from pxr import Sdf, Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation

from guide_motion import description
from guide_motion.control import Controller, enable_compilation_cache
from guide_motion.model import GRAVITY, Model
from guide_motion.planner import DT as TARGET_DT
from guide_motion.planner import plan
from guide_motion.targets import JOINTS, POSE, Target, TargetHolder

DYNAMICS_TOL = 1e-3  # controller M and g vs PhysX, relative (S2b spec 4.2.5)
HOME_SPEED = 1.0  # Reset's homing at GUIDE-EX speed 1.0: the planner caps each joint below its URDF velocity limit
RATE = {"torque": 60.0, "velocity": 60.0}  # Hz without an oscbf.rate: once per rendered frame, physics 120 Hz (Ruling 12, spec Q4)
OBSTACLE = {"path": None, "shape": "collision", "margin": 0.01, "kinematic": False}  # an init.yaml obstacles entry, defaults
PURPOSES = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide]  # S1 hides MJCF colliders as guide


def obstacle_config(scene: dict, oscbf: dict) -> tuple:
    """init.yaml's obstacles: the scene's `obstacles` then this robot's `oscbf.obstacles`, each with the
    OBSTACLE defaults, and the update rate (Hz; the robot's `obstacle_update_hz` over the scene's, 0 = only
    at registration, play and after every Randomize and Reset). A malformed entry fails the registration."""
    entries = []
    for where, items in (("obstacles", scene.get("obstacles")), ("oscbf.obstacles", oscbf.get("obstacles"))):
        for item in items or []:
            if not isinstance(item, dict) or not isinstance(item.get("path"), str):
                raise ValueError(f"{where}: {item!r} has no path")
            entry, at = {**OBSTACLE, **item}, f"{where} {item['path']}"
            if set(item) - set(OBSTACLE):
                raise ValueError(f"{at}: unknown keys {sorted(set(item) - set(OBSTACLE))}, not in {sorted(OBSTACLE)}")
            if entry["shape"] not in ("collision", "obb"):
                raise ValueError(f"{at}: shape {entry['shape']!r}, not collision | obb")
            try:
                entry["margin"] = float(entry["margin"])
            except (TypeError, ValueError):
                entry["margin"] = float("nan")
            if not entry["margin"] >= 0.0:
                raise ValueError(f"{at}: margin {item['margin']!r}, not a distance >= 0 in m")
            entries.append(entry)
    return entries, float(oscbf.get("obstacle_update_hz", scene.get("obstacle_update_hz", 0.0)))


def _rotation(A, what):
    """A 3x3 linear map as (rotation, per-axis scale). A sheared one (a rotation under a non-uniform scale) has no
    box of that shape: it fails, `what` named."""
    scale = np.linalg.norm(A, axis=0)
    if scale.min() <= 1e-12:
        raise ValueError(f"{what}: zero scale on an axis, no box fits it")
    R = A / scale
    if np.abs(R.T @ R - np.eye(3)).max() > 1e-6:
        raise ValueError(f"{what}: sheared transform (a rotation under a non-uniform scale), no box fits it")
    return R, scale


def _rigid(matrix, what) -> np.ndarray:
    """A USD local-to-world matrix (row vectors) as a 4x4 pose (column vectors) without its scale."""
    T = np.array(matrix, float).T
    T[:3, :3] = _rotation(T[:3, :3], what)[0]
    return T


def _owner(prim, api):
    """`prim` or its nearest ancestor with `api` applied; an invalid prim if none has."""
    while prim.IsValid() and not prim.HasAPI(api):
        prim = prim.GetParent()
    return prim


def prim_boxes(stage, path: str, shape: str):
    """(T_prim_box (n, 4, 4), half extents (n, 3)) in the prim's unscaled frame. collision: one box per
    collider gprim under it, a Cube's own, any other gprim's local bound; obb: the prim's local bound."""
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        raise ValueError(f"obstacle {path}: no such prim")
    xforms, bounds = UsdGeom.XformCache(), UsdGeom.BBoxCache(Usd.TimeCode.Default(), PURPOSES)
    parts = [prim] if shape == "obb" else [
        p for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
        if p.IsA(UsdGeom.Gprim) and p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is not False]
    to_prim = np.linalg.inv(_rigid(xforms.GetLocalToWorldTransform(prim), path))
    poses, halves = [], []
    for part in parts:
        if part.IsA(UsdGeom.Cube):
            centre, half = np.zeros(3), np.full(3, UsdGeom.Cube(part).GetSizeAttr().Get() / 2.0)
        else:
            box = bounds.ComputeUntransformedBound(part).ComputeAlignedRange()
            if box.IsEmpty():
                continue
            centre, half = (np.array(box.GetMin()) + box.GetMax()) / 2.0, (np.array(box.GetMax()) - box.GetMin()) / 2.0
        M = to_prim @ np.array(xforms.GetLocalToWorldTransform(part), float).T
        T = np.eye(4)
        (T[:3, :3], scale), T[:3, 3] = _rotation(M[:3, :3], f"obstacle {path}: collider {part.GetPath()}"), M[:3, :3] @ centre + M[:3, 3]
        poses.append(T)
        halves.append(half * scale)
    if not poses:
        raise ValueError(f"obstacle {path}: no {'collider gprims' if shape == 'collision' else 'geometry'} under it")
    return np.array(poses), np.array(halves)


def prepare_obstacle(stage, path: str, kinematic: bool):
    """The obstacle's prim, the rigid body it is (or is part of) made kinematic if asked (before play). A rigid body
    below it would move apart from its boxes; an articulation cannot be kinematic, nor a prim no rigid body owns
    (it is static already): each fails the registration, the prim named."""
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        raise ValueError(f"obstacle {path}: no such prim")
    below = [p for p in Usd.PrimRange(prim) if p != prim and p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if below:
        raise ValueError(f"obstacle {path}: rigid body {below[0].GetPath()} under it moves on its own; list it instead")
    if kinematic:
        articulation = _owner(prim, UsdPhysics.ArticulationRootAPI)
        inside = [p for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if articulation.IsValid() or inside:
            raise ValueError(f"obstacle {path}: kinematic, but {(articulation if articulation.IsValid() else inside[0]).GetPath()} is an articulation")
        body = _owner(prim, UsdPhysics.RigidBodyAPI)
        if not body.IsValid():
            raise ValueError(f"obstacle {path}: kinematic, but no rigid body at or above it: it is static already")
        UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)
    return prim


def attached_spheres(stage, changed, links) -> list:
    """Spheres covering each body include_attached_bodies joined: its colliders' box in its own frame, cut
    along the longest side into near-cubes, one sphere around each. [(link, body, centres (n, 3) in the
    link's USD frame, radii)], link the robot link it hangs off (directly or through other joined bodies)."""
    parent = {}
    for joint, body, _ in changed:
        j = UsdPhysics.Joint(stage.GetPrimAtPath(joint))
        b0, b1 = (str(rel.GetTargets()[0]) for rel in (j.GetBody0Rel(), j.GetBody1Rel()))
        parent[body] = b0 if b1 == body else b1
    signs = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))
    xforms, out = UsdGeom.XformCache(), []
    for body in parent:
        link = parent[body]
        while link in parent:
            link = parent[link]
        try:
            poses, halves = prim_boxes(stage, body, "collision")
        except ValueError:  # no colliders: nothing it could hit
            continue
        corners = (poses[:, None, :3, :3] @ (signs[None] * halves[:, None])[..., None])[..., 0] + poses[:, None, :3, 3]
        lo, hi = corners.reshape(-1, 3).min(axis=0), corners.reshape(-1, 3).max(axis=0)
        size, axis = hi - lo, int(np.argmax(hi - lo))
        n = int(np.ceil(size[axis] / max(np.delete(size, axis).max(), 1e-3) - 1e-9))
        step = np.eye(3)[axis] * size[axis] / n
        centres = lo + np.where(np.arange(3) == axis, 0.0, size / 2.0) + (np.arange(n)[:, None] + 0.5) * step
        radius = 0.5 * np.linalg.norm(np.where(np.arange(3) == axis, size[axis] / n, size))
        T = np.linalg.inv(_rigid(xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(link)), link)) @ _rigid(
            xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(body)), body)
        out.append((link.rsplit("/", 1)[1], body, centres @ T[:3, :3].T + T[:3, 3], np.full(n, radius)))
    return out


def apply_mass_overrides(stage, articulation_root: str, robot: str) -> list:
    """Copy robots/<robot>/<robot>.usda's mass, COM and inertia onto the scene's robot (before play).

    Controller ruling 2026-10-20: a scene that embeds the bare asset (block_bin.usd: the FR3) then
    simulates the masses the description was built on. Only the layer is read; its reference to
    Isaac's asset is never resolved. Returns the override links the scene lacks (nothing written then).
    """
    layer = Sdf.Layer.FindOrOpen(str(description.ROBOTS_DIR / robot / f"{robot}.usda"))
    overs = list(layer.GetPrimAtPath(f"/{layer.defaultPrim}").nameChildren)  # ponytail: direct children, as both layers are
    prims = {over.name: stage.GetPrimAtPath(f"{articulation_root}/{over.name}") for over in overs}
    missing = [name for name, prim in prims.items() if not prim.IsValid()]
    if missing:
        return missing
    for over in overs:
        prim = prims[over.name]
        if not prim.HasAPI(UsdPhysics.MassAPI):
            UsdPhysics.MassAPI.Apply(prim)
        for attribute in over.attributes:  # a value already there stays unwritten: nothing for PhysX to re-parse
            if prim.GetAttribute(attribute.name).Get() != attribute.default:
                prim.CreateAttribute(attribute.name, attribute.typeName, custom=attribute.custom).Set(attribute.default)
    return []


def include_attached_bodies(stage, articulation_root: str, links) -> list:
    """Bodies hung off this robot by fixed joints excluded from its articulation join it (before play).

    Controller ruling (B5-3): block_bin's wrist camera (0.2 kg on fr3_hand) sat outside the articulation,
    so PhysX's M and g, which the attach check reads, never saw its weight (6.8 mm EE error). As
    articulation links the attach fold models them. Only fixed joints under the robot's prim with one
    body a link of this robot (transitively: a body that joined counts) and the other a rigid body
    under the robot's prim in no other articulation; never the world, never a loop between two links.
    Nor a body a non-excluded joint already ties into a tree (a loop) or any joint fixes to the world
    (a second anchor, e.g. a pedestal): FIX B5-4.
    Returns [(joint, body, authored mass or None)] for the joints it changed.
    """
    root = stage.GetPrimAtPath(articulation_root)
    members = {str(prim.GetPath()) for prim in Usd.PrimRange(root) if prim.GetName() in links}
    tied = set()
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            bodies = [str(path) for rel in (joint.GetBody0Rel(), joint.GetBody1Rel()) for path in rel.GetTargets()]
            if not joint.GetExcludeFromArticulationAttr().Get() or len(bodies) == 1:  # in a tree, or fixed to the world
                tied.update(bodies)
    changed, growing = [], True
    while growing:
        growing = False
        for prim in Usd.PrimRange(root):
            joint = UsdPhysics.Joint(prim)
            if not prim.IsA(UsdPhysics.FixedJoint) or not joint.GetExcludeFromArticulationAttr().Get():
                continue
            bodies = [str(path) for rel in (joint.GetBody0Rel(), joint.GetBody1Rel()) for path in rel.GetTargets()]
            if len(bodies) != 2 or sum(body in members for body in bodies) != 1:  # the world, no robot link, or a loop
                continue
            other = next(b for b in bodies if b not in members)
            if other in tied:
                continue
            body = stage.GetPrimAtPath(other)
            owner = _owner(body, UsdPhysics.ArticulationRootAPI)
            if not body.HasAPI(UsdPhysics.RigidBodyAPI) or owner.GetPath() != root.GetPath():  # outside, or another articulation
                continue
            joint.GetExcludeFromArticulationAttr().Set(False)
            members.add(str(body.GetPath()))
            mass = UsdPhysics.MassAPI(body).GetMassAttr().Get() if body.HasAPI(UsdPhysics.MassAPI) else None
            changed.append((str(prim.GetPath()), str(body.GetPath()), mass))
            growing = True
    return changed


class OscbfHost:
    def __init__(self, articulation_root: str, robot: str = "fr3", mode: str = "torque", gains=None,
                 rate=None, barriers=None, q_rest=None, logger=None, obstacles=(), obstacle_update_hz=0.0):
        """obstacles: obstacle_config entries, paths absolute: OSCBF barriers, poses refreshed at registration,
        every attach, refresh_obstacles (GUIDE's Randomize and Reset) and obstacle_update_hz while playing."""
        self.holder = TargetHolder(stale_after=0.25)
        self.reset_time = None  # sim time (/clock's) of the last Reset; guide_ros drops targets stamped at or before it
        self.mode, self.rate, self._logger = mode, rate or RATE[mode], logger
        self.diagnostics = {"stale": True, "infeasible": 0, "refused": None}
        self.model = Model.load(robot)
        layer = description.ROBOTS_DIR / robot / f"{robot}.usda"
        meta = self.model.robot_dir / "description.json"
        meta = json.loads(meta.read_text()) if meta.is_file() else {}
        if q_rest is not None:  # GUIDE passes every default_joint_state: the arm's come first
            q_rest = list(q_rest)[:len(self.model.arm_joints)]
        if not ("mass_override" in description.ROBOTS.get(robot, {}) or meta.get("mass_override")):
            pass  # no override recipe: the description was built on the asset's own masses
        elif not layer.is_file():
            self._refuse(f"mass overrides: {layer} does not exist")
        elif missing := apply_mass_overrides(get_current_stage(), articulation_root, robot):
            # else the step would recompile to the asset's masses at attach and pass its M/g check
            self._refuse(f"mass overrides: {articulation_root} has no {missing}")
        stage = get_current_stage()
        changed = include_attached_bodies(stage, articulation_root, self.model.usd_to_urdf)
        for joint, body, mass in changed:
            self._log("info", f"{body} (mass {'from its colliders' if mass is None else f'{mass} kg'}) joins the articulation: "
                              f"{joint} no longer excluded; folded into the model at attach")
        for link, body, centres, radii in attached_spheres(stage, changed, self.model.usd_to_urdf):
            X = self.model.usd_to_urdf.get(link, np.eye(4))  # the link's USD body frame -> its URDF frame
            self.model.add_spheres(link, centres @ X[:3, :3].T + X[:3, 3], radii)
            self._log("info", f"{body}: {len(radii)} collision spheres of {1e3 * radii[0]:.0f} mm on {link}")
        self._obstacles = [(prepare_obstacle(stage, o["path"], o["kinematic"]), *prim_boxes(stage, o["path"], o["shape"]), o["margin"])
                           for o in obstacles]
        self._base = next((p for p in Usd.PrimRange(stage.GetPrimAtPath(articulation_root)) if p.GetName() == self.model.base_link), None)
        if self._obstacles and self._base is None:
            raise ValueError(f"obstacles: no {self.model.base_link} under {articulation_root} to place them from")
        if self._base is not None:  # a base mounted tilted (the dVRK arms) sees world -z gravity elsewhere in its frame
            world_to_base = self.model.usd_to_urdf.get(self.model.base_link, np.eye(4))[:3, :3] @ _rigid(
                UsdGeom.XformCache().GetLocalToWorldTransform(self._base), self._base.GetPath())[:3, :3].T
            self.model.set_gravity(world_to_base @ GRAVITY)
        self._obstacle_dt = 1.0 / obstacle_update_hz if obstacle_update_hz > 0 else 0.0
        self._box_owners = [str(prim.GetPath()) for prim, _, half, _ in self._obstacles for _ in half]  # one barrier row each
        self._settings = (mode, gains, barriers, q_rest, len(self._box_owners))
        enable_compilation_cache()
        self._controller = Controller(self.model, *self._settings)
        self._log("info", f"{robot} {mode}: OSCBF step compiled in {self._controller.warm_up():.1f} s")
        self.refresh_obstacles()
        for (prim, _, half, margin), o in zip(self._obstacles, obstacles):
            self._log("info", f"obstacle {prim.GetPath()}: {o['shape']}, {len(half)} boxes, margin {margin} m{', kinematic' if o['kinematic'] else ''}; "
                              f"pose read on play, Randomize and Reset{f' and at {obstacle_update_hz} Hz' if self._obstacle_dt else ''}")
        if np.min(self._controller.barrier_values(self._controller.q_rest)) <= 0.0:  # attach sends the arm there
            self._refuse(f"q_rest {np.round(self._controller.q_rest, 4).tolist()} breaks the controller's barriers "
                         f"({self._breach(self._controller.q_rest)})")
        self._arm = Articulation(articulation_root)
        self._attached, self._switched, self._t, self._k = False, False, 0.0, 0
        self._u, self._hold, self._width, self._home, self._homing = None, None, None, None, None
        self.joint_target, self.clean_target, self.clean_rotation = None, None, None  # set every controller step (_control)
        SimulationManager.register_callback(self._on_step, SimulationEvent.PHYSICS_PRE_STEP)
        SimulationManager.register_callback(self._on_stop, SimulationEvent.SIMULATION_STOPPED)

    def home(self) -> None:
        """Ruling 2: GUIDE's Reset under controller: oscbf. An effort- or velocity-driven arm ignores
        drive targets, so drive it home: Plan A's joint plan from the q at the next controller step,
        one target per 50 ms of the physics clock, then the home configuration held. Exempt from
        staleness until the next fresh target arrives (it replaces this one in the holder). A step
        target instead ran joints past their URDF velocity limits (controller, B3b). Home is q_rest, the
        scene's default_joint_states, as for the attach teleport and the nullspace (FINAL-B M1). Reset's
        reset.yaml drives the fingers behind the host's back, so the next width is written whatever it is."""
        self._home = Target(mode=JOINTS, joints=np.asarray(self._controller.q_rest, float).copy())
        self._width = None
        # before the put: a target the solver published before this Reset, still in flight, carries a stamp
        # at or before it and is dropped (FIX C2-2); every later one comes after the solver's wait for home
        self.reset_time = SimulationManager.get_simulation_time()
        self.holder.put(self._home)

    def refresh_obstacles(self) -> None:
        """The obstacles' poses on the stage (USD; PhysX writes moving bodies back) -> the controller's base-frame boxes."""
        if not self._obstacles:
            return
        xforms = UsdGeom.XformCache()
        to_base = self.model.usd_to_urdf.get(self.model.base_link, np.eye(4)) @ np.linalg.inv(_rigid(xforms.GetLocalToWorldTransform(self._base), self._base.GetPath()))
        poses = [to_base @ _rigid(xforms.GetLocalToWorldTransform(prim), prim.GetPath()) @ boxes for prim, boxes, _, _ in self._obstacles]
        halves = [half for _, _, half, _ in self._obstacles]
        margins = [np.full(len(half), margin) for _, _, half, margin in self._obstacles]
        self._controller.set_obstacles(np.concatenate(poses), np.concatenate(halves), np.concatenate(margins))

    def _breach(self, q) -> str:
        """What puts q outside the controller's barriers: joints outside their limits, and the lowest barrier."""
        h = np.asarray(self._controller.barrier_values(q))
        outside = [j for j, x, lo, hi in zip(self.model.arm_joints, q, self.model.lower, self.model.upper) if not lo <= x <= hi]
        i, first = int(np.argmin(h)), len(h) - len(self._box_owners)  # the obstacle boxes' rows come last
        obstacle = f" (obstacle {self._box_owners[i - first]})" if i >= first else ""
        return (f"joints outside their limits: {outside}; " if outside else "") + f"lowest barrier #{i}{obstacle} = {h.min():.4g}"

    def _log(self, level, message):
        if self._logger is not None:
            getattr(self._logger, level)(f"[oscbf] {message}")

    def _refuse(self, reason: str) -> bool:
        """Spec 8: not registered for OSCBF control, with the failing check named; the robot stays position-driven."""
        self.diagnostics["refused"] = reason
        self._log("error", f"robot not registered for OSCBF control, refused: {reason}; it stays position-driven")
        return False

    def _on_stop(self, event) -> None:
        self._attached = self._switched = False  # PhysX rebuilds the articulation (gains, modes) on the next play
        self.reset_time = None  # /clock restarts at 0 on play: an old Reset time would drop every new target
        # The physics clock restarts on play: a target from before the stop would turn fresh again
        # once the new clock passed the time it was put at. Targets put from now on go to the new slot.
        # ponytail: a put racing this swap lands in the old slot and is lost; the next 20 Hz target replaces it
        latest, _ = self.holder.get(self._t)
        self.holder = TargetHolder(stale_after=0.25)
        if latest is not None and latest is self._home:
            self.holder.put(latest)  # Ruling 2: Reset's home hold never goes stale, a stop included

    def _on_step(self, dt, context) -> None:
        if self.diagnostics["refused"]:
            return
        try:
            if self._attached or self._attach(dt):
                self._control(dt)
        except Exception as error:  # in the physics callback: never leave an effort-driven arm limp, nor retry
            reason = f"{type(error).__name__}: {error}"
            self.diagnostics["refused"] = reason  # first: whatever raises below, no retry
            self._release()  # then the drives, before the log (a logger can raise too)
            self._refuse(reason)

    def _release(self) -> None:
        """After an error: the arm back on its position drives at its current pose, if they were switched.
        The switch comes first: the read after it fails when a dead view caused the error."""
        if not self._switched:
            return
        try:
            self._arm.switch_dof_control_mode("position", dof_indices=self._arm_dofs)
            if self.mode == "velocity":  # the last velocity targets would stay on the drives
                self._arm.set_dof_velocity_targets(np.zeros((1, len(self._arm_dofs))), dof_indices=self._arm_dofs)
            q = self._arm.get_dof_positions().numpy()[0][self._arm_dofs]
            self._arm.set_dof_position_targets(np.asarray(q)[None], dof_indices=self._arm_dofs)
        except Exception as error:
            self._log("error", f"could not put the arm back on its position drives: {type(error).__name__}: {error}")

    def _control(self, dt) -> None:
        self._t += dt
        self._k += 1
        # the first substep after attach steps the controller: there are no efforts to repeat yet
        if (self._k - 1) % self.every:  # velocity targets persist between controller steps; efforts do not
            if self.mode == "torque":
                self._write(self._u)
            return
        if self._obstacle_dt and self._t >= self._refresh_at:
            self.refresh_obstacles()
            self._refresh_at += self._obstacle_dt
        q, qd = self._read()
        target, stale = self.holder.get(self._t)
        if target is not None and target is self._home:
            stale = False  # Ruling 2: Reset's home target never goes stale
            if self._homing is None or self._homing[0] is not target:
                self._homing = (target, self._t, plan(self.model, target, q, speed=HOME_SPEED))
            _, start, path = self._homing
            target = path[min(int((self._t - start) / TARGET_DT + 1e-6), len(path) - 1)]
        if stale != self.diagnostics["stale"]:
            self._log("warning" if stale else "info", "no target for 0.25 s: holding the pose" if stale else "targets resumed")
        self.diagnostics["stale"] = stale
        if not stale:
            self._hold = None
        elif self._hold is None and len(self.model.arm_joints) < 6:  # no pose to hold: guide_motion refuses POSE
            self._hold = Target(mode=JOINTS, joints=np.asarray(q, float).copy())
        elif self._hold is None:
            position, rotation = self.model.ee_pose(q)
            self._hold = Target(position=position, rotation=rotation)
        # stale: the controller holds the latched pose in both modes. A zero velocity target cannot:
        # on velocity drives (stiffness 0) it is only a damper, and the arm sags (FIX B4)
        tracked = self._hold or target
        # what the recorder writes as this robot's action: the planned posture (the arm's position drives
        # are off, so their targets say nothing), the measured q when the target has none; and the
        # unperturbed path point (DART's label)
        self.joint_target = np.asarray(tracked.joints if len(tracked.joints) == len(q) else q, float).copy()
        if tracked.mode == POSE:  # the noise moves the position only
            clean = tracked.clean if np.all(np.isfinite(tracked.clean)) else tracked.position
            self.clean_target, self.clean_rotation = np.asarray(clean, float), np.asarray(tracked.rotation, float)
        else:  # joints (or a twist, whose joint target is q): where they put the tool
            position, rotation = self.model.ee_pose(self.joint_target)
            self.clean_target, self.clean_rotation = np.asarray(position, float), np.asarray(rotation, float)
        u = self._controller.step(tracked, q, qd, dt=dt * self.every)
        if self.mode == "velocity":  # the drive pushes D (v_target - v): gravity needs v_target += tau_g / D (FIX B4-2)
            limit = self._controller.limit  # step's NaN guard and URDF clip, kept for the sum
            u = np.clip(np.nan_to_num(u + np.asarray(self._controller.gravity(q)) / self._damping), -limit, limit)
        n = self._controller.events["infeasible"]
        if n > self.diagnostics["infeasible"] and n & (n - 1) == 0:  # 1, 2, 4, 8, ...: no flood at 120 Hz
            self._log("warning", f"QP infeasible or non-finite output ({n} since attach): damping + gravity")
        self.diagnostics["infeasible"] = n
        self._u = u
        self._write(u)
        width = (self._hold or target).gripper_width
        if self._fingers and np.isfinite(width) and width != self._width:  # an ECM has no gripper
            self._width = width  # joint_i = scale_i * width (a Franka finger: half the opening); clamped to its range
            fingers = np.clip(self._finger_scale * width, *self._finger_range)
            self._arm.set_dof_position_targets(fingers[None], dof_indices=self._fingers)

    def _attach(self, dt) -> bool:
        """First substep after play: mass properties from PhysX, the dynamics check, control modes."""
        arm = self._arm
        dofs = list(arm.dof_names)
        self._arm_dofs = [dofs.index(j) for j in self.model.arm_joints]
        self._fingers = [dofs.index(j) for j in getattr(self.model, "gripper_joints", [self.model.gripper_joint])]
        self._finger_scale = np.asarray(getattr(self.model, "gripper_scale", [0.5] * len(self._fingers)), float)
        lower, upper = arm.get_dof_limits()
        self._finger_range = (lower.numpy()[0][self._fingers].astype(float), upper.numpy()[0][self._fingers].astype(float))
        self.every = max(1, round(1.0 / (dt * self.rate)))
        view = getattr(arm, "_physics_articulation_view", None)  # private: 0.2 ms cheaper per call
        self._view = view if view is not None and hasattr(view, "set_dof_actuation_forces") else None
        names = list(arm.link_names)
        extra = [n for n in names if n not in self.model.usd_to_urdf]
        if extra and self._view is None:  # their parents and poses come from the tensor view only
            return self._refuse(f"PhysX links {extra} are not in the description, and the API I/O fallback cannot fold them")
        masses = arm.get_link_masses().numpy()[0]
        coms = arm.get_link_coms()[0].numpy()[0]
        inertias = arm.get_link_inertias().numpy()[0].reshape(-1, 3, 3)
        properties = [dict(zip(names, values)) for values in (masses, coms, inertias)]
        if self.model.set_mass_properties(*properties, extra_links=self._extra_links(names)):
            self._controller = Controller(self.model, *self._settings)
            folded = {n: round(float(m), 4) for n, m in properties[0].items() if n not in self.model.usd_to_urdf}
            self._log("warning", f"PhysX mass properties differ from the description{f' (extra links, kg: {folded})' if folded else ''}: "
                                 f"recompiled in {self._controller.warm_up():.1f} s")
        self.refresh_obstacles()  # a stop put them back where they were authored; a rebuilt controller has none placed
        q, _ = self._read_api()
        M = arm.get_mass_matrices().numpy()[0][np.ix_(self._arm_dofs, self._arm_dofs)]
        g = arm.get_dof_gravity_compensation_forces().numpy()[0][self._arm_dofs]
        man = self.model.manipulator
        error_M = np.linalg.norm(np.asarray(man.mass_matrix(q)) - M) / np.linalg.norm(M)
        error_g = np.linalg.norm(np.asarray(man.gravity_vector(q)) - g) / np.linalg.norm(g)
        if max(error_M, error_g) > DYNAMICS_TOL:
            return self._refuse(f"dynamics check failed: M {error_M:.1e}, g {error_g:.1e} relative > {DYNAMICS_TOL}; PhysX links {names}")
        if np.min(self._controller.barrier_values(q)) <= 0.0:
            # A stop reverts the joints to the asset's authored state (the FR3's zeros break its j4 and j6
            # limits). Started outside its barriers the controller deadlocks against PhysX's joint limits,
            # so the arm goes where position drives would take it: q_rest (GUIDE's default_joint_states).
            rest = np.asarray(self._controller.q_rest, float)  # inside the barriers: checked at registration
            arm.set_dof_positions(rest[None], dof_indices=self._arm_dofs)
            arm.set_dof_velocities(np.zeros((1, len(rest))), dof_indices=self._arm_dofs)
            self._log("warning", f"q {np.round(q, 4).tolist()} is outside the controller's barriers ({self._breach(q)}): set to q_rest")
        if self.mode == "velocity":  # read before the switch: velocity mode keeps the drives' damping
            # tau_g / D needs force drives: an acceleration drive scales its force by the joint inertia
            types = [arm.get_dof_drive_types()[0][i] for i in self._arm_dofs]
            self._damping = arm.get_dof_gains()[1].numpy()[0][self._arm_dofs].astype(np.float64)
            bad = [j for j, t, d in zip(self.model.arm_joints, types, self._damping) if t != "force" or not (np.isfinite(d) and d > 0)]
            if bad:
                return self._refuse(f"velocity drives must be force drives with damping, not on {bad}: types {types}, damping {self._damping.tolist()}")
        arm.switch_dof_control_mode("effort" if self.mode == "torque" else "velocity", dof_indices=self._arm_dofs)
        self._switched = True
        if self._view is not None:
            sample = self._view.get_dof_positions()  # its device: "cpu", or the GPU with GPU physics
            # one array per robot, filled in place: the per-write allocation was 0.10 of the 0.16 ms write
            self._buffer = np.zeros(sample.shape, np.float32)
            self._host = wp.array(self._buffer, dtype=wp.float32, device="cpu", copy=False)  # shares _buffer
            on_cpu = str(sample.device) == "cpu"
            self._data = self._host if on_cpu else wp.zeros(sample.shape, dtype=wp.float32, device=sample.device)
            self._index = wp.array([0], dtype=wp.int32, device=sample.device)
        self._t, self._k, self._hold, self._width, self._homing = 0.0, 0, None, None, None  # the clock restarts
        self._refresh_at = self._obstacle_dt
        self._controller.events["infeasible"] = self.diagnostics["infeasible"] = 0  # counted per attach
        self._attached = True
        damping = f", drive damping {np.round(self._damping, 3).tolist()}" if self.mode == "velocity" else ""
        self._log("info", f"attached: {self.mode}, controller every {self.every} substep(s), {'tensor view' if self._view else 'API'} I/O{damping}")
        return True

    def _extra_links(self, names):
        """PhysX links the description lacks (a camera mount, say) as {name: (parent, T_parent_urdf_child)}.

        Needs the tensor view: _attach refuses the robot when such links come with the API fallback.
        """
        extra = [n for n in names if n not in self.model.usd_to_urdf]
        if not extra:
            return None
        parents = dict(zip(self._view.shared_metatype.link_names, self._view.shared_metatype.link_parents))
        poses = self._view.get_link_transforms().numpy().reshape(-1, len(names), 7)[0]
        T = {}
        for name, (x, y, z, qx, qy, qz, qw) in zip(names, poses):
            T[name] = np.eye(4)
            T[name][:3, :3] = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
            T[name][:3, 3] = [x, y, z]
        to_urdf = lambda name: self.model.usd_to_urdf.get(name, np.eye(4))  # noqa: E731
        return {n: (parents[n], to_urdf(parents[n]) @ np.linalg.inv(T[parents[n]]) @ T[n]) for n in extra}

    def _read(self):
        if self._view is None:
            return self._read_api()
        q = self._view.get_dof_positions().numpy()[0, self._arm_dofs]
        qd = self._view.get_dof_velocities().numpy()[0, self._arm_dofs]
        return q.astype(np.float64), qd.astype(np.float64)

    def _read_api(self):
        q = self._arm.get_dof_positions().numpy()[0][self._arm_dofs]
        qd = self._arm.get_dof_velocities().numpy()[0][self._arm_dofs]
        return q.astype(np.float64), qd.astype(np.float64)

    def _write(self, u) -> None:
        if self._view is None:
            setter = self._arm.set_dof_efforts if self.mode == "torque" else self._arm.set_dof_velocity_targets
            setter(np.asarray(u)[None], dof_indices=self._arm_dofs)
            return
        self._buffer[0, self._arm_dofs] = u
        if self._data is not self._host:  # GPU physics: one host-to-device copy into the same array
            wp.copy(self._data, self._host)
        setter = self._view.set_dof_actuation_forces if self.mode == "torque" else self._view.set_dof_velocity_targets
        setter(self._data, self._index)
