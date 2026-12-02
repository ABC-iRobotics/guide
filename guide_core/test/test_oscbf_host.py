"""OscbfHost's per-substep logic against a fake articulation, with Isaac stubbed out."""

import importlib
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from guide_motion import description
from guide_motion.model import Model
from guide_motion.targets import JOINTS, POSE, Target

ROBOT = "fr3"
STUBS = ("isaacsim", "isaacsim.core", "isaacsim.core.experimental", "isaacsim.core.experimental.prims",
         "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.stage", "isaacsim.core.simulation_manager")
DT = 1.0 / 120.0


class Arr:
    """What the experimental Articulation's getters return: .numpy() of shape (1, ...)."""

    def __init__(self, a):
        self.a = np.asarray(a, np.float32)[None]
        self.shape, self.device = self.a.shape, "cpu"

    def numpy(self):
        return self.a


def usd_frame_mass_properties(model):
    """The description's URDF inertials as PhysX reports them: in USD body frames."""
    import xml.etree.ElementTree as ET

    raw = {}
    for link in ET.fromstring(model.urdf_text).iter("link"):
        inertial = link.find("inertial")
        if inertial is None or link.get("name") not in model.usd_to_urdf:
            continue
        i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
        raw[link.get("name")] = (float(inertial.find("mass").get("value")), np.array(inertial.find("origin").get("xyz").split(), float),
                                 np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]]))
    moved = description.to_urdf_frames({n: v[0] for n, v in raw.items()}, {n: v[1] for n, v in raw.items()},
                                       {n: v[2] for n, v in raw.items()}, {n: np.linalg.inv(model.usd_to_urdf[n]) for n in raw})
    return moved


class FakeArm:
    def __init__(self, model, q, scale_M=1.0):
        self.model = model
        self.dof_names = model.arm_joints + [model.gripper_joint, model.gripper_joint.replace("1", "2")]
        self.props = usd_frame_mass_properties(model)
        self.link_names = list(self.props)
        self.q = np.r_[q, 0.0, 0.0]
        self.scale_M = scale_M
        self.damping = np.full(9, 100.0)  # the drives' damping (velocity mode keeps it, stiffness 0)
        self.drive_types = ["force"] * 9
        self.efforts, self.velocity_targets, self.finger_targets, self.modes = [], [], [], []
        self.teleports = []

    def get_link_masses(self):
        return Arr([self.props[n][0] for n in self.link_names])

    def get_link_coms(self):
        return Arr([self.props[n][1] for n in self.link_names]), None

    def get_link_inertias(self):
        return Arr([self.props[n][2].reshape(9) for n in self.link_names])

    def get_mass_matrices(self):
        M = np.zeros((9, 9))
        M[:7, :7] = self.scale_M * np.asarray(self.model.manipulator.mass_matrix(self.q[:7]))
        return Arr(M)

    def get_dof_gravity_compensation_forces(self):
        return Arr(np.r_[np.asarray(self.model.manipulator.gravity_vector(self.q[:7])), 0, 0])

    def get_dof_positions(self):
        return Arr(self.q)

    def get_dof_limits(self):
        lower, upper = np.r_[self.model.lower, 0.0, 0.0], np.r_[self.model.upper, 0.04, 0.04]
        return Arr(lower), Arr(upper)

    def get_dof_velocities(self):
        return Arr(np.zeros(9))

    def set_dof_positions(self, x, dof_indices):
        self.q[list(dof_indices)] = np.asarray(x)[0]
        self.teleports.append(np.array(x[0]))

    def set_dof_velocities(self, x, dof_indices):
        pass

    def get_dof_drive_types(self):
        return [list(self.drive_types)]

    def get_dof_gains(self):
        return Arr(np.zeros(9)), Arr(self.damping)

    def switch_dof_control_mode(self, mode, dof_indices):
        self.modes.append((mode, list(dof_indices)))

    def set_dof_efforts(self, u, dof_indices):
        self.efforts.append(np.array(u[0]))

    def set_dof_velocity_targets(self, u, dof_indices):
        self.velocity_targets.append(np.array(u[0]))

    def set_dof_position_targets(self, x, dof_indices):
        self.finger_targets.append((float(x[0][0]), list(dof_indices)))


class FakeController:
    made = 0

    def __init__(self, model, mode, *args):
        self.model, self.mode, self.events, self.targets = model, mode, {"infeasible": 0}, []
        self.q_rest = np.asarray(args[2] if len(args) > 2 and args[2] is not None else model.home, float)
        self.obstacle_boxes, self.obstacles = (args[3] if len(args) > 3 else 0), []
        self.gravity = lambda q: model.manipulator.gravity_vector(q)  # Controller's compiled gravity
        self.limit = model.max_velocity if mode == "velocity" else model.max_effort
        FakeController.made += 1

    def warm_up(self):
        return 0.0

    def barrier_values(self, q):  # the joint-limit barriers
        return np.r_[q - self.model.lower, self.model.upper - q]

    def step(self, target, q, qd, dt=0.0):
        self.targets.append(target)
        return np.full(7, 0.5)

    def set_obstacles(self, poses, half_extents, margins):
        self.obstacles.append((np.array(poses), np.array(half_extents), np.array(margins)))


@pytest.fixture
def host_module(monkeypatch):
    before = dict(sys.modules)
    for name in STUBS:
        sys.modules[name] = MagicMock()
    sys.modules.pop("guide_core.control.oscbf_host", None)
    module = importlib.import_module("guide_core.control.oscbf_host")
    monkeypatch.setattr(module, "Controller", FakeController)
    monkeypatch.setattr(module, "enable_compilation_cache", lambda: None)
    yield module
    for name in set(sys.modules) - set(before):
        if name.startswith(("isaacsim", "guide_core.control")):
            del sys.modules[name]
    sys.modules.update(before)


def robot_stage(drop=()):
    """The scene's robot as block_bin.usd payloads the bare FR3: its link prims under /Scene_0/fr3."""
    from pxr import Usd

    stage = Usd.Stage.CreateInMemory()
    for name in Model.load(ROBOT).usd_to_urdf:
        if name not in drop:
            stage.DefinePrim(f"/Scene_0/fr3/{name}", "Xform")
    return stage


def make_host(module, monkeypatch, mode="torque", rate=None, stage=None, q_rest=None, logger=None, obstacles=(), hz=0.0, **arm):
    model = Model.load(ROBOT)
    fake = FakeArm(Model.load(ROBOT), model.home, **arm)
    stage = robot_stage() if stage is None else stage
    monkeypatch.setattr(module, "Articulation", lambda path: fake)
    monkeypatch.setattr(module, "get_current_stage", lambda: stage)
    host = module.OscbfHost("/Scene_0/fr3", robot=ROBOT, mode=mode, rate=rate, q_rest=q_rest, logger=logger,
                            obstacles=obstacles, obstacle_update_hz=hz)
    return host, fake


def run(host, n):
    for _ in range(n):
        host._on_step(DT, None)


def test_no_target_holds_the_pose_with_the_arm_in_effort_mode(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    run(host, 3)
    assert arm.modes == [("effort", list(range(7)))] and host.every == 2  # Ruling 12: torque at 60 Hz by default
    assert host.diagnostics["stale"] and len(arm.efforts) == 3
    held = host._controller.targets
    assert held[0].mode == POSE and all(t is held[0] for t in held)
    np.testing.assert_allclose(held[0].position, host.model.ee_pose(host.model.home)[0], atol=1e-6)


def test_a_fresh_target_is_used_until_it_goes_stale(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch, rate=120.0)  # counts controller steps per substep
    target = Target(position=np.array([0.4, 0.0, 0.4]))
    host.holder.put(target)
    run(host, 30)  # 0.25 s
    assert host._controller.targets[-1] is target and not host.diagnostics["stale"]
    run(host, 2)
    assert host.diagnostics["stale"] and host._controller.targets[-1] is not target


def test_velocity_mode_runs_once_per_frame(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch, mode="velocity")  # no rate: velocity defaults to 60 Hz
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4])))
    run(host, 20)
    assert arm.modes == [("velocity", list(range(7)))] and host.every == 2
    assert len(host._controller.targets) == 10 and len(arm.velocity_targets) == 10


def test_gripper_width_is_one_finger_target_written_once(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4]), gripper_width=0.08))
    run(host, 5)
    assert arm.finger_targets == [(pytest.approx(0.04), [7])]


def test_a_dynamics_mismatch_refuses_the_robot(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch, scale_M=1.05)
    run(host, 5)
    assert "dynamics check failed" in host.diagnostics["refused"]
    assert arm.modes == [] and arm.efforts == []


def test_a_stop_attaches_again_on_the_next_play_without_recompiling(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    run(host, 2)
    made = FakeController.made
    host._on_stop(None)
    run(host, 2)
    assert len(arm.modes) == 2 and FakeController.made == made  # same masses: same compiled step


def test_a_target_sent_before_the_first_substep_is_used(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    target = Target(position=np.array([0.4, 0.0, 0.4]))
    host.holder.put(target)
    run(host, 1)
    assert host._controller.targets == [target]


def test_a_gripper_width_outside_the_hand_is_clamped(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4]), gripper_width=0.2))
    run(host, 2)
    assert arm.finger_targets == [(pytest.approx(0.04), [7])]


def test_tensor_view_io_uses_the_views_device(host_module, monkeypatch):
    writes = []
    fake_wp = SimpleNamespace(int32="int32", float32="float32",
                              array=lambda data, dtype, device, copy=True: ("index" if dtype == "int32" else "host", device),
                              zeros=lambda shape, dtype, device: ("data", device),
                              copy=lambda dest, src: writes.append(("copy", dest, src)))
    monkeypatch.setattr(host_module, "wp", fake_wp)
    host, arm = make_host(host_module, monkeypatch)
    on_gpu = SimpleNamespace(shape=(1, 9), device="cuda:0", numpy=lambda: arm.get_dof_positions().numpy())
    arm._physics_articulation_view = SimpleNamespace(
        get_dof_positions=lambda: on_gpu,
        get_dof_velocities=arm.get_dof_velocities,
        set_dof_actuation_forces=lambda data, index: writes.append(("forces", data, index)),
    )
    run(host, 3)
    assert writes[0] == ("copy", ("data", "cuda:0"), ("host", "cpu"))  # host buffer -> the view's device
    assert writes[1] == ("forces", ("data", "cuda:0"), ("index", "cuda:0"))
    assert arm.efforts == []  # the API setter was not used


def test_an_extra_physx_link_folds_into_its_parent(host_module):
    host = host_module.OscbfHost.__new__(host_module.OscbfHost)
    host.model = Model.load(ROBOT)
    names = ["fr3_hand", "camera"]
    T_camera = np.eye(4)
    T_camera[:3, 3] = [0.0, 0.0, 0.05]
    host._view = SimpleNamespace(
        shared_metatype=SimpleNamespace(link_names=names, link_parents=["fr3_link7", "fr3_hand"]),
        get_link_transforms=lambda: Arr([[0, 0, 0, 0, 0, 0, 1], [0, 0, 0.05, 0, 0, 0, 1]]),
    )
    (parent, T), = host._extra_links(names).values()
    assert parent == "fr3_hand"
    np.testing.assert_allclose(T, host.model.usd_to_urdf["fr3_hand"] @ T_camera, atol=1e-7)


def test_an_extra_physx_link_without_the_tensor_view_refuses_the_robot(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    arm.link_names = arm.link_names + ["camera"]  # FakeArm has no _physics_articulation_view: API I/O
    run(host, 3)
    assert "camera" in host.diagnostics["refused"] and arm.modes == [] and arm.efforts == []


def test_the_committed_mass_overrides_reach_the_scenes_robot_before_play(host_module, monkeypatch):
    """Controller ruling 2026-10-20: at registration the host copies robots/fr3/fr3.usda's mass, COM and
    inertia onto the scene's FR3 (Ruling 10: hand and fingers from franka_description, link8 and
    hand_tcp 1 g; link0..7 keep the asset's). A scene without those links refuses the robot."""
    from pxr import Sdf, UsdPhysics

    stage = robot_stage()
    host, arm = make_host(host_module, monkeypatch, stage=stage)
    layer = Sdf.Layer.FindOrOpen(str(description.ROBOTS_DIR / ROBOT / f"{ROBOT}.usda"))
    overs = layer.GetPrimAtPath(f"/{layer.defaultPrim}").nameChildren
    assert {o.name for o in overs} == {"fr3_hand", "fr3_leftfinger", "fr3_rightfinger", "fr3_link8", "fr3_hand_tcp"}
    for over in overs:
        prim = stage.GetPrimAtPath(f"/Scene_0/fr3/{over.name}")
        assert prim.HasAPI(UsdPhysics.MassAPI)
        assert {a.name: prim.GetAttribute(a.name).Get() for a in over.attributes} == {a.name: a.default for a in over.attributes}
    assert UsdPhysics.MassAPI(stage.GetPrimAtPath("/Scene_0/fr3/fr3_link8")).GetMassAttr().Get() == pytest.approx(0.001)
    assert not stage.GetPrimAtPath("/Scene_0/fr3/fr3_link7").HasAPI(UsdPhysics.MassAPI)
    assert host.diagnostics["refused"] is None

    host, arm = make_host(host_module, monkeypatch, stage=robot_stage(drop={"fr3_link8"}))
    run(host, 2)
    assert "fr3_link8" in host.diagnostics["refused"] and arm.modes == [] and arm.efforts == []


def test_home_holds_the_home_configuration_until_the_next_fresh_target(host_module, monkeypatch):
    """Ruling 2: GUIDE's Reset. Drive targets do not move an effort-driven arm, so the host holds a
    JOINTS target at home, never stale, until the solver's next target replaces it."""
    from guide_motion.targets import JOINTS

    host, arm = make_host(host_module, monkeypatch, rate=120.0)  # counts controller steps per substep
    host.home()
    run(host, 60)  # 0.5 s: twice the staleness timeout
    home = host._controller.targets[-1]
    assert home.mode == JOINTS and np.array_equal(home.joints, host.model.home)
    assert not host.diagnostics["stale"] and all(t is home for t in host._controller.targets)
    target = Target(position=np.array([0.4, 0.0, 0.4]))
    host.holder.put(target)
    run(host, 1)
    assert host._controller.targets[-1] is target
    run(host, 31)
    assert host.diagnostics["stale"] and host._controller.targets[-1].mode == POSE  # the ordinary stale hold


def test_home_records_the_sim_time_of_the_reset_and_a_stop_forgets_it(host_module, monkeypatch):
    """FIX C2-2: guide_ros drops targets stamped at or before the Reset; /clock restarts at 0 on play."""
    host, _ = make_host(host_module, monkeypatch)
    assert host.reset_time is None
    monkeypatch.setattr(host_module.SimulationManager, "get_simulation_time", lambda: 12.5)
    host.home()
    assert host.reset_time == 12.5
    host._on_stop(None)
    assert host.reset_time is None


def test_the_first_substep_after_attach_runs_the_controller(host_module, monkeypatch):
    """TESTER B2-1: below the physics rate, the attach substep rewrote the last efforts, which did
    not exist yet: Isaac got None. Every play now starts with a controller step."""
    host, arm = make_host(host_module, monkeypatch, rate=60.0)
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4])))
    run(host, 3)
    assert host.every == 2 and len(host._controller.targets) == 2
    assert len(arm.efforts) == 3 and all(np.isfinite(np.asarray(u, float)).all() for u in arm.efforts)
    host._on_stop(None)
    run(host, 1)  # after a stop too: the first write is a fresh controller output, not the last play's efforts
    assert len(host._controller.targets) == 3 and len(arm.efforts) == 4


def test_a_stop_does_not_revive_the_last_target_on_the_next_play(host_module, monkeypatch):
    """TESTER B2-2: the host's physics clock restarts on play. A target put before the stop must stay
    old once the new clock passes the time it was put at."""
    host, arm = make_host(host_module, monkeypatch)
    run(host, 40)
    old = Target(position=np.array([0.4, 0.0, 0.4]))
    host.holder.put(old)
    run(host, 20)
    host._on_stop(None)
    run(host, 80)  # the new clock passes 0.34 s, where the old target was put
    assert all(t is not old for t in host._controller.targets[60:]) and host.diagnostics["stale"]


def test_the_home_hold_survives_a_stop(host_module, monkeypatch):
    """Ruling 2 pin (controller, B3b): a stop forgets old targets, but Reset's home hold is exempt
    from staleness and stays held on the next play, until a fresh target replaces it."""
    host, arm = make_host(host_module, monkeypatch)
    host.home()
    run(host, 5)
    home = host._controller.targets[-1]
    host._on_stop(None)
    run(host, 60)  # re-planned from the arm's q at the new play: equal targets, new objects
    assert all(t.mode == home.mode and np.array_equal(t.joints, home.joints) for t in host._controller.targets)
    assert not host.diagnostics["stale"]


def test_an_error_in_the_physics_step_refuses_the_robot_and_restores_its_position_drives(host_module, monkeypatch):
    """REVIEWER C B2-I2: an exception in the callback left an effort-driven arm limp (stiffness and
    damping 0, no effort) and was retried every substep. Now it refuses the robot, named, and puts
    the arm back on its position drives at its current pose."""
    host, arm = make_host(host_module, monkeypatch)
    run(host, 2)

    def broken(*args, **kwargs):
        raise RuntimeError("XLA runtime error")

    host._controller.step = broken
    run(host, 3)
    assert host.diagnostics["refused"] == "RuntimeError: XLA runtime error"
    assert arm.modes[-1] == ("position", list(range(7))) and arm.finger_targets[-1][1] == list(range(7))
    assert len(arm.efforts) == 2


def test_an_error_before_the_drives_switch_refuses_the_robot_once(host_module, monkeypatch):
    """REVIEWER C B2-I2: an error at attach (Isaac left the physics view None, say) was retried every
    substep and never became a refusal. Now it refuses once; nothing was switched, nothing is reverted."""
    host, arm = make_host(host_module, monkeypatch)
    attempts = []
    arm.get_link_masses = lambda: attempts.append(1) or (_ for _ in ()).throw(AssertionError("no physics view"))
    run(host, 3)
    assert host.diagnostics["refused"] == "AssertionError: no physics view" and attempts == [1]
    assert arm.modes == [] and arm.finger_targets == [] and arm.efforts == []


def test_a_missing_override_layer_refuses_the_robot_unless_it_has_no_override(host_module, monkeypatch, tmp_path):
    """Controller (B2 minor): a robot whose ROBOTS entry has a mass_override needs its <robot>.usda;
    without the file the robot is refused, with the path named. Without a mass_override: nothing to copy."""
    import shutil

    shutil.copytree(description.ROBOTS_DIR / ROBOT, tmp_path / ROBOT, ignore=shutil.ignore_patterns("*.usda"))
    monkeypatch.setattr(description, "ROBOTS_DIR", tmp_path)
    host, arm = make_host(host_module, monkeypatch)
    run(host, 2)
    assert str(tmp_path / ROBOT / f"{ROBOT}.usda") in host.diagnostics["refused"] and arm.modes == []

    monkeypatch.setitem(description.ROBOTS, ROBOT, {k: v for k, v in description.ROBOTS[ROBOT].items() if k != "mass_override"})
    host, arm = make_host(host_module, monkeypatch)
    run(host, 2)
    assert host.diagnostics["refused"] is None and arm.modes == [("effort", list(range(7)))]


def test_velocity_mode_holds_the_latched_pose_when_stale(host_module, monkeypatch):
    """FIX B4 (controller ruling): on PhysX velocity drives (stiffness 0) a zero velocity target is only
    a damper, and the FR3 sagged 9.5 mm in 5 s. Stale, velocity mode steps the controller on the latched
    pose, as torque mode does."""
    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    run(host, 6)
    held = host._controller.targets
    assert host.diagnostics["stale"] and len(held) == 3 and held[0].mode == POSE and all(t is held[0] for t in held)
    np.testing.assert_allclose(held[0].position, host.model.ee_pose(host.model.home)[0], atol=1e-6)
    assert len(arm.velocity_targets) == 3


def test_home_streams_planned_joint_targets_on_the_physics_clock(host_module, monkeypatch):
    """Controller (B3b follow-up): a step target at home ran the FR3's joint 1 to 1.04x its URDF
    velocity limit (velocity mode, 1 rad off home on joints 1, 2, 4). home() now streams Plan A's
    plan(model, JOINTS home, q, speed=1.0), one target per 50 ms of the host's physics clock."""
    from guide_motion.planner import plan
    from guide_motion.targets import JOINTS

    model = Model.load(ROBOT)
    far = model.home + np.array([1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    expected = plan(model, Target(mode=JOINTS, joints=model.home), far, speed=1.0)
    host, arm = make_host(host_module, monkeypatch, rate=120.0)  # counts controller steps per substep
    arm.q[:7] = far
    host.home()
    run(host, 6 * len(expected) + 30)  # the plan, then 0.25 s more at the goal
    steps = host._controller.targets
    assert len(expected) > 10 and not host.diagnostics["stale"]
    for i, step in enumerate(steps):
        np.testing.assert_allclose(step.joints, expected[min(i // 6, len(expected) - 1)].joints, atol=1e-6, err_msg=f"substep {i}")  # q is float32
    np.testing.assert_array_equal(steps[-1].joints, model.home)


def test_velocity_mode_adds_gravity_over_the_drive_damping(host_module, monkeypatch):
    """FIX B4-2 (controller ruling): a velocity drive pushes D (v_target - v), so with stiffness 0 it
    holds gravity only with a standing pose error (Panda 0.113 mm). The host adds tau_g(q) / D to every
    velocity target, D read from the drives at attach; a joint without damping refuses the robot."""
    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    arm.damping[:7] = np.linspace(50.0, 200.0, 7)
    run(host, 2)
    q = arm.q[:7].astype(np.float32).astype(float)  # what the host reads
    g = np.asarray(host.model.manipulator.gravity_vector(q))
    np.testing.assert_allclose(arm.velocity_targets[-1], 0.5 + g / arm.damping[:7], rtol=1e-6)

    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    arm.damping[3] = 0.0
    run(host, 2)
    assert "fr3_joint4" in host.diagnostics["refused"] and arm.modes == [] and arm.velocity_targets == []


def test_the_velocity_feedforward_keeps_the_nan_guard_and_the_limit(host_module, monkeypatch):
    """REVIEWER C B4-I3: tau_g / D was added after Controller.step's finite guard and clip. A NaN q
    wrote NaN velocity targets, and a saturated command plus the feedforward crossed the URDF limit."""
    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    run(host, 2)
    arm.q[1] = np.nan
    run(host, 2)
    assert np.all(np.isfinite(arm.velocity_targets[-1]))
    arm.q[1] = host.model.home[1]
    host._controller.step = lambda *args: host._controller.limit.copy()  # saturated
    run(host, 2)
    assert np.all(np.abs(arm.velocity_targets[-1]) <= host._controller.limit)


def test_velocity_drives_that_are_not_force_drives_refuse_the_robot(host_module, monkeypatch):
    """REVIEWER C B4-M2: an acceleration drive scales its force by the joint inertia, so tau_g / D would
    be silently wrong. Velocity mode refuses such a robot, the joint named, before switching its drives."""
    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    arm.drive_types[1] = "acceleration"
    run(host, 2)
    assert "fr3_joint2" in host.diagnostics["refused"] and arm.modes == [] and arm.velocity_targets == []


def test_an_arm_restarted_outside_its_safe_set_is_put_at_q_rest(host_module, monkeypatch):
    """Smoke test, second RegisterScene: GUIDE's stop/play reverts the joints to the asset's authored
    zeros, outside the FR3's j4 and j6 limits. Started outside its barrier set the controller
    deadlocked against PhysX's joint limit: a limp-looking arm that no target moved. At attach the
    host now puts such an arm at q_rest (GUIDE's default_joint_states), as position drives would."""
    host, arm = make_host(host_module, monkeypatch)
    arm.q[:7] = 0.0  # j4 0 > -0.1518, j6 0 < 0.5445
    run(host, 2)
    assert host.diagnostics["refused"] is None and arm.modes == [("effort", list(range(7)))]
    np.testing.assert_allclose(arm.q[:7], host._controller.q_rest)
    held = host._controller.targets[-1]
    np.testing.assert_allclose(held.position, host.model.ee_pose(host._controller.q_rest)[0], atol=1e-6)


def test_an_unsafe_q_rest_refuses_the_robot_at_registration(host_module, monkeypatch):
    """Controller (B5-2): q_rest outside the barriers refuses the robot when it registers, not later,
    when another scene's RegisterScene restarts the sim and the arm would be sent there."""
    host, arm = make_host(host_module, monkeypatch, q_rest=[0.0] * 7)
    assert "fr3_joint4" in host.diagnostics["refused"] and "q_rest" in host.diagnostics["refused"]
    arm.q[:7] = 0.0
    run(host, 2)
    assert arm.modes == [] and arm.efforts == [] and arm.teleports == []


def camera_stage(camera_joint_parent="/Scene_0/fr3/mount"):
    """block_bin's wrist camera on the scene's FR3: two rigid bodies hung off fr3_hand by fixed joints
    excluded from the articulation (the mount, then the RSD455 on the mount)."""
    from pxr import Sdf, UsdPhysics

    stage = robot_stage()
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath("/Scene_0/fr3"))
    for path, mass in (("/Scene_0/fr3/mount", None), ("/Scene_0/fr3/rsd455/RSD455", 0.103)):
        body = stage.DefinePrim(path, "Xform")
        UsdPhysics.RigidBodyAPI.Apply(body)
        if mass:
            UsdPhysics.MassAPI.Apply(body).CreateMassAttr(mass)
    for path, body0, body1 in (("/Scene_0/fr3/fr3_hand/mount_joint", "/Scene_0/fr3/fr3_hand", "/Scene_0/fr3/mount"),
                               (f"{camera_joint_parent}/camera_joint", "/Scene_0/fr3/mount", "/Scene_0/fr3/rsd455/RSD455")):
        joint = UsdPhysics.FixedJoint.Define(stage, path)
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
        joint.CreateExcludeFromArticulationAttr(True)
    return stage


def excluded(stage, path):
    from pxr import UsdPhysics

    return UsdPhysics.Joint(stage.GetPrimAtPath(path)).GetExcludeFromArticulationAttr().Get()


def test_bodies_hung_off_the_robot_join_its_articulation_at_registration(host_module, monkeypatch):
    """Controller (B5-3): block_bin's 0.2 kg wrist camera hangs off fr3_hand outside the articulation, so
    PhysX's M and g (the attach check) never saw its weight: 6.8 mm EE error, an 18.7 mm hold drift. At
    registration the host brings such bodies into the articulation (the mount, then the camera on it);
    the fold at attach then models them."""
    stage = camera_stage()
    host, arm = make_host(host_module, monkeypatch, stage=stage)
    assert not excluded(stage, "/Scene_0/fr3/fr3_hand/mount_joint") and not excluded(stage, "/Scene_0/fr3/mount/camera_joint")
    assert host.diagnostics["refused"] is None
    changed = host_module.include_attached_bodies(camera_stage(), "/Scene_0/fr3", host.model.usd_to_urdf)
    assert [(j.rsplit("/", 1)[1], b.rsplit("/", 1)[1], m) for j, b, m in changed] == [
        ("mount_joint", "mount", None), ("camera_joint", "RSD455", pytest.approx(0.103))]


def test_the_walk_joins_a_chain_in_any_traversal_order(host_module):
    """REVIEWER C (B5-3 minor): the camera's joint is visited before the mount's; a second pass joins it."""
    stage = camera_stage(camera_joint_parent="/Scene_0/fr3/fr3_link0")  # fr3_link0 is traversed before fr3_hand
    changed = host_module.include_attached_bodies(stage, "/Scene_0/fr3", Model.load(ROBOT).usd_to_urdf)
    assert [b.rsplit("/", 1)[1] for _, b, _ in changed] == ["mount", "RSD455"]


NEVER_TOUCHED = ["world", "other articulation", "loop between two links", "body outside the robot", "body without a rigid body",
                 "loop through a body already in the tree", "body fixed to the world", "body fixed to the world by an excluded joint"]


@pytest.mark.parametrize("case", NEVER_TOUCHED)
def test_joints_to_the_world_or_other_articulations_are_never_touched(host_module, case):
    """FIX B5-4 (reviewer C): besides the world, other articulations and loops between links, a body that a
    non-excluded joint already ties into a tree (a loop) or that is fixed to the world (a second anchor:
    LIBERO's Panda pedestal) never joins, and neither does a body without a rigid body."""
    from pxr import Sdf, UsdPhysics

    stage = robot_stage()
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath("/Scene_0/fr3"))

    def fixed(path, body0, body1, exclude):
        joint = UsdPhysics.FixedJoint.Define(stage, path)
        for rel, body in ((joint.CreateBody0Rel(), body0), (joint.CreateBody1Rel(), body1)):
            if body:
                rel.SetTargets([Sdf.Path(body)])
        joint.CreateExcludeFromArticulationAttr(exclude)

    other = {"world": None, "loop between two links": "/Scene_0/fr3/fr3_link7", "other articulation": "/Scene_0/fr3/tool/link",
             "body outside the robot": "/Scene_0/table"}.get(case, "/Scene_0/fr3/extra")
    if case == "other articulation":
        UsdPhysics.ArticulationRootAPI.Apply(stage.DefinePrim("/Scene_0/fr3/tool", "Xform"))
    if other and case != "loop between two links":
        body = stage.DefinePrim(other, "Xform")
        if case != "body without a rigid body":
            UsdPhysics.RigidBodyAPI.Apply(body)
    if case == "loop through a body already in the tree":
        fixed("/Scene_0/fr3/fr3_link7/extra_joint", "/Scene_0/fr3/fr3_link7", other, False)
    if case.startswith("body fixed to the world"):
        fixed("/Scene_0/fr3/extra/world_joint", None, other, case.endswith("excluded joint"))
    fixed("/Scene_0/fr3/fr3_hand/joint", "/Scene_0/fr3/fr3_hand", other, True)
    assert host_module.include_attached_bodies(stage, "/Scene_0/fr3", Model.load(ROBOT).usd_to_urdf) == []
    assert excluded(stage, "/Scene_0/fr3/fr3_hand/joint")


def test_tensor_view_writes_fill_one_preallocated_array(host_module, monkeypatch):
    """RTF round 1: _write allocated a warp array every substep (0.10 of its 0.16 ms in Isaac). One
    array per robot is made at attach and filled in place (CPU physics: it shares the numpy buffer)."""
    real, allocations, sent = host_module.wp, [], []

    def counted(name):
        return lambda *args, **kwargs: allocations.append(name) or getattr(real, name)(*args, **kwargs)

    monkeypatch.setattr(host_module, "wp", SimpleNamespace(int32=real.int32, float32=real.float32, copy=real.copy,
                                                           array=counted("array"), zeros=counted("zeros"),
                                                           from_numpy=counted("from_numpy")))
    host, arm = make_host(host_module, monkeypatch)
    arm._physics_articulation_view = SimpleNamespace(
        get_dof_positions=lambda: SimpleNamespace(shape=(1, 9), device="cpu", numpy=lambda: arm.get_dof_positions().numpy()),
        get_dof_velocities=arm.get_dof_velocities,
        set_dof_actuation_forces=lambda data, index: sent.append((data, data.numpy().copy())),
    )
    run(host, 1)
    at_attach = len(allocations)
    run(host, 10)
    assert len(allocations) == at_attach and all(data is sent[0][0] for data, _ in sent)
    np.testing.assert_allclose(sent[-1][1][0, :7], 0.5)


class Log:
    """A logger that keeps (level, message)."""

    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda message: self.lines.append((level, message))


def test_home_clears_the_cached_gripper_width(host_module, monkeypatch):
    """FINAL-B I1: Reset's reset.yaml closes the fingers behind the host's back; the solver keeps sending
    width 0.08, which equalled the cached width, so the hand stayed closed. home() forgets the width."""
    host, arm = make_host(host_module, monkeypatch)
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4]), gripper_width=0.08))
    run(host, 2)
    host.home()
    run(host, 2)
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4]), gripper_width=0.08))
    run(host, 2)
    assert arm.finger_targets == [(pytest.approx(0.04), [7])] * 2


def test_home_drives_to_q_rest(host_module, monkeypatch):
    """FINAL-B M1: Reset homes to the scene's default_joint_states (q_rest), the pose the attach teleport
    and the nullspace use, not the description's home (they differ in a LIBERO scene)."""
    rest = Model.load(ROBOT).home + np.array([0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    host, arm = make_host(host_module, monkeypatch, q_rest=list(rest))
    host.home()
    run(host, 2)
    np.testing.assert_allclose(host._home.joints, rest)


def test_infeasible_steps_are_logged_at_powers_of_two(host_module, monkeypatch):
    """FINAL-B I3: the infeasible count lived only in diagnostics. It is logged at 1, 2, 4, 8, ... since
    attach, so a stuck QP cannot flood the log at 120 Hz."""
    log = Log()
    host, arm = make_host(host_module, monkeypatch, logger=log, rate=120.0)  # counts controller steps per substep
    run(host, 1)
    step = host._controller.step

    def infeasible(*args, **kwargs):
        host._controller.events["infeasible"] += 1
        return step(*args)

    host._controller.step = infeasible
    run(host, 10)
    counts = [m for level, m in log.lines if level == "warning" and "infeasible" in m]
    assert len(counts) == 4 and all(f"({n} since attach)" in m for n, m in zip((1, 2, 4, 8), counts))


def test_a_refusal_log_line_says_refused(host_module, monkeypatch):
    """FINAL-B I3: Plan C greps the log for "refused"."""
    log = Log()
    host, arm = make_host(host_module, monkeypatch, scale_M=1.05, logger=log)
    run(host, 2)
    assert any(level == "error" and "refused" in m for level, m in log.lines)


def test_the_error_path_restores_the_drives_first(host_module, monkeypatch):
    """FINAL-B M5: the drives go back before anything that can raise (a raising logger, a dead view's read),
    and a velocity arm gets zero velocity targets."""
    def boom(message):
        raise RuntimeError("logger down")

    log = SimpleNamespace(info=lambda m: None, warning=lambda m: None, error=boom)
    host, arm = make_host(host_module, monkeypatch, logger=log)
    run(host, 2)
    host._controller.step = lambda *args: (_ for _ in ()).throw(RuntimeError("XLA"))
    arm.get_dof_positions = lambda: (_ for _ in ()).throw(RuntimeError("view gone"))
    with pytest.raises(RuntimeError):
        run(host, 1)
    assert arm.modes[-1] == ("position", list(range(7))) and host.diagnostics["refused"]

    host, arm = make_host(host_module, monkeypatch, mode="velocity")
    run(host, 2)
    host._controller.step = lambda *args: (_ for _ in ()).throw(RuntimeError("XLA"))
    run(host, 1)
    assert arm.modes[-1] == ("position", list(range(7))) and np.all(arm.velocity_targets[-1] == 0.0)


def test_a_barrier_refusal_names_the_barrier(host_module, monkeypatch):
    """FINAL-B M6: a q_rest inside its joint limits that breaks another barrier (self-collision, say)
    named "joints outside their limits: []"."""
    monkeypatch.setattr(FakeController, "barrier_values", lambda self, q: np.array([0.3, -0.02, 0.5]))
    host, arm = make_host(host_module, monkeypatch)
    assert "barrier #1" in host.diagnostics["refused"] and "[]" not in host.diagnostics["refused"]


def klt(stage, path="/Scene_0/bin_0", at=(0.5, 0.0, 0.1)):
    """block_bin's KLT bin as small_KLT.usd builds it: a rigid body, a scaled Collision Xform holding Cube
    colliders of size 1 (here the floor and one wall), plus a guide-purpose Mesh collider, as S1 hides MJCF's."""
    from pxr import Gf, UsdGeom, UsdPhysics

    body = UsdGeom.Xform.Define(stage, path)
    body.AddTranslateOp().Set(Gf.Vec3d(*at))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdGeom.Xform.Define(stage, f"{path}/Collision").AddScaleOp().Set(Gf.Vec3d(0.992, 0.992, 1.073))
    for name, t, s in (("floor", (0, 0, -0.067), (0.17, 0.26, 0.0023)), ("wall", (0.093, 0, 0.0056), (0.01, 0.298, 0.126))):
        cube = UsdGeom.Cube.Define(stage, f"{path}/Collision/{name}")
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*t))
        cube.AddScaleOp().Set(Gf.Vec3f(*s))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    mesh = UsdGeom.Mesh.Define(stage, f"{path}/Collision/handle")
    mesh.CreatePointsAttr([(-0.01, -0.02, 0.0), (0.01, 0.02, 0.03), (0.01, -0.02, 0.0)])
    mesh.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.1, 0.05))
    mesh.AddRotateZOp().Set(90.0)
    mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdGeom.Xform.Define(stage, f"{path}/Visual")  # no collider: no box
    return stage


def corners(T, half):
    """The 8 corners of a box (T 4x4, half extents), rounded to compare as sets."""
    signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
    return np.round(sorted(map(tuple, (signs * half) @ T[:3, :3].T + T[:3, 3])), 9)


def test_collider_boxes_come_from_cubes_and_the_bounds_of_other_gprims(host_module):
    """Each collider gprim gives one box in the obstacle's frame: a Cube its size times the full local transform
    (the Collision Xform's scale included), a Mesh its local bound; the guide purpose counts. obb: one box."""
    stage = klt(Usd_stage())
    poses, halves = host_module.prim_boxes(stage, "/Scene_0/bin_0", "collision")
    S = np.diag([0.992, 0.992, 1.073])
    floor = np.eye(4)
    floor[:3, 3] = S @ [0, 0, -0.067]
    np.testing.assert_allclose(corners(poses[0], halves[0]), corners(floor, S @ [0.085, 0.13, 0.00115]), atol=1e-7)
    handle = np.eye(4)
    handle[:3, :3], handle[:3, 3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]], S @ [0.0, 0.1, 0.065]  # rotated 90 deg about z
    np.testing.assert_allclose(corners(poses[2], halves[2]), corners(handle, [0.01 * 0.992, 0.02 * 0.992, 0.015 * 1.073]), atol=1e-7)
    assert len(poses) == 3
    (obb,), (half,) = host_module.prim_boxes(stage, "/Scene_0/bin_0", "obb")
    every = np.concatenate([corners(T, h) for T, h in zip(poses, halves)])
    np.testing.assert_allclose(corners(obb, half)[[0, -1]], [every.min(axis=0), every.max(axis=0)], atol=1e-7)


def Usd_stage():
    from pxr import Usd

    return Usd.Stage.CreateInMemory()


def test_obstacle_config_merges_the_scene_and_the_robot_lists(host_module):
    scene = {"obstacles": [{"path": "/bin_0"}], "obstacle_update_hz": 1}
    robot = {"obstacles": [{"path": "/shelf", "shape": "obb", "margin": 0.0, "kinematic": True}], "obstacle_update_hz": 10}
    entries, hz = host_module.obstacle_config(scene, robot)
    assert entries == [{"path": "/bin_0", "shape": "collision", "margin": 0.01, "kinematic": False},
                       {"path": "/shelf", "shape": "obb", "margin": 0.0, "kinematic": True}] and hz == 10.0
    assert host_module.obstacle_config(scene, {}) == ([entries[0]], 1.0)
    assert host_module.obstacle_config({}, {}) == ([], 0.0)
    for bad, why in (({"colour": "red"}, "unknown keys .'colour'."), ({"shape": "mesh"}, "shape 'mesh', not collision"),
                     ({"margin": -0.01}, "margin -0.01, not a distance"), ({"margin": "1 cm"}, "margin '1 cm', not a distance")):
        with pytest.raises(ValueError, match=f"obstacles /bin_0: {why}"):
            host_module.obstacle_config({"obstacles": [{"path": "/bin_0", **bad}]}, {})
    assert host_module.obstacle_config({"obstacles": [{"path": "/bin_0", "margin": "0.02"}]}, {})[0][0]["margin"] == 0.02
    with pytest.raises(ValueError, match="no path"):
        host_module.obstacle_config({}, {"obstacles": [{"shape": "obb"}]})


def test_a_bad_obstacle_fails_the_registration_naming_the_prim(host_module, monkeypatch):
    from pxr import UsdPhysics

    stage = klt(robot_stage())
    with pytest.raises(ValueError, match="/Scene_0/nothing"):
        make_host(host_module, monkeypatch, stage=stage, obstacles=[{**host_module.OBSTACLE, "path": "/Scene_0/nothing"}])
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath("/Scene_0/fr3"))
    with pytest.raises(ValueError, match="kinematic, but /Scene_0/fr3 is an articulation"):
        host_module.prepare_obstacle(stage, "/Scene_0/fr3/fr3_link0", kinematic=True)
    with pytest.raises(ValueError, match="rigid body /Scene_0/bin_0 under it"):
        host_module.prepare_obstacle(stage, "/Scene_0", kinematic=False)
    stage.DefinePrim("/Scene_0/bin_0/empty", "Xform")
    with pytest.raises(ValueError, match="/Scene_0/bin_0/empty: no collider gprims"):
        host_module.prim_boxes(stage, "/Scene_0/bin_0/empty", "collision")
    stage.DefinePrim("/Scene_0/table", "Xform")  # static: nothing to make kinematic
    with pytest.raises(ValueError, match="/Scene_0/table: kinematic, but no rigid body at or above it"):
        host_module.prepare_obstacle(stage, "/Scene_0/table", kinematic=True)


def test_kinematic_reaches_the_rigid_body_that_owns_the_listed_prim(host_module):
    """REVIEW: kinematic on a part of a body (the bin's Collision Xform) made nothing kinematic, silently."""
    from pxr import UsdPhysics

    stage = klt(robot_stage())
    host_module.prepare_obstacle(stage, "/Scene_0/bin_0/Collision", kinematic=True)
    assert UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/Scene_0/bin_0")).GetKinematicEnabledAttr().Get() is True


def test_a_sheared_collider_fails_naming_it(host_module):
    """REVIEW: a collider turned under a non-uniform scale is no box: it fails instead of giving a wrong one."""
    from pxr import Gf, UsdGeom, UsdPhysics

    stage = klt(robot_stage())
    turned = UsdGeom.Cube.Define(stage, "/Scene_0/bin_0/Collision/turned")  # about z under (0.992, 0.992, 1.073): no shear
    turned.AddRotateZOp().Set(30.0)
    UsdPhysics.CollisionAPI.Apply(turned.GetPrim())
    assert len(host_module.prim_boxes(stage, "/Scene_0/bin_0", "collision")[0]) == 4
    sheared = UsdGeom.Xform.Define(stage, "/Scene_0/bin_0/squashed")
    sheared.AddScaleOp().Set(Gf.Vec3d(1.0, 2.0, 1.0))
    cube = UsdGeom.Cube.Define(stage, "/Scene_0/bin_0/squashed/cube")
    cube.AddRotateZOp().Set(30.0)
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    with pytest.raises(ValueError, match="collider /Scene_0/bin_0/squashed/cube: sheared"):
        host_module.prim_boxes(stage, "/Scene_0/bin_0", "collision")
    stage = klt(robot_stage())
    UsdGeom.Xform.Define(stage, "/Scene_0/bin_0/flat").AddScaleOp().Set(Gf.Vec3d(1.0, 0.0, 1.0))
    UsdPhysics.CollisionAPI.Apply(UsdGeom.Cube.Define(stage, "/Scene_0/bin_0/flat/cube").GetPrim())
    with pytest.raises(ValueError, match="flat/cube: zero scale"):  # a NaN rotation would pass the shear check
        host_module.prim_boxes(stage, "/Scene_0/bin_0", "collision")


def test_a_refusal_names_the_obstacle_whose_barrier_q_rest_breaks(host_module, monkeypatch):
    """REVIEW: "lowest barrier #45" said nothing; the obstacle boxes' rows (last) map to their prim."""
    stage = klt(robot_stage())
    monkeypatch.setattr(FakeController, "barrier_values", lambda self, q: np.r_[np.full(42, 0.3), 0.2, -0.01, 0.4])
    host, arm = make_host(host_module, monkeypatch, stage=stage, obstacles=[{**host_module.OBSTACLE, "path": "/Scene_0/bin_0"}])
    assert "lowest barrier #43 (obstacle /Scene_0/bin_0) = -0.01" in host.diagnostics["refused"]


def test_listed_objects_are_barriers_placed_in_the_base_frame_and_refreshed(host_module, monkeypatch):
    """The bin's 3 boxes reach the controller in fr3_link0's frame (here moved and turned) at registration and
    attach, after refresh_obstacles (GUIDE's Randomize and Reset), and every 1/obstacle_update_hz s of play."""
    from pxr import Gf, UsdGeom, UsdPhysics

    stage = klt(robot_stage())
    base = UsdGeom.Xformable(stage.GetPrimAtPath("/Scene_0/fr3/fr3_link0"))
    base.AddTranslateOp().Set(Gf.Vec3d(0.1, 0.0, 0.0))
    base.AddRotateZOp().Set(90.0)
    entry = {**host_module.OBSTACLE, "path": "/Scene_0/bin_0", "margin": 0.02, "kinematic": True}
    host, arm = make_host(host_module, monkeypatch, stage=stage, obstacles=[entry], hz=30.0, rate=120.0)
    c = host._controller
    assert c.obstacle_boxes == 3 and len(c.obstacles) == 1
    assert UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/Scene_0/bin_0")).GetKinematicEnabledAttr().Get() is True
    poses, halves, margins = c.obstacles[0]
    floor = np.r_[0.5 - 0.1, 0.0, 0.1 - 0.067 * 1.073]  # world, from the base
    np.testing.assert_allclose(poses[0, :3, 3], [floor[1], -floor[0], floor[2]], atol=1e-7)  # the base turned +90 deg about z
    np.testing.assert_allclose(margins, 0.02)
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/Scene_0/bin_0")).SetTranslate(Gf.Vec3d(0.5, 0.2, 0.1))  # Randomize moves it
    host.refresh_obstacles()
    np.testing.assert_allclose(c.obstacles[-1][0][0, :3, 3], [0.2, -floor[0], floor[2]], atol=1e-7)
    run(host, 120)  # 1 s: the attach (here it rebuilds the controller), then every 1/30 s
    assert host._controller.obstacle_boxes == 3 and 1 + 29 <= len(host._controller.obstacles) <= 1 + 31


def test_without_obstacles_the_controller_has_none(host_module, monkeypatch):
    host, arm = make_host(host_module, monkeypatch)
    run(host, 4)
    assert host._controller.obstacle_boxes == 0 and host._controller.obstacles == []


def test_an_attached_body_gets_spheres_covering_its_colliders(host_module, monkeypatch):
    """The wrist camera (a 124 x 29 x 26 mm box, here turned on its mount) on fr3_hand: spheres along its long
    axis, on the hand's link and so its group; every corner of the box lies inside one of them."""
    from pxr import Gf, UsdGeom, UsdPhysics

    stage = camera_stage()
    UsdGeom.Xformable(stage.GetPrimAtPath("/Scene_0/fr3/fr3_hand")).AddTranslateOp().Set(Gf.Vec3d(0.3, 0.0, 0.5))
    camera = UsdGeom.Xformable(stage.GetPrimAtPath("/Scene_0/fr3/rsd455/RSD455"))
    camera.AddTranslateOp().Set(Gf.Vec3d(0.35, 0.0, 0.55))
    camera.AddRotateZOp().Set(30.0)
    cube = UsdGeom.Cube.Define(stage, "/Scene_0/fr3/rsd455/RSD455/collision")
    cube.CreateSizeAttr(1.0)
    cube.AddScaleOp().Set(Gf.Vec3f(0.124, 0.029, 0.026))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    mount = UsdGeom.Cube.Define(stage, "/Scene_0/fr3/mount/collision")  # the mount: a 2 cm cube on the hand
    mount.CreateSizeAttr(0.02)
    UsdPhysics.CollisionAPI.Apply(mount.GetPrim())
    log = Log()
    host, arm = make_host(host_module, monkeypatch, stage=stage, logger=log)
    model = host.model
    n = len(Model.load(ROBOT).sphere_radii)
    assert model.sphere_links[n:] == ["fr3_hand"] * (1 + 5) and set(model.sphere_groups[n:]) == {7}  # mount 1, camera 5
    pin_hand = model.pin_model.frames[model.pin_model.getFrameId("fr3_hand")].placement.homogeneous
    centres = (np.c_[model.sphere_centers[n + 1:], np.ones(5)] @ np.linalg.inv(pin_hand).T)[:, :3]  # hand frame
    T = np.eye(4)
    T[:3, :3] = [[np.cos(np.pi / 6), -np.sin(np.pi / 6), 0], [np.sin(np.pi / 6), np.cos(np.pi / 6), 0], [0, 0, 1]]
    T[:3, 3] = [0.05, 0.0, 0.05]
    box = corners(T, [0.062, 0.0145, 0.013])
    inside = np.linalg.norm(box[:, None] - centres[None], axis=2) <= model.sphere_radii[n + 1:] + 1e-6  # corners on the spheres
    assert inside.any(axis=1).all()
    assert model.sphere_radii[n + 1] < 0.025  # the box cut into 5 near-cubes: no sphere the size of the whole camera
    assert any("RSD455: 5 collision spheres" in m for _, m in log.lines)


def test_two_jaw_gripper_scales_each_joint(host_module, monkeypatch):
    """T4: joint_i = clip(scale_i * width, limits_i), one write for every jaw (the PSM's two)."""
    host, arm = make_host(host_module, monkeypatch)
    host.model.gripper_joints = [host.model.gripper_joint, host.model.gripper_joint.replace("1", "2")]
    host.model.gripper_scale = np.array([-0.5, 0.5])
    written = []
    arm.get_dof_limits = lambda: (Arr(np.r_[host.model.lower, -0.03, -0.03]), Arr(np.r_[host.model.upper, 0.03, 0.03]))
    arm.set_dof_position_targets = lambda x, dof_indices: written.append((np.asarray(x[0]).tolist(), list(dof_indices)))
    host.holder.put(Target(position=np.array([0.4, 0.0, 0.4]), gripper_width=0.08))
    run(host, 5)
    assert written == [([pytest.approx(-0.03), pytest.approx(0.03)], [7, 8])]


def test_q_rest_is_sliced_to_the_arm(host_module, monkeypatch):
    home = Model.load(ROBOT).home
    host, _ = make_host(host_module, monkeypatch, q_rest=[*home, 0.04, 0.04])  # every default_joint_state
    np.testing.assert_allclose(host._controller.q_rest, home)


def test_four_dof_stale_hold_is_joints(host_module, monkeypatch):
    """A robot below 6 DOF has no pose to hold (guide_motion refuses POSE): the stale hold is q."""
    host, arm = make_host(host_module, monkeypatch)
    host._attach(DT)
    host.model.arm_joints = host.model.arm_joints[:4]  # only the hold reads the DOF count after attach
    run(host, 3)
    held = host._controller.targets
    assert held[0].mode == JOINTS and all(t is held[0] for t in held)
    np.testing.assert_allclose(held[0].joints, arm.q[:7])
