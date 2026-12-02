import math
import time

import numpy as np
import pytest

from fr3_fixture import HOME
from guide_motion.control import GAINS, Controller
from guide_motion.targets import JOINTS, TWIST, Target


@pytest.fixture(scope="module", params=["torque", "velocity"])
def controller(request, fr3_model):
    c = Controller(fr3_model, request.param)
    c.warm_up()
    return c


def hold(model, q=HOME):
    p, R = model.ee_pose(q)
    return Target(position=p, rotation=R)


def test_every_barrier_is_satisfied_at_home(controller):
    assert controller.barrier_values(HOME).min() > 0


def test_hold_is_gravity_compensation_or_rest(controller):
    u = controller.step(hold(controller.model), HOME, np.zeros(7))
    if controller.mode == "torque":
        np.testing.assert_allclose(u, np.asarray(controller.model.manipulator.gravity_vector(HOME)), atol=0.02)
    else:
        assert np.abs(u).max() < 0.05


def test_recorded_inputs_give_the_same_command_twice(controller):
    rng = np.random.default_rng(1)
    for _ in range(5):
        q, qd = HOME + 0.1 * rng.standard_normal(7), 0.1 * rng.standard_normal(7)
        target = hold(controller.model, HOME + 0.05 * rng.standard_normal(7))
        assert np.array_equal(controller.step(target, q, qd), controller.step(target, q, qd))


def test_a_target_ahead_pulls_the_tool_forward(controller):
    model = controller.model
    p, R = model.ee_pose(HOME)
    u = controller.step(Target(position=p + [0.01, 0, 0], rotation=R), HOME, np.zeros(7))
    J = np.asarray(model.manipulator.ee_jacobian(HOME))[:3]
    if controller.mode == "torque":
        man = model.manipulator
        u = np.linalg.solve(np.asarray(man.mass_matrix(HOME)), u - np.asarray(man.gravity_vector(HOME)))
    assert (J @ u)[0] > 0 and abs((J @ u)[0]) > 5 * np.abs((J @ u)[1:]).max()


def test_a_pose_targets_joints_are_its_posture(controller):
    # at the target's pose and joints, at rest: nothing to do but hold (no pull back towards q_rest)
    q = HOME + np.array([0.3, 0.2, -0.3, 0.1, 0.0, 0.0, 0.0])
    p, R = controller.model.ee_pose(q)
    held = controller.step(Target(position=p, rotation=R, joints=q), q, np.zeros(7))
    pulled = controller.step(Target(position=p, rotation=R), q, np.zeros(7))
    rest = np.asarray(controller.model.manipulator.gravity_vector(q)) if controller.mode == "torque" else np.zeros(7)
    assert np.abs(held - rest).max() < 0.05 < np.abs(pulled - rest).max()


def test_twist_and_joint_targets(controller):
    u = controller.step(Target(mode=TWIST, twist=np.r_[0.05, 0, 0, 0, 0, 0]), HOME, np.zeros(7))
    assert np.all(np.isfinite(u))
    u = controller.step(Target(mode=JOINTS, joints=HOME), HOME, np.zeros(7))
    assert np.all(np.isfinite(u))


def test_infeasible_step_falls_back_to_damping_and_gravity(controller, monkeypatch):
    """Ruling 1 (2026-10-19): torque mode applies joint damping plus gravity compensation, never damping alone."""
    before = controller.events["infeasible"]
    monkeypatch.setattr(controller, "_fn", lambda *a: (np.full(7, np.nan), 0.0))
    qd = np.full(7, 0.1)
    u = controller.step(hold(controller.model), HOME, qd)
    assert controller.events["infeasible"] == before + 1
    if controller.mode == "torque":
        g = np.asarray(controller.model.manipulator.gravity_vector(HOME))
        np.testing.assert_allclose(u, g - controller.gains["kd_null"] * qd, atol=1e-12)
    else:
        np.testing.assert_allclose(u, 0.0)


def test_command_is_clamped_to_the_urdf_limits(controller, monkeypatch):
    monkeypatch.setattr(controller, "_fn", lambda *a: (np.full(7, 1e3), 0.0))
    np.testing.assert_allclose(controller.step(hold(controller.model), HOME, np.zeros(7)), controller.limit)


def test_step_cost_regression(controller):
    """Standalone guard only; the RTF gate is the Isaac check (Plan B)."""
    target, rng = hold(controller.model), np.random.default_rng(2)
    times = []
    for _ in range(200):
        q = HOME + 0.01 * rng.standard_normal(7)
        start = time.perf_counter()
        controller.step(target, q, np.zeros(7))
        times.append(time.perf_counter() - start)
    assert np.mean(times[20:]) < (0.5e-3 if controller.mode == "torque" else 0.3e-3), np.mean(times[20:])


def test_a_state_past_a_joint_limit_gives_a_finite_inward_command(controller):
    q = HOME.copy()
    q[3] = controller.model.upper[3] + 0.01  # joint 4 a hair past its upper limit (a measurement can be)
    u = controller.step(hold(controller.model, HOME), q, np.zeros(7))
    assert np.all(np.isfinite(u))
    if controller.mode == "velocity":
        assert u[3] < 0


def test_float32_states_give_the_float64_command(controller):
    q32 = (HOME + 0.01).astype(np.float32)
    target = hold(controller.model)
    np.testing.assert_array_equal(controller.step(target, q32, np.zeros(7, np.float32)),
                                  controller.step(target, q32.astype(np.float64), np.zeros(7)))


def test_the_gains_are_the_specs(controller):
    """S2b spec 5: LIBERO-like torque gains (zeta = 1), OSCBF's velocity gains; joint goals (2026-10-22) at the task stiffness."""
    assert GAINS["torque"] == {"kp": 150.0, "kd": 2 * math.sqrt(150.0), "kp_null": 10.0, "kd_null": 2 * math.sqrt(10.0),
                               "kp_joint": 150.0, "kd_joint": 2 * math.sqrt(150.0)}
    assert GAINS["velocity"] == {"kp_pos": 50.0, "kp_rot": 20.0, "kp_null": 10.0, "kp_joint": 20.0}
    assert controller.gains == GAINS[controller.mode]


def test_the_barrier_rows_catch_self_collision_and_the_workspace(controller):
    """FR3: 21 self-collision group pairs, 14 joint limits, 6 workspace faces, 1 singularity."""
    assert controller.barrier_values(HOME).shape == (42,)
    folded = controller.barrier_values(np.array([0, 0.5, 0, -2.9, 0, 0.8, 0.785]))  # hand folded onto the upper arm
    assert folded[:21].min() < 0 and folded[21:].min() > 0
    low = HOME.copy()
    low[1], low[3] = 1.7, -0.3  # the tool 10 cm below the base plane
    h = controller.barrier_values(low)
    assert h[37] < 0 and np.delete(h, 37).min() > 0  # row 37: tool z above the box's floor


def test_a_non_finite_state_gives_a_zero_command(controller):
    """Every host routes through step: a NaN measurement must not become a NaN command."""
    before = controller.events["infeasible"]
    q = HOME.copy()
    q[2] = np.nan
    np.testing.assert_array_equal(controller.step(hold(controller.model), q, np.zeros(7)), np.zeros(7))
    assert controller.events["infeasible"] == before + 1


def test_a_float32_pose_target_does_not_recompile(controller):
    """A recompile is a ~4 s stall inside the physics callback."""
    p, R = controller.model.ee_pose(HOME)
    compiled = controller._fn._cache_size()
    controller.step(Target(position=p.astype(np.float32), rotation=R.astype(np.float32)), HOME, np.zeros(7))
    assert controller._fn._cache_size() == compiled


def test_gravity_is_public_and_the_models_own(controller):
    """Plan B's velocity feedforward calls it (controller, B4 M1): the compiled gravity the attach check matches to PhysX."""
    np.testing.assert_allclose(controller.gravity(HOME), controller.model.manipulator.gravity_vector(HOME), atol=1e-9)


def test_warm_up_compiles_the_barrier_check(fr3_model):
    """Plan B checks the barriers at registration and attach (controller, B5-2): their ~0.2 s first
    compile belongs in warm_up, never unlogged inside the physics step."""
    c = Controller(fr3_model, "torque")
    c.warm_up()
    assert c._h._cache_size() == 1


def test_a_joint_goal_unwinds_a_wound_wrist(controller):
    """turn_on_the_stove (2026-10-22): from a failed Turn's wrist (j5 -2.53, j7 at its limit) MoveHome tracked as the
    goal's FK pose stalled 8 mm / 28 deg off home on another branch, every later attempt failing. Joint space gets home."""
    import pinocchio as pin

    from guide_motion.model import Model

    model = controller.model
    # the plant has the controller's (PhysX) masses, as in Isaac: the exporter URDF's wrist is far lighter, and
    # computed torque from the heavier model over-drives it past what this explicit 120 Hz rollout can integrate
    plant = Model(model.urdf_text, model.xrdf)
    wound = np.array([0.0376, 0.2269, -0.3308, -2.0589, -2.5255, 4.0082, 3.0146])
    hz = 240 if controller.mode == "velocity" else 120
    q, qd = wound.copy(), np.zeros(7)
    for k in range(6 * hz):  # the planner's joint interpolation over 4 s, then hold
        if controller.mode == "velocity" or k % 2 == 0:
            goal = wound + min(1.0, k / (4 * hz)) * (HOME - wound)
            u = controller.step(Target(mode=JOINTS, joints=goal), q, qd)
        if controller.mode == "velocity":
            q = q + u / hz
        else:
            qd = qd + pin.aba(plant.pin_model, plant.pin_data, q, qd, u) / hz
            q = q + qd / hz
    assert np.abs(q - HOME).max() < 0.02


def test_controller_takes_model_gains_and_barriers(fr3_model, monkeypatch):
    monkeypatch.setattr(fr3_model, "gains", {"torque": {"kp": 100.0}})
    monkeypatch.setattr(fr3_model, "barriers", {"singularity": 1e-6})
    c = Controller(fr3_model, "torque")
    assert c.gains["kp"] == 100.0 and c.gains["kd_null"] == GAINS["torque"]["kd_null"] and c.barriers["singularity"] == 1e-6
    assert Controller(fr3_model, "torque", gains={"kp": 50.0}).gains["kp"] == 50.0  # an explicit gain wins


def test_joints_only_below_six_dof(fr3_model):
    """A 4-DOF arm (the FR3 with joints 5..7 locked): POSE and TWIST raise, JOINTS runs."""
    import copy

    from guide_motion.model import Model

    xrdf = copy.deepcopy(fr3_model.xrdf)
    xrdf["cspace"]["joint_names"] = xrdf["cspace"]["joint_names"][:4]
    model = Model(fr3_model.urdf_text, xrdf)
    c = Controller(model, "torque")
    p, R = model.ee_pose(model.home)
    for target in (Target(position=p, rotation=R), Target(mode=TWIST, twist=np.zeros(6))):
        with pytest.raises(ValueError):
            c.step(target, model.home, np.zeros(4))
    u = c.step(Target(mode=JOINTS, joints=model.home), model.home, np.zeros(4))
    assert u.shape == (4,) and np.all(np.isfinite(u))


def _rollout(model, target, seconds):
    """The host's 60 Hz torque step on a 120 Hz Pinocchio plant with the model's masses (explicit Euler):
    (q, peak |u| per joint, infeasible steps)."""
    import pinocchio as pin

    from guide_motion.model import Model

    plant, c = Model(model.urdf_text, model.xrdf), Controller(model, "torque")
    q, qd, peak = model.home.copy(), np.zeros(model.nq_arm), np.zeros(model.nq_arm)
    for k in range(int(seconds * 120)):
        if k % 2 == 0:
            u = c.step(target, q, qd)
            peak = np.maximum(peak, np.abs(u))
        qd = qd + pin.aba(plant.pin_model, plant.pin_data, q, qd, u) / 120
        q = q + qd / 120
    return q, peak, c.events["infeasible"]


def test_the_psm_reaches_a_wrist_offset():
    """T3: +1 cm x, -1 cm z and the wrist pitched 20 deg, within 0.5 mm / 1 deg in 2 s (wrist links of 0.3 g)."""
    from scipy.spatial.transform import Rotation

    from guide_motion.model import Model

    model = Model.load("psm")
    p, _ = model.ee_pose(model.home)
    _, R = model.ee_pose(model.home + [0, 0, 0, 0, math.radians(20), 0])
    q, peak, infeasible = _rollout(model, Target(position=p + [0.01, 0, -0.01], rotation=R), 2.0)
    p_end, R_end = model.ee_pose(q)
    assert np.all(np.isfinite(q)) and infeasible == 0 and np.all(peak <= model.max_effort)
    assert np.linalg.norm(p_end - p - [0.01, 0, -0.01]) <= 5e-4 and Rotation.from_matrix(R_end @ R.T).magnitude() <= math.radians(1)


def test_the_ecm_takes_a_joint_step():
    """T3: the 4-DOF ECM (JOINTS only) to home + 0.1 (rad, m) within 0.005 in 2 s."""
    from guide_motion.model import Model

    model = Model.load("ecm")
    q, peak, infeasible = _rollout(model, Target(mode=JOINTS, joints=model.home + 0.1), 2.0)
    assert infeasible == 0 and np.all(peak <= model.max_effort) and np.abs(q - model.home - 0.1).max() <= 5e-3


def test_the_integral_shift_closes_a_steady_offset_near_the_goal_and_decays_away(controller):
    from guide_motion.control import INTEGRAL_CAP

    p, R = controller.model.ee_pose(HOME)
    try:
        for _ in range(100):  # the tool held 5 mm under the goal (a load the model lacks): the goal shifts up
            controller.step(Target(position=p + [0, 0, 0.005], rotation=R), HOME, np.zeros(7), dt=0.05)
        assert controller.shift[2] > 0.004 and np.linalg.norm(controller.shift[:3]) <= INTEGRAL_CAP[0] + 1e-12
        before = controller.shift.copy()
        controller.step(Target(position=p + [0.03, 0, 0], rotation=R), HOME, np.zeros(7), dt=0.05)  # a moving goal's lag
        np.testing.assert_allclose(controller.shift, before * 0.9)  # decays, never winds up
        for _ in range(100):  # a later goal far away: the stale shift unwinds
            controller.step(Target(position=p + [0.03, 0, 0], rotation=R), HOME, np.zeros(7), dt=0.05)
        assert np.linalg.norm(controller.shift) < 1e-4
        for _ in range(100):
            controller.step(Target(mode=JOINTS, joints=HOME + 0.01), HOME, np.zeros(7), dt=0.05)
        assert np.all(controller.joint_shift > 0) and controller.joint_shift.max() <= INTEGRAL_CAP[2]
    finally:
        controller.shift[:], controller.joint_shift[:] = 0.0, 0.0
