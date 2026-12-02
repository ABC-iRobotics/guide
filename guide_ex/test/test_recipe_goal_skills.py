"""LIBERO-Goal's skills (S3 v2 G6a-d): Pull, Turn and the leaves under them (PushPoses: a push's line)."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from guide_core.types.geometry import Pose
from guide_ex.core.base_node import BaseNode
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer
from guide_ex.recipe import load
from guide_ex.utility.pose import PoseDisplacement, PushPoses, RotateAbout

VALUES = {"robot": {"gripper_joint": "fr3_finger_joint1", "home": {f"fr3_joint{i}.pos": 0.0 for i in range(1, 8)}},
          "episode": {"camera_hold": False, "hold_seconds": 0.0}}


def pose(xyz, rot=None):
    return Pose.from_numpy(np.array(xyz, float), rot or R.identity())


def child(node, name):
    return next(c for c in node.children if c.name == name)


def test_displacement_reads_a_slide_and_a_hinge():
    out = PoseDisplacement().run(pose([0, -0.12, 0.3]), pose([0, 0, 0.3])).outputs
    assert np.isclose(out["distance"], 0.12) and np.isclose(out["angle"], 0.0)
    out = PoseDisplacement().run(pose([0, 0, 0], R.from_euler("z", -0.7)), pose([0, 0, 0], R.from_euler("z", 0.2))).outputs
    assert np.isclose(out["angle"], 0.9) and np.isclose(out["distance"], 0.0)


@pytest.mark.parametrize("direction", [1.0, -1.0])
def test_rotate_about_turns_by_the_signed_angle(direction):
    about = pose([1.0, 2.0, 0.0], R.from_euler("z", 0.3))
    out = RotateAbout().run(about * pose([0.06, 0, 0]), about, 0.15, direction).outputs["pose"]
    rel = (about.inv() * out)
    assert np.isclose(np.hypot(*rel.position.to_numpy()[:2]), 0.06)
    assert np.isclose(rel.orientation.to_scipy().as_rotvec()[2], direction * 0.15)


def test_push_poses_run_along_the_line_to_the_goal_with_the_hand_down():
    out = PushPoses().run(pose([0.5, 0.1, 0.02]), pose([0.5, 0.4, 0.02]), reach=0.1, gap=0.05, height=0.015).outputs
    start, end = out["start_pose"], out["end_pose"]
    np.testing.assert_allclose(start.position.to_numpy(), [0.5, -0.05, 0.035], atol=1e-9)
    np.testing.assert_allclose(end.position.to_numpy(), [0.5, 0.3, 0.035], atol=1e-9)
    hand = end.orientation.to_scipy().as_matrix()
    np.testing.assert_allclose(hand[:, 0], [0, 1, 0], atol=1e-9)  # x along the push
    np.testing.assert_allclose(hand[:, 2], [0, 0, -1], atol=1e-9)  # fingers down
    assert PushPoses().run(pose([0, 0, 0]), pose([0, 0, 0])).status == DemoStatus.FAILURE


def test_a_leaning_turned_push_hand_keeps_its_line_and_tilts_its_wrist_ahead():
    out = PushPoses().run(pose([0.5, 0.1, 0.02]), pose([0.5, 0.4, 0.02]), reach=0.1, gap=0.05, height=0.015,
                          yaw=-0.3, lean=0.5).outputs
    np.testing.assert_allclose(out["start_pose"].position.to_numpy(), [0.5, -0.05, 0.035], atol=1e-9)
    hand = out["end_pose"].orientation.to_scipy().as_matrix()
    assert hand[2, 2] == pytest.approx(-np.cos(0.5))  # still pointing down, 0.5 rad off vertical
    assert -hand[:, 2] @ [0, 1, 0] == pytest.approx(np.sin(0.5) * np.cos(0.3))  # the wrist (behind the TCP) leans ahead
    assert np.arctan2(hand[1, 1], hand[0, 1]) == pytest.approx(-0.3)  # y (along +x unturned) turned by yaw


def test_the_skills_load_at_subtask_and_name_their_context():
    for name, keys in {"Pull": {"part", "pull"}, "Turn": {"part", "turn", "direction"}}.items():
        tree = load({"ref": name}, values=VALUES)
        assert (tree.name, tree.level) == (name, Layer.SUBTASK)
        assert keys <= set(tree.dynamic_map) | set(tree.static_args)
        assert tree.children[0].dynamic_map["subtask"] == name.lower()
    via_home = load({"ref": "Turn"}, values=VALUES).recover["MoveFromRim"][0].node  # leaves the knob in joint space
    assert via_home.resume_target == "OpenAfterTurn" and via_home.children[0].node_type == "JointMove"


def test_the_handle_pose_has_the_hand_pointing_into_the_drawer_face_and_fingers_vertical():
    grasp = child(child(load({"ref": "Pull"}, values=VALUES), "ToHandle"), "GoalPose").static_args["r_pose"].orientation.to_scipy().as_matrix()
    np.testing.assert_allclose(grasp[:, 2], [0, 1, 0], atol=1e-9)  # approach: +y, into the face (opens toward -y)
    np.testing.assert_allclose(grasp[:, 1], [0, 0, 1], atol=1e-9)  # finger opening: up, across the horizontal bar


class Stub(BaseNode):
    """Stands in for a leaf that needs the simulator: `run` is the function given (None fails the leaf)."""
    level = Layer.STEP

    def __init__(self, like, fn):
        super().__init__(like.node_type, like.name, like.dynamic_map, like.static_args, like.output_map)
        self.fn = fn

    def run(self, **kw):
        out = self.fn(**kw)
        return ExecutionResult(status=DemoStatus.FAILURE if out is None else DemoStatus.PERFECT, outputs=out or {})


def test_pull_stops_when_the_drawer_has_slid_14_5_cm():
    """The hand backs off 15 cm in one stroke along the hand's -z (the drawer's -y), the stand-in drawer follows it."""
    loop = child(load({"ref": "Pull"}, values=VALUES), "PullUntilOpen")
    start = pose([0.6, 0.0, 0.3])
    goals = []

    def step(target_pose, **kw):
        goals.append(target_pose.position.to_numpy())
        return {}

    loop.children[1] = Stub(loop.children[1], step)
    loop.children[2] = Stub(loop.children[2], lambda **kw: {"part_now": pose(start.position.to_numpy() + [0, goals[-1][1] + 0.1, 0])})
    hand = Pose.from_numpy(np.array([0.6, -0.1, 0.3]), R.from_euler("ZX", [np.pi, np.pi / 2]))
    result = loop.run(robot=None, sim_namespace="/Sim_0", scene_namespace="/Scene_0", part="p", reference=start, pose=hand)

    assert result.status == DemoStatus.PERFECT and result.outputs["distance"] >= 0.145
    assert len(goals) == 1  # one continuous stroke; never a 2nd, which runs into the drawer's end stop (16 cm)


def test_a_pull_step_stalled_on_the_end_stop_still_opens_the_drawer():
    """A drawer lagging the hand by 1.2 cm is short after the stroke; the 2nd stalls at its 16 cm stop, the loop settles,
    measures it there and the loop ends."""
    loop = child(load({"ref": "Pull"}, values=VALUES), "PullUntilOpen")
    start, goals = pose([0.6, 0.0, 0.3]), []

    def step(target_pose, **kw):
        goals.append(target_pose.position.to_numpy())
        return None if -(goals[-1][1] + 0.1) > 0.16 else {}

    loop.children[1] = Stub(loop.children[1], step)
    loop.children[2] = Stub(loop.children[2], lambda **kw: {"part_now": pose(start.position.to_numpy() + [0, -min(-(goals[-1][1] + 0.1) - 0.012, 0.16), 0])})
    end_stop = loop.recover["Step"][0].node
    end_stop.children[0] = Stub(end_stop.children[0], lambda **kw: {})
    hand = Pose.from_numpy(np.array([0.6, -0.1, 0.3]), R.from_euler("ZX", [np.pi, np.pi / 2]))
    result = loop.run(robot=None, sim_namespace="/Sim_0", scene_namespace="/Scene_0", part="p", reference=start, pose=hand)

    assert result.status == DemoStatus.PERFECT and result.outputs["distance"] >= 0.145 and len(goals) == 2
    np.testing.assert_allclose(goals[-1] - [0.6, -0.1, 0.3], [0, -0.15 * len(goals), 0], atol=1e-9)


@pytest.mark.parametrize("direction", [1.0, -1.0])
def test_one_stroke_turns_a_lagging_knob_past_0_55_rad_in_either_direction(direction):
    loop = child(load({"ref": "Turn"}, values=VALUES), "TurnUntilOn")
    start = pose([0.4, 0.2, 0.1], R.from_euler("z", 0.5))
    hands = []

    def sweep(target_pose, **kw):
        hands.append(target_pose)
        return {}

    def knob_now(**kw):  # the knob follows the hand's turn about its axis
        turned = (start.inv() * hands[-1]).position.to_numpy()
        first = (start.inv() * hands[0]).position.to_numpy()
        return {"part_now": pose(start.position.to_numpy(), start.orientation.to_scipy() * R.from_euler(
            "z", np.arctan2(turned[1], turned[0]) - np.arctan2(first[1], first[0]) + direction * 0.58))}  # lags the 0.7 rad hand

    loop.children[1] = Stub(loop.children[1], sweep)
    loop.children[2] = Stub(loop.children[2], knob_now)
    rim = start * pose([0.062, 0.0, 0.02], R.from_euler("x", np.pi))
    result = loop.run(robot=None, sim_namespace="/Sim_0", scene_namespace="/Scene_0", part="p", reference=start,
                      about=start, pose=rim, direction=direction)

    assert result.status == DemoStatus.PERFECT and result.outputs["angle"] >= 0.55
    assert len(hands) == 1  # one continuous 0.7 rad stroke
    sweep_dir = np.sign((start.inv() * hands[-1]).position.to_numpy()[1])
    assert sweep_dir == direction


def test_the_libero_values_come_from_the_converted_colliders():
    """Turn: the closed fingers sit on the lever's +x flank (0.0137 m) with 1 cm half-width and a gap, above the flange (0.0128 m), below the lever top
    (0.050 m)."""
    rim = child(child(load({"ref": "Turn"}, values=VALUES), "ToRim"), "GoalPose").static_args["r_pose"].position.to_numpy()
    assert rim[0] > 0.0137 + 0.01 and 0.0128 + 0.01 < rim[2] < 0.050 and -0.0172 < rim[1] < 0.052


def test_a_stalled_descent_grasps_where_it_stops():
    """Pick closes on a contact short of the grasp (CheckClash still judges it)."""
    put_on = load({"ref": "PutOn"}, values=VALUES)
    grasp = child(put_on, "Pick").recover["MoveToCube"][0].node
    assert (grasp.name, grasp.resume_target) == ("GraspOnContact", "CloseGripper")
    put_on = child(child(put_on, "PlaceOn"), "Release").recover["LowerOntoSupport"][0].node
    assert put_on.name == "LowerViaHome"  # a tower still detours through home
