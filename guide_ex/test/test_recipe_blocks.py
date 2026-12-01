"""The library's shared blocks: callers fit them with parameters, not copies."""

import pytest

from guide_ex.core.composite_node import RecoveryNode
from guide_ex.recipe import RecipeError, load

VALUES = {"robot": {"gripper_joint": "fr3_finger_joint1",
                    "home": {f"fr3_joint{i}.pos": 0.0 for i in range(1, 8)}}}


def test_retry_via_home_caller_sets_target():
    carry = load({"ref": "CarryToSupport"}, values=VALUES)

    (item,) = carry.recover["MoveOverSupport"]
    retry = item.node
    assert isinstance(retry, RecoveryNode)
    assert (retry.node_type, retry.resume_target, retry.max_retries) == ("RetryViaHome", "MoveOverSupport", 2)
    assert [type(c).__name__ for c in retry.children] == ["MoveToJointConfiguration"]


def _leaves(node):
    return [type(c).__name__ for c in node.children]


def test_go_to_rest_defaults_is_return():
    rest = load({"ref": "GoToRest", "alias": "Return"}, values=VALUES)

    assert rest.name == "Return"
    assert _leaves(rest) == ["MoveToCartesianPose", "WaitForSeconds"]
    assert rest.children[1].static_args["seconds"] == 1.0
    retry = rest.recover["MoveToRest"][0].node
    assert (retry.node_type, retry.resume_target, retry.max_retries) == ("RetryViaHome", "MoveToRest", 1)


def test_go_to_rest_release_is_unclutch():
    rest = load({"ref": "GoToRest", "alias": "Unclutch", "static_args": {"release": True, "settle": 0.5}},
                values=VALUES)

    assert _leaves(rest) == ["MoveToCartesianPose", "TransformPose", "MoveToCartesianPose", "SetGripperState",
                             "WaitForSeconds"]
    assert list(rest.children[1].static_args["l_pose"].position.to_numpy()) == [0.0, 0.0, -0.1]
    assert rest.children[4].static_args["seconds"] == 0.5


def test_flag_must_be_bool():
    with pytest.raises(RecipeError, match="`when` must be true or false"):
        load({"ref": "GoToRest", "static_args": {"release": "true"}}, values=VALUES)


def test_top_down_pose_defaults_is_get_target_pose():
    pose = load({"ref": "TopDownPose", "alias": "GetTargetPose", "dynamic_map": {"prim": "target"},
                 "output_map": {"pose": "cube_pose"}}, values=VALUES)

    assert pose.name == "GetTargetPose"
    assert _leaves(pose) == ["GetPrimPose", "ProjectRotationToBaseZ", "ReduceRotationToSymmetry", "TransformPose"]
    assert pose.dynamic_map["prim"] == "target"
    assert pose.children[1].static_args["heading_axis"] == "x"
    assert pose.children[2].static_args["symmetry"] == 4
    assert pose.output_map == {"pose": "cube_pose"}


def test_top_down_pose_in_frame_measures_in_scene():
    pose = load({"ref": "TopDownPose", "alias": "MeasureSupport",
                 "static_args": {"in_frame": True, "heading_axis": "auto"},
                 "dynamic_map": {"prim": "support", "frame_inv": "scene_pose_inv"}}, values=VALUES)

    assert _leaves(pose) == ["GetPrimPose", "TransformPose", "ProjectRotationToBaseZ", "ReduceRotationToSymmetry",
                             "TransformPose"]
    assert pose.children[1].dynamic_map == {"l_pose": "frame_inv", "r_pose": "pose"}
    assert pose.children[2].static_args["heading_axis"] == "auto"


def _z(node):
    return node.static_args["l_pose"].position.to_numpy()[2]


def test_pick_defaults_equal_dev_pick_and_lift_is_a_param():
    pick = load({"ref": "Pick"}, values=VALUES)
    deep = load({"ref": "Pick", "static_args": {"lift": {"position": [0.0, 0.0, 0.28]}}}, values=VALUES)

    by = {c.name: c for c in pick.children}
    assert [_z(by[n]) for n in ("TransformCubeApproachPose", "TransformCubeGraspPose", "TransformCubeRetreatPose")] \
        == pytest.approx([0.1, 0.01, 0.2])
    assert (by["MoveToCube"].static_args["speed"], by["WaitAfterClose"].static_args["seconds"]) == (0.2, 0.5)
    assert _z(next(c for c in deep.children if c.name == "TransformCubeRetreatPose")) == pytest.approx(0.28)


def test_regrasp_turned_order():
    turn = {"orientation": {"euler": ["z", -1.5707963267948966]}}
    rec = load({"ref": "RegraspTurned", "alias": "PickRecovery", "static_args": {"turn": turn}}, values=VALUES)

    assert isinstance(rec, RecoveryNode)
    assert (rec.name, rec.resume_target) == ("PickRecovery", "Pick")
    assert [c.name for c in rec.children] == ["GetTargetPose", "OpenGripperRecovery", "WaitAfterOpenRecovery",
                                              "RotateCubePose"]
    assert [type(c).__name__ for c in rec.children[1:]] == ["SetGripperState", "WaitForSeconds", "TransformPose"]
    yaw = rec.children[3].static_args["r_pose"].orientation.to_scipy().as_euler("xyz")[2]
    assert yaw == pytest.approx(-1.5707963267948966)


def test_placeon_name():
    place_on = load({"ref": "PlaceOn"}, values=VALUES)

    assert place_on.name == "PlaceOn"
    assert [c.name for c in place_on.children] == ["AnnouncePlace", "MeasureSupport", "CarryToSupport", "Release"]
