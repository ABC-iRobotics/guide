"""LIBERO-90 stage 4's skills: Close (a drawer pushed shut)."""
import numpy as np
import pytest

from guide_ex.core.states import Layer
from guide_ex.recipe import load

VALUES = {"robot": {"gripper_joint": "fr3_finger_joint1", "home": {f"fr3_joint{i}.pos": 0.0 for i in range(1, 8)}},
          "episode": {"camera_hold": False, "hold_seconds": 0.0}}


def child(node, name):
    return next(c for c in node.children if c.name == name)


def pose(node, name):
    p = child(node, name).static_args["r_pose"]
    return p.position.to_numpy(), p.orientation.to_scipy().as_matrix()


def test_close_pushes_along_the_parts_y_with_the_hand_pitched_into_the_face():
    tree = load({"ref": "Close"}, values=VALUES)
    assert (tree.name, tree.level) == ("Close", Layer.SUBTASK) and {"part", "close"} <= set(tree.dynamic_map)
    assert tree.children[0].dynamic_map["subtask"] == "close"
    (_, rot) = pose(tree, "PushPose")
    np.testing.assert_allclose(rot[:, 2], [0, np.cos(np.radians(50)), -np.sin(np.radians(50))], atol=1e-9)  # into the face (+y) and down
    np.testing.assert_allclose(rot[:, 1], [-1, 0, 0], atol=1e-9)  # the wide axis across the push
    start, end = pose(tree, "PushPose")[0], pose(tree, "PushEndPose")[0]
    np.testing.assert_allclose(end - start, [0, 0.19, 0], atol=1e-9)  # straight along the slide axis
    np.testing.assert_allclose(pose(tree, "PushApproachPose")[0] - start, [0, -0.10, 0], atol=1e-9)
    assert tree.recover["PushShut"][0].node.resume_target == "FromDrawer" in [c.name for c in tree.children]  # a stalled push settles, then backs away