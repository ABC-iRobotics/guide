"""SetGripperState's `width`: the robot's first gripper joint, the one ${robot.gripper_joint} names."""

import logging
from types import SimpleNamespace

import pytest
from irob_lerobot_ros.config import ActionType
from irob_lerobot_ros.ros2robot import ROS2Robot

from guide_ex.steps.end_effector.gripper_control import SetGripperState


class FakeRobot(ROS2Robot):
    def __del__(self):  # never connected
        pass


def _robot(sent):
    robot = FakeRobot.__new__(FakeRobot)
    robot.node = SimpleNamespace(get_logger=lambda: logging.getLogger("gripper"),
                                 get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0)))
    robot.config = SimpleNamespace(gripper_joint_names=["j1", "j2"], gripper_action_type=ActionType.JOINT_POSITION)
    robot.sleep = lambda seconds: None
    robot.joint_state = SimpleNamespace(name=["j1", "j2"], position=[0.01, 0.01])
    robot.send_action = lambda action, **kwargs: sent.append(action) or True
    return robot


def test_width_sets_first_gripper_joint():
    sent = []
    SetGripperState().run(_robot(sent), width=0.01)
    assert sent == [{"j1.pos": 0.01}]


def test_both_args_raises():
    with pytest.raises(ValueError, match="exactly one"):
        SetGripperState().run(_robot([]), gripper_goal_pos={"j1": 0.01}, width=0.01)
