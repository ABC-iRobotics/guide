
from irob_lerobot_ros.config import ActionType
from irob_lerobot_ros.ros2robot import ROS2Robot
from lerobot.robots import Robot

from guide_core.types.geometry import Pose
from guide_ex.core.base_node import BaseNode
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer
from guide_ex.recipe import node


@node()
class MoveToCartesianPose(BaseNode):
    level = Layer.STEP

    def __init__(self, alias=None, dynamic_map=None, static_args=None, output_map=None):
        super().__init__("CartesianMove", alias, dynamic_map, static_args, output_map)

    def run(
        self,
        robot: Robot,
        target_pose: Pose,
        speed: float = 1.0,
        cartesian: bool = False,
        min_fraction: float = 0.95,
        perturb: bool = False,
        precise_end: bool = True,
        jitter: list | None = None,
        aim: bool = False,
    ) -> ExecutionResult:
        """
        Executes a Cartesian move to the specified target pose at the given speed.

        Args:
            robot (Robot): The robot to move.
            target_pose (Pose): The target pose to move to.
            speed (float): 0 to 1 (default: 1.0): MoveIt's velocity scaling factor, or
                controller: oscbf's cruise speed, speed x 0.5 m/s.
            cartesian (bool): Whether to execute the move in Cartesian space (default: False).
            min_fraction (float): A straight-line move MoveIt can compute for less than
                this share of the way is refused before the arm moves (controller: moveit;
                oscbf plans straight lines or refuses).
            perturb (bool): An aim error around the planned path (DART-style demonstrations).
            precise_end (bool): False: no settling at the goal, the next pose move blends in.
            jitter (list): [x, y, z (m), yaw (rad)], a uniform random offset of the goal.
            aim (bool): With precise_end False: miss the goal horizontally, the next move
                correcting it (the hover before a descent).
                The four act only with the robot's motion noise on (controller: oscbf).
        Returns:
            ExecutionResult: The result of the move execution.
        """

        if isinstance(robot, ROS2Robot):
            self.logger = robot.node.get_logger()  # Use the robot's logger for consistent logging
            if robot.config.arm_action_type not in [
                ActionType.CARTESIAN_POSE,
                ActionType.JOINT_POSITION,
                ActionType.JOINT_TRAJECTORY,
            ]:
                return ExecutionResult(
                    status=DemoStatus.FAILURE,
                    error_message=f"ROS2Robot does not support Cartesian moves with current arm_action_type: {robot.config.arm_action_type}",
                )
            robot.config.arm_action_type = (
                ActionType.CARTESIAN_POSE
            )  # Ensure the robot is in Cartesian mode
            # speed and min_fraction go to the robot: MoveIt's velocity scaling and straight-line
            # check (controller: moveit), or the planner's cruise speed (controller: oscbf).
            for _ in range(3):  # Retry logic for robustness
                success = robot.send_action(
                    action=target_pose.to_ros(),
                    cartesian=cartesian,
                    wait_for_execution=True,
                    speed=speed,
                    min_fraction=min_fraction,
                    perturb=perturb,
                    precise_end=precise_end,
                    jitter=jitter,
                    aim=aim,
                )
                if success:
                    break
        else:
            robot.send_action(target_pose.toDict())
            success = True  # Assume success for non-ROS2Robot implementations

        if not success:
            return ExecutionResult(
                status=DemoStatus.FAILURE,
                error_message="Failed to execute Cartesian move to target pose.",
            )

        return ExecutionResult(
            status=DemoStatus.PERFECT,
        )
