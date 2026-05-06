"""Open or close the SO-101 gripper to a single absolute angle in degrees.

Direct controller call -- no IK, no MoveIt, no TF. The gripper is a
1-DoF revolute joint, so "open" and "close" are just two specific
angles within the joint's range and there is nothing to plan or solve.
This is the simplest entry point in the repo.

Run (after sourcing the workspace and with the follower bringup up;
no MoveIt needed for this one)::

    # Open the gripper.
    ros2 run so101_playground so101_set_gripper --deg 0

    # Close on a block.
    ros2 run so101_playground so101_set_gripper --deg 35

The arm and gripper share one ``trajectory_controller``;
:class:`~so101_playground.robot_interface.JointTrajectoryInterface`
fans the gripper-only goal out to all six joints automatically,
holding the arm joints at their current measured positions.

Joint range and direction:

* The gripper joint's URDF range is approximately **[-10, +100]
  degrees** (calibration-dependent, see ``so101-ros-physical-ai``).
* Smaller (more negative) values open the jaws and larger values
  close them. Always verify on hardware -- run a small ``--deg`` step
  (5--10 deg) first and watch the jaws.
"""

from __future__ import annotations

import argparse
import math
import sys

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG


DEFAULT_DURATION_SEC = 1.5


def _parse_args(argv: list[str]) -> argparse.Namespace:
    gripper_names = CONFIG.gripper.commanded_joint_names
    parser = argparse.ArgumentParser(
        prog="so101_set_gripper",
        description=(
            "Set the SO-101 gripper to an absolute angle in degrees. "
            "Direct FollowJointTrajectory call to the gripper controller "
            "-- no IK, no MoveIt, no TF. "
            f"Commanded gripper joint(s): {gripper_names}. "
            "URDF joint range is approximately [-10, +100] degrees."
        ),
    )
    parser.add_argument(
        "--deg",
        type=float,
        required=True,
        metavar="DEG",
        help=(
            "Absolute gripper angle in degrees. URDF joint range is "
            "approximately [-10, +100] degrees; values outside that "
            "will be rejected by the controller. Smaller values open "
            "the jaws, larger values close them."
        ),
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_DURATION_SEC,
        metavar="SEC",
        help=(
            "Trajectory duration in seconds. The controller interpolates "
            "linearly from the current gripper angle to the target. "
            f"Default: {DEFAULT_DURATION_SEC}. Gripper transits are fast; "
            "shorten this if a quicker close is wanted."
        ),
    )
    return parser.parse_args(argv)


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_set_gripper")
    log = node.get_logger()
    log.info(
        f"joint_states='{CONFIG.joint_states_topic}', "
        f"gripper action='{CONFIG.gripper.action_name}', "
        f"shared_controller={CONFIG.shares_controller}"
    )

    gripper = JointTrajectoryInterface(node, CONFIG.gripper, CONFIG.joint_states_topic)

    log.info(f"Waiting for joint state on '{CONFIG.joint_states_topic}' ...")
    try:
        snapshot = gripper.wait_for_joint_state(timeout_sec=10.0)
    except TimeoutError as exc:
        log.error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    for name, position in zip(snapshot.names, snapshot.positions):
        log.info(
            f"Current gripper {name}: {math.degrees(position):+8.2f} deg "
            f"({position:+8.4f} rad)"
        )

    log.info(f"Waiting for action server '{CONFIG.gripper.action_name}' ...")
    try:
        gripper.wait_for_action_server(timeout_sec=10.0)
    except TimeoutError as exc:
        log.error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    target_rad = math.radians(args.deg)
    log.info(
        f"Commanding gripper to {args.deg:+.2f} deg ({target_rad:+.4f} rad) "
        f"over {args.duration:.2f} s"
    )
    # The gripper group commands a single joint here, so we just send a
    # 1-element list. JointTrajectoryInterface fills the other joints
    # the underlying shared controller expects with their current
    # measured positions.
    result = gripper.send_positions([target_rad], duration_sec=args.duration)
    error_code = int(result.error_code)
    if error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        log.info(
            f"Gripper move SUCCEEDED (FollowJointTrajectory.error_code={error_code})"
        )
        exit_code = 0
    else:
        log.error(
            f"Gripper move FAILED: FollowJointTrajectory.error_code={error_code}. "
            "Typical causes: PATH_TOLERANCE_VIOLATED (-4) means the controller "
            "couldn't track the trajectory within path tolerance (try a longer "
            "--duration); GOAL_TOLERANCE_VIOLATED (-5) usually means the "
            "requested angle is outside the gripper's joint limits (URDF range "
            "is roughly [-10, +100] deg) or the gripper is stalled on something. "
            "See the controller terminal for details."
        )
        exit_code = 1

    final = gripper.latest_snapshot()
    if final is not None:
        for name, position in zip(final.names, final.positions):
            log.info(
                f"Final gripper {name}:   {math.degrees(position):+8.2f} deg "
                f"({position:+8.4f} rad)"
            )

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
