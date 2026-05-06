"""Nudge the SO-101 end-effector along z while holding xy and orientation.

Task-level primitive for tabletop pick-and-place -- the vertical sibling
of ``so101_move_over_blocks``. Like that command, it is deliberately
narrower than ``so101_move_to_pose``:

* It only accepts a z target (absolute ``--z`` or relative ``--dz``).
* The xy position and the full tool orientation are **copied
  byte-for-byte from the current ``gripper_frame_link``-in-``base_link``
  TF transform.** There is no orientation builder, no ``atan2(y, x)``
  auto yaw, and no pitch/roll decomposition -- so whatever pose the
  gripper has right now (however it got there) keeps the same xy and
  orientation, only z changes.

Intended usage: once ``so101_move_over_blocks`` has slid the gripper
to the right xy over a target block, use ``so101_move_vertical --dz
-K`` to descend onto the block, ``so101_set_gripper --deg N`` to
grasp, then ``so101_move_vertical --dz +K`` to lift it clear before
the next ``so101_move_over_blocks``.

Because xy and orientation are unchanged from a pose the arm is
physically holding, IK only has to find a configuration at a different
height for that same wrist orientation. For modest dz steps inside the
arm's vertical reach envelope at the current xy, ``pick_ik`` almost
always finds a solution. If IK fails, the command exits with
``NO_IK_SOLUTION`` and the user's options are either (a) command a
smaller step, or (b) use ``so101_move_to_pose`` to re-orient first
(which often unlocks a wider vertical envelope) -- this command
deliberately does not retry or perturb the pose on failure, so
unreachable targets surface immediately.

Run (after sourcing the workspace, with the follower bringup +
``so101_moveit_config/move_group.launch.py`` up; see
:mod:`so101_playground.targets`)::

    # Absolute z in millimeters, base frame. XY + orientation kept.
    ros2 run so101_playground so101_move_vertical --z 250

    # Relative nudge from current z (millimeters, base frame).
    ros2 run so101_playground so101_move_vertical --dz -20    # descend 20 mm
    ros2 run so101_playground so101_move_vertical --dz +20    # lift 20 mm

There is **no table-strike check** here. Anything IK can solve gets
sent to the controller. On hardware this would need a guard -- see
``AGENTS.md -> Pre-flight reachability checks`` for the planned check
layer that belongs in the future ``motion_planner.py``. For now, pick
``--dz`` / ``--z`` values that make sense given the current
``gripper_frame_link`` height and your tabletop geometry.
"""

from __future__ import annotations

import argparse
import math
import sys

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf_transformations import euler_from_quaternion

from so101_playground.ik_utils import (
    DEFAULT_IK_SERVICE,
    extract_joint_positions,
    solve_ik,
)
from so101_playground.pose_utils import format_pose_human, lookup_ee_pose
from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG


DEFAULT_DURATION_SEC = 3.0


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="so101_move_vertical",
        description=(
            "Move the end-effector along z while holding the current xy "
            "and the current full tool orientation (as read from TF). "
            "Intended as the vertical descend/lift primitive for "
            "tabletop pick-and-place. Position is in millimeters; "
            "base frame is fixed at the configured MoveIt base frame."
        ),
    )
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument(
        "--z",
        type=float,
        metavar="Z_MM",
        help=(
            "Absolute z target in millimeters, in the configured MoveIt "
            "base frame. The xy coordinates and the full tool orientation "
            "are taken from the current TF transform; only z changes."
        ),
    )
    where.add_argument(
        "--dz",
        type=float,
        metavar="DZ_MM",
        help=(
            "Relative z nudge in millimeters from the current "
            "gripper_frame_link height, in the configured MoveIt base "
            "frame. Positive lifts, negative descends. Equivalent to "
            "reading the current z and passing --z (current.z + dz)."
        ),
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_DURATION_SEC,
        metavar="SEC",
        help=(
            "Trajectory duration in seconds. The move is a single "
            "joint-space transit; the controller interpolates linearly "
            "from the current joints to the IK solution. "
            f"Default: {DEFAULT_DURATION_SEC}."
        ),
    )
    return parser.parse_args(argv)


def _resolve_target_z_mm(
    args: argparse.Namespace,
    current: Pose,
) -> float:
    """Return the commanded z in millimeters given ``--z`` or ``--dz``.

    Exactly one of the two is set by argparse (mutually exclusive,
    required), so this is just a dispatch.
    """
    if args.z is not None:
        return float(args.z)
    return current.position.z * 1000.0 + float(args.dz)


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_move_vertical")
    log = node.get_logger()

    moveit = CONFIG.moveit

    log.info(
        f"ik_service='{DEFAULT_IK_SERVICE}', "
        f"arm_action='{CONFIG.arm.action_name}', "
        f"group='{moveit.planning_group}', "
        f"end_effector='{moveit.end_effector_link}', "
        f"base_frame='{moveit.base_frame}'"
    )

    # Everything in this command hinges on the current TF transform:
    # we literally copy xy + orientation from it. If it's missing the
    # command cannot proceed, so treat the lookup failure as fatal
    # (unlike so101_move_to_pose where it's diagnostic).
    log.info(
        f"Looking up current '{moveit.end_effector_link}' pose in "
        f"'{moveit.base_frame}' via TF ..."
    )
    current = lookup_ee_pose(node, moveit.base_frame, moveit.end_effector_link)
    if current is None:
        log.error(
            f"Could not look up current '{moveit.end_effector_link}' pose in "
            f"'{moveit.base_frame}' via TF within 5s. This command needs the "
            "current pose to copy xy + orientation. Check that "
            "robot_state_publisher and the bringup are running."
        )
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    log.info(f"Current EE pose: {format_pose_human(current)}")

    target_z_mm = _resolve_target_z_mm(args, current)

    pose = Pose()
    pose.position.x = current.position.x
    pose.position.y = current.position.y
    pose.position.z = target_z_mm / 1000.0
    # Copy the full quaternion byte-for-byte -- no rebuilding via the
    # orientation builder. This is the whole point of this command:
    # "whatever orientation you see now, keep it exactly."
    pose.orientation = current.orientation

    # Decomposed rpy for logging only -- the solver sees the quaternion.
    rpy = euler_from_quaternion(
        [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    )
    dz_mm = target_z_mm - current.position.z * 1000.0
    log.info(
        f"Input: mode={'absolute --z' if args.z is not None else 'relative --dz'}, "
        f"target_z={target_z_mm:+.1f} mm "
        f"(delta from current: dz={dz_mm:+.1f} mm), "
        f"xy held at ({current.position.x * 1000:+.1f}, "
        f"{current.position.y * 1000:+.1f}) mm, "
        f"orientation held at rpy=({math.degrees(rpy[0]):+.2f}, "
        f"{math.degrees(rpy[1]):+.2f}, {math.degrees(rpy[2]):+.2f}) deg, "
        f"duration={args.duration:.2f} s"
    )
    log.info(f"Target pose: {format_pose_human(pose)}")

    log.info(f"Solving IK via '{DEFAULT_IK_SERVICE}' ...")
    ik_code, ik_name, solution = solve_ik(node, moveit, moveit.base_frame, pose)
    if ik_code != MoveItErrorCodes.SUCCESS or solution is None:
        log.error(
            f"IK FAILED: error_code={ik_code} ({ik_name}). "
            "The requested z is not reachable while holding the current "
            "xy and orientation. This command deliberately never changes "
            "xy or orientation -- if you need a different approach pose, "
            "use so101_move_to_pose. Otherwise try a smaller step or pick "
            "a target inside the arm's reachable vertical envelope at the "
            "current xy."
        )
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    commanded_names = CONFIG.arm.commanded_joint_names
    joint_targets_rad = extract_joint_positions(solution, commanded_names)
    log.info(f"IK OK ({ik_name}). Joint targets for group '{moveit.planning_group}':")
    for name, position in zip(commanded_names, joint_targets_rad):
        log.info(
            f"  joint {name}: {math.degrees(position):+8.2f} deg "
            f"({position:+8.4f} rad)"
        )

    arm = JointTrajectoryInterface(node, CONFIG.arm, CONFIG.joint_states_topic)
    log.info(f"Waiting for joint state on '{CONFIG.joint_states_topic}' ...")
    try:
        arm.wait_for_joint_state(timeout_sec=10.0)
    except TimeoutError as exc:
        log.error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    log.info(f"Waiting for action server '{CONFIG.arm.action_name}' ...")
    try:
        arm.wait_for_action_server(timeout_sec=10.0)
    except TimeoutError as exc:
        log.error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    log.info(
        f"Sending FollowJointTrajectory goal to '{CONFIG.arm.action_name}' "
        f"(duration={args.duration:.2f} s)"
    )
    result = arm.send_positions(joint_targets_rad, duration_sec=args.duration)
    error_code = int(result.error_code)
    if error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        log.info(
            f"Move SUCCEEDED (FollowJointTrajectory.error_code={error_code})"
        )
        exit_code = 0
    else:
        log.error(
            f"Move FAILED: FollowJointTrajectory.error_code={error_code}. "
            "Typical causes: PATH_TOLERANCE_VIOLATED (-4) means the controller "
            "couldn't track the trajectory within path tolerance (try a longer "
            "--duration); GOAL_TOLERANCE_VIOLATED (-5) means the final joint "
            "positions were off (check joint limits and that the arm isn't "
            "stalled). See the controller terminal for details."
        )
        exit_code = 1

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
