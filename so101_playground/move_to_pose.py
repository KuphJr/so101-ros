"""Move the SO-101 end-effector to a target pose via IK + direct FollowJointTrajectory.

This command is a **joint-space transit**, not a MoveIt plan. It:

1. Builds the target pose (position + 5-DoF orientation family; see below).
2. Solves IK via MoveIt's ``/compute_ik`` service for
   ``gripper_frame_link``.
3. Extracts the arm joint positions from the IK solution.
4. With ``--dry-run``: logs the planned joints and exits without touching
   the controller. Without ``--dry-run``: sends the joints to the
   follower's ``trajectory_controller`` ``FollowJointTrajectory`` action
   as a single-point trajectory over ``--duration`` seconds.

There is no free-space planner in the loop, no collision checking, no
OMPL. The tradeoff is intentional: for positioning the 5-DoF SO-101 at
a specific workspace pose on an open table, the planner buys nothing
and introduces opaque failure modes (``move_group`` rejecting requests
before planning). Scene-aware / pick-and-place moves will layer higher
planning primitives back in via ``motion_primitives.py`` when that work
lands; see AGENTS.md.

Run (after sourcing the workspace, with the follower bringup +
``so101_moveit_config/move_group.launch.py`` both up; see
:mod:`so101_playground.targets`)::

    # Top-down gripper, 25 cm forward and 15 cm up. Always start with --dry-run
    # to confirm the IK solution looks sane before sending it to hardware.
    ros2 run so101_playground so101_move_to_pose --xyz 250 0 150 --dry-run
    ros2 run so101_playground so101_move_to_pose --xyz 250 0 150

    # Tilted 30 deg from straight-down, jaws rotated 45 deg.
    ros2 run so101_playground so101_move_to_pose \\
        --xyz 250 0 150 --pitch 30 --roll 45 --dry-run

CLI inputs and SO-101 5-DoF orientation convention
--------------------------------------------------

The SO-101 has 5 DoF: base yaw -> shoulder pitch -> elbow pitch ->
wrist pitch -> wrist roll. The wrist's last two joints can only orient
the gripper *inside* the arm's swing plane (the plane through the base
z-axis and the target). That makes the world-frame yaw of the gripper
a function of position, not a free parameter -- asking for an
arbitrary 6-D orientation will fail IK most of the time.

This entry point therefore takes only:

* ``--xyz X Y Z``    -- target position in **millimeters**, expressed
  in ``--frame``. Converted internally to meters before being fed to IK.
* ``--pitch DEG``    -- tilt of the gripper's approach axis away from
  straight-down, **toward the radial-outward direction** (away from the
  base column). 0 = straight down, 90 = horizontal-outward. Default 0.
* ``--roll DEG``     -- rotation around the gripper's own approach
  axis, i.e. wrist roll (joint 5). Default 0.
* ``--frame FRAME``  -- frame the target pose is expressed in. Defaults
  to ``base_link``.
* ``--duration SEC`` -- trajectory duration in seconds (default 3.0).
* ``--dry-run``      -- solve IK and log the planned joints; do NOT
  send them to the controller. Use this every time before driving the
  arm; it's the only safety check the command currently has.

The base yaw of the arm plane is computed automatically from
``atan2(y, x)`` so the kinematics are always solvable in principle. The
final quaternion fed to MoveIt's IK is built as
``Rz(atan2(y, x)) * Ry(90 - pitch) * Rx(roll)`` (intrinsic, applied
left-to-right), matching ``gripper_frame_link``'s native axes (+X =
approach axis straight down at home, +Z = radial-outward at yaw_t = 0).
See :func:`so101_playground.pose_utils.orientation_for_5dof`.
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Sequence

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from so101_playground.ik_utils import (
    DEFAULT_IK_SERVICE,
    extract_joint_positions,
    solve_ik,
)
from so101_playground.pose_utils import (
    format_pose_human,
    lookup_ee_pose,
    orientation_for_5dof,
)
from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG


DEFAULT_DURATION_SEC = 3.0


def _parse_args(argv: list[str]) -> argparse.Namespace:
    default_frame = CONFIG.moveit.base_frame
    parser = argparse.ArgumentParser(
        prog="so101_move_to_pose",
        description=(
            "Move the end-effector to a target pose via IK + direct "
            "FollowJointTrajectory (no MoveIt planner involved). "
            "Position is in millimeters; orientation is given as gripper "
            "pitch and wrist roll, in degrees. Base yaw of the arm plane "
            "is computed from xy automatically (SO-101 is 5 DoF; "
            "world-frame yaw is not a free parameter)."
        ),
    )
    parser.add_argument(
        "--xyz",
        nargs=3,
        type=float,
        required=True,
        metavar=("X_MM", "Y_MM", "Z_MM"),
        help="Target position in millimeters, expressed in --frame.",
    )
    parser.add_argument(
        "--pitch",
        type=float,
        default=0.0,
        metavar="DEG",
        help=(
            "Gripper pitch in degrees: tilt of the approach axis away from "
            "straight-down, toward the radial-outward direction. "
            "0 = straight down, 90 = horizontal-outward. Default: 0."
        ),
    )
    parser.add_argument(
        "--roll",
        type=float,
        default=0.0,
        metavar="DEG",
        help=(
            "Wrist roll in degrees: rotation around the gripper's own "
            "approach axis (joint 5 of the SO-101). Default: 0."
        ),
    )
    parser.add_argument(
        "--frame",
        type=str,
        default=default_frame,
        help=f"Frame the target pose is expressed in. Default: '{default_frame}'.",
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
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help=(
            "Solve IK and log the planned joint targets, but do NOT send "
            "them to the controller. Use this every time before driving "
            "the arm; it's the only safety check this command currently "
            "has."
        ),
    )
    return parser.parse_args(argv)


def _build_pose(
    xyz_mm: Sequence[float],
    pitch_deg: float,
    roll_deg: float,
) -> tuple[Pose, float]:
    """Convert CLI inputs into a ``geometry_msgs/Pose`` and the auto yaw.

    Orientation is delegated to :func:`pose_utils.orientation_for_5dof`,
    which is the single source of truth for the SO-101 5-DoF orientation
    family. The returned yaw (radians) is exposed only for logging.
    """
    x_m = xyz_mm[0] / 1000.0
    y_m = xyz_mm[1] / 1000.0
    z_m = xyz_mm[2] / 1000.0

    orientation, yaw_t = orientation_for_5dof(
        x_m, y_m, math.radians(pitch_deg), math.radians(roll_deg)
    )

    pose = Pose()
    pose.position.x = x_m
    pose.position.y = y_m
    pose.position.z = z_m
    pose.orientation = orientation
    return pose, yaw_t


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_move_to_pose")
    log = node.get_logger()

    moveit = CONFIG.moveit
    pose, auto_yaw_rad = _build_pose(args.xyz, args.pitch, args.roll)

    log.info(
        f"ik_service='{DEFAULT_IK_SERVICE}', "
        f"arm_action='{CONFIG.arm.action_name}', "
        f"group='{moveit.planning_group}', "
        f"end_effector='{moveit.end_effector_link}', "
        f"base_frame='{moveit.base_frame}'"
    )
    log.info(
        f"Input: xyz=({args.xyz[0]:.1f}, {args.xyz[1]:.1f}, {args.xyz[2]:.1f}) mm, "
        f"pitch={args.pitch:+.2f} deg, roll={args.roll:+.2f} deg, "
        f"frame='{args.frame}', duration={args.duration:.2f} s, "
        f"dry_run={args.dry_run} "
        f"(auto base-yaw from atan2(y, x) = {math.degrees(auto_yaw_rad):+.2f} deg)"
    )
    log.info(f"Converted pose: {format_pose_human(pose)}")

    current = lookup_ee_pose(node, moveit.base_frame, moveit.end_effector_link)
    if current is None:
        log.warn(
            f"Could not look up current '{moveit.end_effector_link}' pose in "
            f"'{moveit.base_frame}' via TF within 5s. Continuing without it."
        )
    else:
        log.info(f"Current EE pose:  {format_pose_human(current)}")

    log.info(f"Solving IK via '{DEFAULT_IK_SERVICE}' ...")
    ik_code, ik_name, solution = solve_ik(node, moveit, args.frame, pose)
    if ik_code != MoveItErrorCodes.SUCCESS or solution is None:
        log.error(
            f"IK FAILED: error_code={ik_code} ({ik_name}). "
            "The requested pose is not kinematically reachable for the active "
            f"'{moveit.planning_group}' group with the current state. "
            "Yaw is computed from xy automatically, so the orientation should "
            "always be in-plane; remaining causes are usually that the position "
            "is outside the arm's reach, the requested --pitch is too steep "
            "for that position (try lower |pitch|), or the goal collides with "
            "the robot. Try just '--xyz X Y Z' (top-down, pitch=roll=0) first "
            "to confirm the position is reachable, then add pitch/roll."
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

    if args.dry_run:
        log.info("--dry-run: skipping controller dispatch. Exiting cleanly.")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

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
