"""Run a simple end-to-end pick-and-place cycle for a 2-position fixture.

Sequence:
1. Move to start/end pose.
2. Ensure gripper is open.
3. Move over pocket 1.
4. Move down onto pocket 1.
5. Close gripper.
6. Move back up over pocket 1.
7. Move over pocket 2.
8. Move down onto pocket 2.
9. Open gripper (release).
10. Move back up over pocket 2.
11. Return to start/end pose.

All arm motions are joint-space transits generated from IK solutions
(``/compute_ik`` + direct ``FollowJointTrajectory``), matching the rest
of this repo's current architecture (no Cartesian path planner).
"""

from __future__ import annotations

import argparse
import math
import sys
import termios
import tty
from dataclasses import dataclass
from typing import Sequence

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from so101_playground.ik_utils import (
    DEFAULT_IK_SERVICE,
    extract_joint_positions,
    solve_ik,
)
from so101_playground.pose_utils import format_pose_human, orientation_for_5dof
from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG


DEFAULT_TRANSIT_DURATION_SEC = 3.0
DEFAULT_APPROACH_DURATION_SEC = 2.0
DEFAULT_GRIPPER_DURATION_SEC = 1.2
DEFAULT_GRIPPER_OPEN_DEG = 8.0
DEFAULT_GRIPPER_CLOSED_DEG = -2.5
DEFAULT_IK_TIMEOUT_SEC = 1.0


@dataclass(frozen=True)
class PoseWaypoint:
    """Pose target in CLI-friendly units."""

    x_mm: float
    y_mm: float
    z_mm: float
    pitch_deg: float
    roll_deg: float


START_POSE_DEFAULT = PoseWaypoint(160.2, -149.6, 85.6, -83.89, 0.95)
OVER_P1_OPEN_DEFAULT = PoseWaypoint(200.7, -119.6, 42.4, -89.66, 0.03)
ON_P1_DEFAULT = PoseWaypoint(199.4, -114.6, 23.5, -93.70, -0.33)
OVER_P1_CLOSED_DEFAULT = PoseWaypoint(198.4, -115.5, 45.5, -96.13, -0.55)
OVER_P2_CLOSED_DEFAULT = PoseWaypoint(132.6, -182.9, 47.3, -92.38, -0.61)
ON_P2_DEFAULT = PoseWaypoint(129.3, -183.2, 24.6, -89.56, 0.11)

# Retreat from pocket 2 using the taught "over pocket 2" xyz, but keep the
# place-orientation pitch/roll to reduce wrist rotation right at pocket depth.
OVER_P2_OPEN_DEFAULT = PoseWaypoint(132.6, -182.9, 47.3, -89.56, 0.11)

# Arm joint waypoints (degrees) captured from the same taught states.
# These provide a robust fallback path when a pose's 5-DoF IK solve fails.
START_ARM_JOINTS_DEG = (49.13, -6.94, 3.78, 86.40, 49.75)
OVER_P1_OPEN_ARM_JOINTS_DEG = (35.07, 7.82, 4.13, 77.78, 38.23)
ON_P1_ARM_JOINTS_DEG = (34.19, 13.97, 4.22, 75.67, 34.63)
OVER_P1_CLOSED_ARM_JOINTS_DEG = (34.54, 15.21, -6.68, 87.89, 36.21)
OVER_P2_CLOSED_ARM_JOINTS_DEG = (60.82, 12.83, -4.66, 84.73, 65.21)
ON_P2_ARM_JOINTS_DEG = (61.70, 9.76, 9.23, 70.49, 64.16)
OVER_P2_OPEN_ARM_JOINTS_DEG = OVER_P2_CLOSED_ARM_JOINTS_DEG


def _waypoint_defaults(waypoint: PoseWaypoint) -> list[float]:
    return [
        waypoint.x_mm,
        waypoint.y_mm,
        waypoint.z_mm,
        waypoint.pitch_deg,
        waypoint.roll_deg,
    ]


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="so101_pick_place_fixture",
        description=(
            "Run a fixed pick-and-place cycle for the two-pocket fixture using "
            "IK + direct FollowJointTrajectory joint-space transits."
        ),
    )

    parser.add_argument(
        "--start-pose",
        nargs=5,
        type=float,
        default=_waypoint_defaults(START_POSE_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help=(
            "Start/end pose as X Y Z PITCH ROLL (mm, mm, mm, deg, deg). "
            "Default is the taught start/end pose."
        ),
    )
    parser.add_argument(
        "--over-p1-open",
        nargs=5,
        type=float,
        default=_waypoint_defaults(OVER_P1_OPEN_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Pose over pocket 1 before descend (default from taught data).",
    )
    parser.add_argument(
        "--on-p1",
        nargs=5,
        type=float,
        default=_waypoint_defaults(ON_P1_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Pick pose on pocket 1 (default from taught data).",
    )
    parser.add_argument(
        "--over-p1-closed",
        nargs=5,
        type=float,
        default=_waypoint_defaults(OVER_P1_CLOSED_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Retreat pose over pocket 1 after grasp (default from taught data).",
    )
    parser.add_argument(
        "--over-p2-closed",
        nargs=5,
        type=float,
        default=_waypoint_defaults(OVER_P2_CLOSED_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Transit pose over pocket 2 while carrying the block.",
    )
    parser.add_argument(
        "--on-p2",
        nargs=5,
        type=float,
        default=_waypoint_defaults(ON_P2_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Place pose on pocket 2 (default from taught data).",
    )
    parser.add_argument(
        "--over-p2-open",
        nargs=5,
        type=float,
        default=_waypoint_defaults(OVER_P2_OPEN_DEFAULT),
        metavar=("X_MM", "Y_MM", "Z_MM", "PITCH_DEG", "ROLL_DEG"),
        help="Retreat pose over pocket 2 after release.",
    )

    parser.add_argument(
        "--gripper-open-deg",
        type=float,
        default=DEFAULT_GRIPPER_OPEN_DEG,
        metavar="DEG",
        help=(
            "Gripper angle used before pick and for release. "
            f"Default: {DEFAULT_GRIPPER_OPEN_DEG:.2f}."
        ),
    )
    parser.add_argument(
        "--gripper-closed-deg",
        type=float,
        default=DEFAULT_GRIPPER_CLOSED_DEG,
        metavar="DEG",
        help=(
            "Gripper angle used for grasp on pocket 1. "
            f"Default: {DEFAULT_GRIPPER_CLOSED_DEG:.2f}."
        ),
    )
    parser.add_argument(
        "--skip-open-at-start",
        action="store_true",
        help=(
            "Do not force gripper-open immediately after moving to start pose. "
            "By default the command opens first for deterministic pickup."
        ),
    )
    parser.add_argument(
        "--pause-between-steps",
        action="store_true",
        help=(
            "Pause before each step after step 1 and wait for SPACE. "
            "Ctrl-C cancels. Requires an interactive TTY."
        ),
    )

    parser.add_argument(
        "--transit-duration",
        type=float,
        default=DEFAULT_TRANSIT_DURATION_SEC,
        metavar="SEC",
        help=(
            "Duration for horizontal/transit arm moves. "
            f"Default: {DEFAULT_TRANSIT_DURATION_SEC:.1f}."
        ),
    )
    parser.add_argument(
        "--approach-duration",
        type=float,
        default=DEFAULT_APPROACH_DURATION_SEC,
        metavar="SEC",
        help=(
            "Duration for descend/retract arm moves. "
            f"Default: {DEFAULT_APPROACH_DURATION_SEC:.1f}."
        ),
    )
    parser.add_argument(
        "--gripper-duration",
        type=float,
        default=DEFAULT_GRIPPER_DURATION_SEC,
        metavar="SEC",
        help=(
            "Duration for gripper open/close moves. "
            f"Default: {DEFAULT_GRIPPER_DURATION_SEC:.1f}."
        ),
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help=(
            "Solve and log IK for each arm step, but do not send trajectories "
            "or gripper commands."
        ),
    )
    parser.add_argument(
        "--ik-timeout",
        type=float,
        default=DEFAULT_IK_TIMEOUT_SEC,
        metavar="SEC",
        help=(
            "Timeout for each IK request. "
            f"Default: {DEFAULT_IK_TIMEOUT_SEC:.2f}."
        ),
    )
    parser.add_argument(
        "--no-joint-fallback",
        action="store_true",
        help=(
            "Disable fallback to taught arm joint waypoints when IK fails. "
            "By default, fallback is enabled for robustness."
        ),
    )
    return parser.parse_args(argv)


def _parse_waypoint(raw: Sequence[float]) -> PoseWaypoint:
    return PoseWaypoint(
        x_mm=float(raw[0]),
        y_mm=float(raw[1]),
        z_mm=float(raw[2]),
        pitch_deg=float(raw[3]),
        roll_deg=float(raw[4]),
    )


def _wait_for_space(prompt: str) -> None:
    """Block until the user presses SPACE in a TTY."""
    if not sys.stdin.isatty():
        raise RuntimeError("--pause-between-steps requires an interactive TTY on stdin.")
    print(prompt, flush=True)
    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    ignored_key_hint_printed = False
    try:
        tty.setraw(fd)
        while True:
            key = sys.stdin.read(1)
            if key == " ":
                print("", flush=True)
                return
            if key in ("\x03", "\x04"):
                raise KeyboardInterrupt
            if not ignored_key_hint_printed:
                print("\n(Waiting for SPACE. Ctrl-C cancels.)", flush=True)
                ignored_key_hint_printed = True
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original_settings)


def _maybe_pause_between_steps(step_label: str, enabled: bool) -> None:
    if not enabled:
        return
    _wait_for_space(f"{step_label}: press SPACE to continue ...")


def _build_pose(waypoint: PoseWaypoint) -> tuple[Pose, float]:
    x_m = waypoint.x_mm / 1000.0
    y_m = waypoint.y_mm / 1000.0
    z_m = waypoint.z_mm / 1000.0
    orientation, auto_yaw_rad = orientation_for_5dof(
        x_m=x_m,
        y_m=y_m,
        pitch_rad=math.radians(waypoint.pitch_deg),
        roll_rad=math.radians(waypoint.roll_deg),
    )
    pose = Pose()
    pose.position.x = x_m
    pose.position.y = y_m
    pose.position.z = z_m
    pose.orientation = orientation
    return pose, auto_yaw_rad


def _solve_arm_ik(
    node: Node,
    waypoint: PoseWaypoint,
    ik_timeout_sec: float,
) -> list[float]:
    moveit = CONFIG.moveit
    pose, auto_yaw_rad = _build_pose(waypoint)
    log = node.get_logger()
    log.info(
        "Target pose: "
        f"xyz=({waypoint.x_mm:+.1f}, {waypoint.y_mm:+.1f}, {waypoint.z_mm:+.1f}) mm, "
        f"pitch={waypoint.pitch_deg:+.2f} deg, roll={waypoint.roll_deg:+.2f} deg, "
        f"auto_yaw={math.degrees(auto_yaw_rad):+.2f} deg"
    )
    log.info(f"Converted pose: {format_pose_human(pose)}")

    ik_code, ik_name, solution = solve_ik(
        node, moveit, moveit.base_frame, pose, timeout_sec=ik_timeout_sec
    )
    if solution is None:
        raise RuntimeError(
            f"IK failed ({ik_name}, code={ik_code}) for waypoint "
            f"xyz=({waypoint.x_mm:.1f}, {waypoint.y_mm:.1f}, {waypoint.z_mm:.1f}) mm, "
            f"pitch={waypoint.pitch_deg:.2f} deg, roll={waypoint.roll_deg:.2f} deg."
        )
    return extract_joint_positions(solution, CONFIG.arm.commanded_joint_names)


def _execute_arm_move(
    node: Node,
    arm: JointTrajectoryInterface | None,
    waypoint: PoseWaypoint,
    fallback_joints_deg: Sequence[float] | None,
    duration_sec: float,
    label: str,
    dry_run: bool,
    ik_timeout_sec: float,
    allow_joint_fallback: bool,
) -> None:
    log = node.get_logger()
    log.info(f"{label}: solving IK for arm move ...")
    try:
        joint_targets_rad = _solve_arm_ik(node, waypoint, ik_timeout_sec)
    except RuntimeError as exc:
        if not allow_joint_fallback or fallback_joints_deg is None:
            raise
        log.warn(f"{label}: {exc}")
        log.warn(
            f"{label}: falling back to taught arm joints (deg): "
            f"{', '.join(f'{d:+.2f}' for d in fallback_joints_deg)}"
        )
        joint_targets_rad = [math.radians(d) for d in fallback_joints_deg]

    log.info(f"{label}: IK joint targets:")
    for name, position in zip(CONFIG.arm.commanded_joint_names, joint_targets_rad):
        log.info(
            f"  joint {name}: {math.degrees(position):+8.2f} deg ({position:+8.4f} rad)"
        )

    if dry_run:
        log.info(f"{label}: --dry-run, skipping arm dispatch.")
        return

    assert arm is not None
    arm.wait_for_joint_state(timeout_sec=2.0)
    result = arm.send_positions(joint_targets_rad, duration_sec=duration_sec)
    error_code = int(result.error_code)
    if error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        raise RuntimeError(
            f"{label}: arm move failed (FollowJointTrajectory.error_code={error_code})."
        )
    log.info(f"{label}: arm move succeeded.")


def _execute_gripper_move(
    node: Node,
    gripper: JointTrajectoryInterface | None,
    deg: float,
    duration_sec: float,
    label: str,
    dry_run: bool,
) -> None:
    log = node.get_logger()
    target_rad = math.radians(deg)
    log.info(
        f"{label}: gripper target {deg:+.2f} deg ({target_rad:+.4f} rad), "
        f"duration={duration_sec:.2f}s"
    )
    if dry_run:
        log.info(f"{label}: --dry-run, skipping gripper dispatch.")
        return

    assert gripper is not None
    gripper.wait_for_joint_state(timeout_sec=2.0)
    result = gripper.send_positions([target_rad], duration_sec=duration_sec)
    error_code = int(result.error_code)
    if error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        raise RuntimeError(
            f"{label}: gripper move failed (FollowJointTrajectory.error_code={error_code})."
        )
    log.info(f"{label}: gripper move succeeded.")


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_pick_place_fixture")
    log = node.get_logger()
    moveit = CONFIG.moveit

    start_pose = _parse_waypoint(args.start_pose)
    over_p1_open = _parse_waypoint(args.over_p1_open)
    on_p1 = _parse_waypoint(args.on_p1)
    over_p1_closed = _parse_waypoint(args.over_p1_closed)
    over_p2_closed = _parse_waypoint(args.over_p2_closed)
    on_p2 = _parse_waypoint(args.on_p2)
    over_p2_open = _parse_waypoint(args.over_p2_open)

    log.info(
        f"ik_service='{DEFAULT_IK_SERVICE}', "
        f"arm_action='{CONFIG.arm.action_name}', "
        f"gripper_action='{CONFIG.gripper.action_name}', "
        f"group='{moveit.planning_group}', "
        f"base_frame='{moveit.base_frame}', "
        f"end_effector='{moveit.end_effector_link}', "
        f"dry_run={args.dry_run}, "
        f"pause_between_steps={args.pause_between_steps}, "
        f"ik_timeout={args.ik_timeout:.2f}s, "
        f"joint_fallback_enabled={not args.no_joint_fallback}"
    )

    arm: JointTrajectoryInterface | None = None
    gripper: JointTrajectoryInterface | None = None
    if not args.dry_run:
        arm = JointTrajectoryInterface(node, CONFIG.arm, CONFIG.joint_states_topic)
        gripper = JointTrajectoryInterface(node, CONFIG.gripper, CONFIG.joint_states_topic)

        log.info(f"Waiting for joint state on '{CONFIG.joint_states_topic}' ...")
        arm.wait_for_joint_state(timeout_sec=10.0)
        gripper.wait_for_joint_state(timeout_sec=10.0)
        log.info(f"Waiting for action server '{CONFIG.arm.action_name}' ...")
        arm.wait_for_action_server(timeout_sec=10.0)
        log.info(f"Waiting for action server '{CONFIG.gripper.action_name}' ...")
        gripper.wait_for_action_server(timeout_sec=10.0)

    exit_code = 0
    try:
        _execute_arm_move(
            node,
            arm,
            start_pose,
            START_ARM_JOINTS_DEG,
            args.transit_duration,
            "Step 1/11: move to start/end pose",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        if not args.skip_open_at_start:
            _maybe_pause_between_steps(
                "Step 2/11: open gripper for pickup", args.pause_between_steps
            )
            _execute_gripper_move(
                node,
                gripper,
                args.gripper_open_deg,
                args.gripper_duration,
                "Step 2/11: open gripper for pickup",
                args.dry_run,
            )
        else:
            log.info("Step 2/11: skipped opening gripper at start (--skip-open-at-start).")

        _maybe_pause_between_steps("Step 3/11: move over pocket 1", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            over_p1_open,
            OVER_P1_OPEN_ARM_JOINTS_DEG,
            args.transit_duration,
            "Step 3/11: move over pocket 1",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps("Step 4/11: move onto pocket 1", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            on_p1,
            ON_P1_ARM_JOINTS_DEG,
            args.approach_duration,
            "Step 4/11: move onto pocket 1",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps(
            "Step 5/11: close gripper to grasp block", args.pause_between_steps
        )
        _execute_gripper_move(
            node,
            gripper,
            args.gripper_closed_deg,
            args.gripper_duration,
            "Step 5/11: close gripper to grasp block",
            args.dry_run,
        )
        _maybe_pause_between_steps("Step 6/11: retreat over pocket 1", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            over_p1_closed,
            OVER_P1_CLOSED_ARM_JOINTS_DEG,
            args.approach_duration,
            "Step 6/11: retreat over pocket 1",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps("Step 7/11: move over pocket 2", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            over_p2_closed,
            OVER_P2_CLOSED_ARM_JOINTS_DEG,
            args.transit_duration,
            "Step 7/11: move over pocket 2",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps("Step 8/11: move onto pocket 2", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            on_p2,
            ON_P2_ARM_JOINTS_DEG,
            args.approach_duration,
            "Step 8/11: move onto pocket 2",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps(
            "Step 9/11: open gripper to release block", args.pause_between_steps
        )
        _execute_gripper_move(
            node,
            gripper,
            args.gripper_open_deg,
            args.gripper_duration,
            "Step 9/11: open gripper to release block",
            args.dry_run,
        )
        _maybe_pause_between_steps("Step 10/11: retreat over pocket 2", args.pause_between_steps)
        _execute_arm_move(
            node,
            arm,
            over_p2_open,
            OVER_P2_OPEN_ARM_JOINTS_DEG,
            args.approach_duration,
            "Step 10/11: retreat over pocket 2",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        _maybe_pause_between_steps(
            "Step 11/11: return to start/end pose", args.pause_between_steps
        )
        _execute_arm_move(
            node,
            arm,
            start_pose,
            START_ARM_JOINTS_DEG,
            args.transit_duration,
            "Step 11/11: return to start/end pose",
            args.dry_run,
            args.ik_timeout,
            not args.no_joint_fallback,
        )
        log.info("Pick-and-place sequence completed.")
    except Exception as exc:
        log.error(str(exc))
        exit_code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
