"""First-milestone demo: command per-joint targets to the arm and gripper.

Run (after sourcing the workspace and with the follower bringup up; see
:mod:`so101_playground.targets` for the required launch invocation)::

    # default: arm joints -> 10 deg, gripper -> 20 deg
    ros2 run so101_playground so101_move_arm_demo

    # explicit per-joint targets in degrees (five for the arm, one for
    # the gripper)
    ros2 run so101_playground so101_move_arm_demo \\
        --arm 10 -5 30 0 45 --gripper 25

Talks directly to the follower's
``/follower/trajectory_controller/follow_joint_trajectory`` action --
no MoveIt, no RViz. The two logical groups are commanded sequentially
(arm first, then gripper) -- keeping it simple before any concurrency
abstractions.

The arm and gripper share one ``trajectory_controller``;
``JointTrajectoryInterface`` fans each goal out to all six joints
automatically, holding the un-commanded joints at their current
measured positions.

Targets are **absolute** joint positions; the arm starts moving from
wherever it currently is, so unreachable or unsafe targets will move
the arm toward something unsafe. Pick targets that make sense from the
current pose.
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Sequence

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG


DEFAULT_ARM_TARGET_DEG = 10.0
DEFAULT_GRIPPER_TARGET_DEG = 20.0
ARM_MOVE_DURATION_SEC = 3.0
GRIPPER_MOVE_DURATION_SEC = 1.5


def _format_positions(names: tuple[str, ...], positions: Sequence[float]) -> str:
    return ", ".join(
        f"{n}={math.degrees(p):+.2f}deg ({p:+.4f}rad)"
        for n, p in zip(names, positions)
    )


def _parse_args(argv: list[str]) -> argparse.Namespace:
    arm_names = CONFIG.arm.commanded_joint_names
    gripper_names = CONFIG.gripper.commanded_joint_names
    parser = argparse.ArgumentParser(
        prog="so101_move_arm_demo",
        description="Command absolute per-joint targets to the SO-101 arm and gripper.",
    )
    parser.add_argument(
        "--arm",
        nargs=len(arm_names),
        type=float,
        default=[DEFAULT_ARM_TARGET_DEG] * len(arm_names),
        metavar=tuple(arm_names),
        help=(
            f"{len(arm_names)} absolute joint targets in degrees, "
            f"in joint order {arm_names}. "
            f"Default: {DEFAULT_ARM_TARGET_DEG} per joint."
        ),
    )
    parser.add_argument(
        "--gripper",
        nargs=len(gripper_names),
        type=float,
        default=[DEFAULT_GRIPPER_TARGET_DEG] * len(gripper_names),
        metavar=tuple(gripper_names),
        help=(
            f"{len(gripper_names)} absolute gripper target(s) in degrees, "
            f"in joint order {gripper_names}. "
            f"Default: {DEFAULT_GRIPPER_TARGET_DEG} per joint."
        ),
    )
    return parser.parse_args(argv)


def _move_to_targets(
    interface: JointTrajectoryInterface,
    targets_deg: Sequence[float],
    duration_sec: float,
    label: str,
    log,
) -> None:
    """Send the given absolute targets (one per commanded joint) to ``interface``."""
    log.info(f"Waiting for {label} action server '{interface.action_name}' ...")
    interface.wait_for_action_server(timeout_sec=10.0)

    targets_rad = [math.radians(d) for d in targets_deg]
    log.info(
        f"Commanding {label} to "
        f"{_format_positions(interface.joint_names, targets_rad)} "
        f"over {duration_sec:.1f}s"
    )
    result = interface.send_positions(targets_rad, duration_sec=duration_sec)
    log.info(f"{label} FollowJointTrajectory finished with error_code={result.error_code}")

    final = interface.latest_snapshot()
    if final is not None:
        log.info(f"Final {label} state: {_format_positions(final.names, final.positions)}")


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_move_arm_demo")
    log = node.get_logger()
    log.info(
        f"joint_states='{CONFIG.joint_states_topic}', "
        f"arm action='{CONFIG.arm.action_name}', "
        f"gripper action='{CONFIG.gripper.action_name}', "
        f"shared_controller={CONFIG.shares_controller}"
    )

    arm = JointTrajectoryInterface(node, CONFIG.arm, CONFIG.joint_states_topic)
    gripper = JointTrajectoryInterface(node, CONFIG.gripper, CONFIG.joint_states_topic)

    log.info(f"Waiting for {CONFIG.joint_states_topic} ...")
    arm_snapshot = arm.wait_for_joint_state(timeout_sec=10.0)
    log.info(
        f"Current arm state:     "
        f"{_format_positions(arm_snapshot.names, arm_snapshot.positions)}"
    )
    gripper_snapshot = gripper.wait_for_joint_state(timeout_sec=10.0)
    log.info(
        f"Current gripper state: "
        f"{_format_positions(gripper_snapshot.names, gripper_snapshot.positions)}"
    )

    _move_to_targets(arm, args.arm, ARM_MOVE_DURATION_SEC, "arm", log)
    _move_to_targets(gripper, args.gripper, GRIPPER_MOVE_DURATION_SEC, "gripper", log)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
