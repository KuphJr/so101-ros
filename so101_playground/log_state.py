"""Log the current arm and gripper joint positions, and the EE pose, then exit.

Run (after sourcing the workspace and with the follower bringup +
``so101_moveit_config/move_group.launch.py`` up; see
:mod:`so101_playground.targets`)::

    ros2 run so101_playground so101_log_state

Reads a single ``joint_states`` message and prints the arm and gripper
joints in degrees + radians. Then looks up the end-effector pose
(``gripper_frame_link`` in ``base_link``) via TF and prints it as
millimeters + roll/pitch/yaw degrees + raw quaternion -- the same
format ``so101_move_to_pose`` accepts as input, so the output can be
perturbed and fed straight back into a pose goal.

Right after the EE pose line, ``so101_log_state`` also prints a
ready-to-paste ``so101_move_to_pose`` invocation that should reproduce
the **current** EE pose (a no-op move). It's computed by inverting the
orientation builder in ``so101_move_to_pose``: given the current EE
quaternion, it solves for the ``(pitch, roll)`` that the builder would
consume to produce the same orientation, with base yaw implicit in the
current xy. The line also reports an *orientation residual* in degrees:
the angular gap between the current EE orientation and the closest
orientation the builder can produce.

Does not move the robot.
"""

from __future__ import annotations

import math
from typing import Sequence

import rclpy
from rclpy.node import Node

from so101_playground.pose_utils import (
    decompose_pose_to_5dof_args,
    format_pose_human,
    lookup_ee_pose,
)
from so101_playground.robot_interface import JointTrajectoryInterface
from so101_playground.targets import CONFIG

# Beyond this much angular gap between the current EE orientation and the
# closest in-family orientation, the printed CLI is not actually a no-op
# -- it would move the gripper to a different orientation. Surface a
# warning so users don't paste blindly. ~3 deg is a generous tolerance
# given the small URDF chain wobble we measured (~2 deg at home).
NOOP_RESIDUAL_WARN_DEG = 3.0


def _log_positions(
    log,
    label: str,
    names: tuple[str, ...],
    positions: Sequence[float],
) -> None:
    log.info(f"{label} ({len(names)} joints):")
    for name, position in zip(names, positions):
        log.info(f"  joint {name}: {math.degrees(position):+8.2f} deg ({position:+8.4f} rad)")


def log_current_state(node: Node) -> None:
    """Log arm/gripper joint states and current EE pose for ``node``."""
    log = node.get_logger()
    log.info(
        f"joint_states='{CONFIG.joint_states_topic}', "
        f"arm action='{CONFIG.arm.action_name}', "
        f"gripper action='{CONFIG.gripper.action_name}'"
    )

    # Action clients are not strictly needed here, but reusing the same
    # interface keeps joint-name filtering and joint_states handling in
    # one place.
    arm = JointTrajectoryInterface(node, CONFIG.arm, CONFIG.joint_states_topic)
    gripper = JointTrajectoryInterface(node, CONFIG.gripper, CONFIG.joint_states_topic)

    log.info(f"Waiting for {CONFIG.joint_states_topic} ...")
    arm_snapshot = arm.wait_for_joint_state(timeout_sec=10.0)
    gripper_snapshot = gripper.wait_for_joint_state(timeout_sec=10.0)

    _log_positions(log, "Arm", arm_snapshot.names, arm_snapshot.positions)
    _log_positions(log, "Gripper", gripper_snapshot.names, gripper_snapshot.positions)

    # MoveIt is required to run alongside the bringup, so ``moveit`` is
    # always populated. Keep the explicit ``is None`` guard out: if the
    # config drifted away from real, callers should see the AttributeError.
    moveit = CONFIG.moveit
    log.info(
        f"Looking up '{moveit.end_effector_link}' pose in "
        f"'{moveit.base_frame}' via TF ..."
    )
    ee_pose = lookup_ee_pose(node, moveit.base_frame, moveit.end_effector_link)
    if ee_pose is None:
        log.warn(
            f"Could not look up '{moveit.end_effector_link}' pose in "
            f"'{moveit.base_frame}' via TF within 5s. Is "
            "robot_state_publisher running?"
        )
    else:
        log.info(
            f"EE pose ({moveit.end_effector_link} in {moveit.base_frame}): "
            f"{format_pose_human(ee_pose)}"
        )

        xyz_mm, pitch_deg, roll_deg, residual_deg = decompose_pose_to_5dof_args(
            ee_pose
        )
        cli = (
            "ros2 run so101_playground so101_move_to_pose "
            f"--xyz {xyz_mm[0]:.1f} {xyz_mm[1]:.1f} {xyz_mm[2]:.1f} "
            f"--pitch {pitch_deg:.2f} --roll {roll_deg:.2f}"
        )
        log.info(f"Equivalent so101_move_to_pose CLI (no-op):\n  {cli}")
        if residual_deg <= NOOP_RESIDUAL_WARN_DEG:
            log.info(
                f"Orientation residual vs current pose: {residual_deg:.3f} deg "
                f"(<= {NOOP_RESIDUAL_WARN_DEG:.1f} deg, treat as a true no-op)."
            )
        else:
            log.warn(
                f"Orientation residual vs current pose: {residual_deg:.3f} deg "
                f"(> {NOOP_RESIDUAL_WARN_DEG:.1f} deg). The current EE "
                "orientation is outside the in-family manifold "
                "Rz(atan2(y,x))*Ry(90-pitch)*Rx(roll) that "
                "so101_move_to_pose can produce, so the printed CLI is the "
                "*closest* in-family pose, not an exact no-op. The arm is "
                "probably in a configuration the 5-DoF kinematics couldn't "
                "have reached from a builder-generated CLI -- e.g. driven "
                "directly via per-joint commands."
            )

def main() -> None:
    rclpy.init()
    node = Node("so101_log_state")
    log_current_state(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
