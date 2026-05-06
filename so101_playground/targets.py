"""Single source of truth for the SO-101 ROS interface (real arm only).

The package targets the physical follower brought up by
``so101-ros-physical-ai``. There is no sim variant and no runtime
selector — every entry point imports :data:`CONFIG` directly.

Bringup expected (one terminal each)::

    ros2 launch so101_bringup follower.launch.py \\
        arm_controller:=trajectory_controller
    ros2 launch so101_moveit_config move_group.launch.py
    ros2 run tf2_ros static_transform_publisher \\
        --frame-id world --child-frame-id base_link

The static ``world → base_link`` TF backs the SRDF's virtual joint and
is required for ``/compute_ik`` to return solutions; the vendor's own
``moveit_py_test.launch.py`` does the same thing.

The dataclasses below are kept (rather than inlined) because they make
the intent of each value explicit at every callsite — ``MoveItConfig``
in particular distinguishes "the link IK is computed for" from "the
frame TF poses are expressed in" and avoids the stringly-typed mistake
of passing one where the other is meant.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class MoveItConfig:
    """MoveIt wiring for pose-goal planning.

    All fields are taken straight from
    ``so101_moveit_config/config/so101_arm.srdf`` and the URDF chain.

    * ``move_action_name`` — action server exposed by ``move_group`` for
      plan + execute (``MoveGroup`` action type). Currently only the
      ``/compute_ik`` service is consumed; the action name is recorded
      here for future motion-primitive layers.
    * ``planning_group`` — group name in the SRDF.
    * ``end_effector_link`` — link the EE pose is read/commanded on.
      ``gripper_frame_link`` is the SRDF's tip link for the
      ``manipulator`` group; ``so101_playground.pose_utils`` is written
      around its native axis convention (+X = approach, +Z = radial-out
      at the home pose).
    * ``base_frame`` — frame poses are expressed in.
    """

    move_action_name: str
    planning_group: str
    end_effector_link: str
    base_frame: str


@dataclass(frozen=True)
class JointGroupConfig:
    """One logical joint group (arm or gripper) on one controller.

    ``commanded_joint_names`` is what the caller intends to set; it is a
    subset (in order) of ``controller_joint_names``, which is the full
    joint list the underlying ``joint_trajectory_controller`` expects in
    every goal. When the two are equal there is no fan-in to do.
    """

    commanded_joint_names: tuple[str, ...]
    controller_joint_names: tuple[str, ...]
    action_name: str

    def __post_init__(self) -> None:
        commanded = set(self.commanded_joint_names)
        controller = set(self.controller_joint_names)
        if not commanded.issubset(controller):
            extra = sorted(commanded - controller)
            raise ValueError(
                f"commanded_joint_names {extra} are not a subset of "
                f"controller_joint_names {self.controller_joint_names}"
            )


@dataclass(frozen=True)
class RobotTargetConfig:
    """All wiring needed by ``robot_interface`` and the entry-point scripts."""

    name: str
    arm: JointGroupConfig
    gripper: JointGroupConfig
    joint_states_topic: str
    moveit: Optional[MoveItConfig] = None

    @property
    def shares_controller(self) -> bool:
        """True when the arm and gripper are driven by one controller."""
        return self.arm.action_name == self.gripper.action_name


# so101_bringup/follower.launch.py with the default
# follower_controllers.yaml — a single 6-joint trajectory_controller in
# the `follower` namespace. Launch with:
#
#   ros2 launch so101_bringup follower.launch.py \
#       arm_controller:=trajectory_controller
#
# The default `forward_controller` does NOT expose FollowJointTrajectory
# and is not compatible with this package.
_NAMESPACE = "/follower"
_ALL_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
_TRAJECTORY_ACTION = f"{_NAMESPACE}/trajectory_controller/follow_joint_trajectory"

CONFIG = RobotTargetConfig(
    name="so101_real",
    arm=JointGroupConfig(
        commanded_joint_names=_ALL_JOINTS[:5],
        controller_joint_names=_ALL_JOINTS,
        action_name=_TRAJECTORY_ACTION,
    ),
    gripper=JointGroupConfig(
        commanded_joint_names=_ALL_JOINTS[5:],
        controller_joint_names=_ALL_JOINTS,
        action_name=_TRAJECTORY_ACTION,
    ),
    joint_states_topic=f"{_NAMESPACE}/joint_states",
    # so101_moveit_config/launch/move_group.launch.py runs move_group in
    # the root namespace with /follower/joint_states remapped in.
    # Group/EE/base values come from
    # so101_moveit_config/config/so101_arm.srdf.
    moveit=MoveItConfig(
        move_action_name="/move_action",
        planning_group="manipulator",
        end_effector_link="gripper_frame_link",
        base_frame="base_link",
    ),
)
