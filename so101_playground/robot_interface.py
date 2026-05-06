"""Thin ROS 2 interface to one ``joint_trajectory_controller`` instance.

Wraps two things per controller:
  * A subscription to the active target's ``joint_states`` topic so callers
    can read the latest state (and so the interface can fill in joints it
    isn't commanding when the controller is shared).
  * A ``FollowJointTrajectory`` action client for that controller.

Per-target wiring (joint names, topics, action names, whether the arm and
gripper share one controller) lives in :mod:`so101_playground.targets`.
This module stays generic over the target — instantiate
:class:`JointTrajectoryInterface` once per controller / logical group.

This intentionally does no motion planning, no smoothing, and no MoveIt --
it talks straight to the controller. Higher-level motion primitives belong
in a separate module once a third use case appears.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from so101_playground.targets import JointGroupConfig


@dataclass(frozen=True)
class JointStateSnapshot:
    """Latest known joint state, filtered to a requested set of joints."""

    names: tuple[str, ...]
    positions: tuple[float, ...]


class JointTrajectoryInterface:
    """Minimal helper around a ROS 2 ``Node`` for one ``joint_trajectory_controller``.

    Used for both the arm and the gripper -- on the SO-101 follower they
    happen to share a single ``trajectory_controller`` over all six
    joints, but the helper is generic over the ``commanded`` vs
    ``controller`` joint split. When ``commanded_joint_names`` is a
    strict subset of ``controller_joint_names``, ``send_positions``
    fills the un-commanded joints with their current measured positions
    so the goal still satisfies ``allow_partial_joints_goal: false``.

    The caller owns the ``Node``; this class just attaches a subscription
    and an action client to it, keeping lifecycle and executor management
    in one place.
    """

    def __init__(
        self,
        node: Node,
        group: JointGroupConfig,
        joint_states_topic: str,
    ) -> None:
        self._node = node
        self._group = group
        self._joint_states_topic = joint_states_topic
        self._latest_state: Optional[JointState] = None

        self._joint_state_sub = node.create_subscription(
            JointState,
            joint_states_topic,
            self._on_joint_state,
            10,
        )
        self._action_client = ActionClient(node, FollowJointTrajectory, group.action_name)

    @property
    def joint_names(self) -> tuple[str, ...]:
        """The joints this interface is responsible for *commanding*."""
        return self._group.commanded_joint_names

    @property
    def controller_joint_names(self) -> tuple[str, ...]:
        """All joints the underlying controller expects in every goal."""
        return self._group.controller_joint_names

    @property
    def action_name(self) -> str:
        return self._group.action_name

    @property
    def joint_states_topic(self) -> str:
        return self._joint_states_topic

    def _on_joint_state(self, msg: JointState) -> None:
        self._latest_state = msg

    def wait_for_joint_state(self, timeout_sec: float = 5.0) -> JointStateSnapshot:
        """Spin until at least one joint_states message has arrived."""
        deadline = self._node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while rclpy.ok() and self._latest_state is None:
            rclpy.spin_once(self._node, timeout_sec=0.1)
            if self._node.get_clock().now().nanoseconds > deadline:
                raise TimeoutError(
                    f"No '{self._joint_states_topic}' message received "
                    f"within {timeout_sec:.1f}s"
                )
        return self._snapshot(
            self._latest_state,  # type: ignore[arg-type]
            self._group.commanded_joint_names,
        )

    def latest_snapshot(self) -> Optional[JointStateSnapshot]:
        if self._latest_state is None:
            return None
        return self._snapshot(self._latest_state, self._group.commanded_joint_names)

    def _snapshot(
        self,
        msg: JointState,
        names: Sequence[str],
    ) -> JointStateSnapshot:
        # Filter to the requested joints, preserving the requested order.
        index = {name: i for i, name in enumerate(msg.name)}
        positions: list[float] = []
        for name in names:
            if name not in index:
                raise KeyError(
                    f"Joint '{name}' not present on '{self._joint_states_topic}' "
                    f"(saw {list(msg.name)})"
                )
            positions.append(float(msg.position[index[name]]))
        return JointStateSnapshot(
            names=tuple(names),
            positions=tuple(positions),
        )

    def wait_for_action_server(self, timeout_sec: float = 5.0) -> None:
        if not self._action_client.wait_for_server(timeout_sec=timeout_sec):
            raise TimeoutError(
                f"Action server '{self._group.action_name}' not available "
                f"within {timeout_sec:.1f}s"
            )

    def send_positions(
        self,
        positions_rad: Sequence[float],
        duration_sec: float = 3.0,
    ) -> FollowJointTrajectory.Result:
        """Command an absolute joint configuration over ``duration_sec`` seconds.

        ``positions_rad`` must be one value per *commanded* joint, in
        ``self.joint_names`` order, in radians. When the controller
        expects a superset of joints (real robot, single shared
        ``trajectory_controller``), the missing joints are filled with
        their current measured positions so the controller's
        ``allow_partial_joints_goal: false`` still accepts the goal.

        Blocks until the controller reports a result.
        """
        commanded = self._group.commanded_joint_names
        if len(positions_rad) != len(commanded):
            raise ValueError(
                f"Expected {len(commanded)} joint targets "
                f"for {commanded}, got {len(positions_rad)}"
            )

        full_names, full_positions = self._build_full_trajectory_point(
            commanded, positions_rad
        )

        point = JointTrajectoryPoint()
        point.positions = full_positions
        secs = int(duration_sec)
        nsecs = int((duration_sec - secs) * 1e9)
        point.time_from_start = Duration(sec=secs, nanosec=nsecs)

        traj = JointTrajectory()
        traj.joint_names = list(full_names)
        traj.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        send_future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self._node, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(
                f"FollowJointTrajectory goal was rejected by '{self._group.action_name}'"
            )

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self._node, result_future)
        return result_future.result().result

    def _build_full_trajectory_point(
        self,
        commanded: Sequence[str],
        positions_rad: Sequence[float],
    ) -> tuple[tuple[str, ...], list[float]]:
        """Return (joint_names, positions) covering the controller's full joint list.

        Fast path: if the caller is already commanding every joint the
        controller owns, return as-is. Otherwise fill the un-commanded
        joints with their latest measured positions.
        """
        controller = self._group.controller_joint_names
        if tuple(commanded) == controller:
            return controller, [float(p) for p in positions_rad]

        commanded_map = dict(zip(commanded, positions_rad))
        latest = self._latest_state
        if latest is None:
            raise RuntimeError(
                f"Cannot build full trajectory for shared controller "
                f"'{self._group.action_name}': no '{self._joint_states_topic}' "
                f"message received yet. Call wait_for_joint_state() first."
            )

        latest_index = {name: i for i, name in enumerate(latest.name)}
        full_positions: list[float] = []
        for name in controller:
            if name in commanded_map:
                full_positions.append(float(commanded_map[name]))
                continue
            if name not in latest_index:
                raise KeyError(
                    f"Joint '{name}' required by controller "
                    f"'{self._group.action_name}' but missing from "
                    f"'{self._joint_states_topic}' (saw {list(latest.name)})"
                )
            full_positions.append(float(latest.position[latest_index[name]]))
        return controller, full_positions
