"""MoveIt ``/compute_ik`` client plumbing shared across pose-goal entry points.

Thin service-call wrappers around ``moveit_msgs/srv/GetPositionIK`` plus
a couple of result helpers. Kept separate from :mod:`pose_utils` (which
is pure TF + math, no ROS service calls) and from :mod:`robot_interface`
(which talks to controllers, not MoveIt).
"""

from __future__ import annotations

from typing import Sequence

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK
from rclpy.node import Node
from sensor_msgs.msg import JointState

from so101_playground.targets import MoveItConfig


DEFAULT_IK_SERVICE = "/compute_ik"
DEFAULT_IK_TIMEOUT_SEC = 0.5


# Built once and reused — maps every ``MoveItErrorCodes`` integer to its
# symbolic name so IK failures log "NO_IK_SOLUTION" instead of "-31".
MOVEIT_ERROR_CODE_NAMES: dict[int, str] = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper()
    and not name.startswith("_")
    and isinstance(getattr(MoveItErrorCodes, name), int)
}


def moveit_error_name(value: int) -> str:
    """Return the symbolic ``MoveItErrorCodes`` name for ``value``.

    Falls back to ``UNKNOWN(<n>)`` for anything not defined in the
    message — usually indicates a MoveIt version mismatch between the
    running ``move_group`` and the installed ``moveit_msgs``.
    """
    return MOVEIT_ERROR_CODE_NAMES.get(value, f"UNKNOWN({value})")


def solve_ik(
    node: Node,
    moveit: MoveItConfig,
    frame_id: str,
    pose: Pose,
    service_name: str = DEFAULT_IK_SERVICE,
    timeout_sec: float = DEFAULT_IK_TIMEOUT_SEC,
) -> tuple[int, str, JointState | None]:
    """Solve IK for ``pose`` against the active MoveIt planning group.

    Calls ``service_name`` synchronously with ``moveit.end_effector_link``
    as the IK link, ``moveit.planning_group`` as the planning group, and
    ``avoid_collisions=True``. Leaves ``ik_request.robot_state`` default
    so ``move_group`` seeds the solver with the current state — which
    keeps small Cartesian steps from producing large joint deltas.

    The returned ``JointState`` is the IK solution verbatim (every joint
    in the robot model, in the order MoveIt chose); callers that need
    the arm subset should feed it through :func:`extract_joint_positions`.

    Returns ``(error_code_int, error_code_name, joint_state_or_None)``.
    ``joint_state`` is ``None`` on any non-``SUCCESS`` code so callers
    can ``if solution is None: ...`` without checking the code twice.

    Raises ``RuntimeError`` if the service isn't advertised within 5 s --
    typically means ``so101_moveit_config/move_group.launch.py`` isn't
    running alongside the follower bringup. See
    :mod:`so101_playground.targets`.
    """
    client = node.create_client(GetPositionIK, service_name)
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(
            f"IK service '{service_name}' not available; "
            "is so101_moveit_config/move_group.launch.py running?"
        )

    pose_stamped = PoseStamped()
    pose_stamped.header.frame_id = frame_id
    pose_stamped.pose = pose

    req = GetPositionIK.Request()
    req.ik_request.group_name = moveit.planning_group
    req.ik_request.ik_link_name = moveit.end_effector_link
    req.ik_request.pose_stamped = pose_stamped
    req.ik_request.avoid_collisions = True
    secs = int(timeout_sec)
    nsecs = int((timeout_sec - secs) * 1e9)
    req.ik_request.timeout = Duration(sec=secs, nanosec=nsecs)

    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    response = future.result()
    code = response.error_code.val
    if code != MoveItErrorCodes.SUCCESS:
        return code, moveit_error_name(code), None
    return code, moveit_error_name(code), response.solution.joint_state


def extract_joint_positions(
    solution: JointState,
    joint_names: Sequence[str],
) -> list[float]:
    """Pick positions for ``joint_names`` out of an IK ``solution``, by name.

    ``/compute_ik`` returns a ``JointState`` covering every joint in the
    robot model (not just the planning group), in an order MoveIt
    chooses. We look up by name and fail clearly if any requested joint
    is missing — that would mean the ``MoveItConfig``'s planning group
    has drifted from the target's commanded joint names.
    """
    index = {name: i for i, name in enumerate(solution.name)}
    missing = [name for name in joint_names if name not in index]
    if missing:
        raise KeyError(
            f"IK solution is missing joints {missing}; saw {list(solution.name)}. "
            "Planning group and commanded joints may be out of sync in targets.py."
        )
    return [float(solution.position[index[name]]) for name in joint_names]
