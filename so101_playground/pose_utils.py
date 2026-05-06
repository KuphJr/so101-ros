"""End-effector pose helpers (TF lookup, formatting, 5-DoF orientation math).

These helpers operate purely on ``geometry_msgs/Pose``, TF, and
quaternion math; they have no knowledge of MoveIt or the active
target. Frame names are passed in by the caller so this module stays
generic.

The 5-DoF orientation builder (and its inverse) hard-codes the SO-101's
``gripper_frame_link`` axis convention as observed from the vendor
URDF:

* At the home pose (all joints zero), ``gripper_frame_link``'s axes in
  ``base_link`` are ``+X`` straight down (approach axis), ``+Y``
  pointing to the robot's left, and ``+Z`` along ``+x_base`` (radial
  outward at ``yaw_t = 0``).
* So ``q_home = Ry(+90°)`` in ``base_link``.

This file is the single source of truth for the convention "position xy
fixes base yaw, ``--pitch`` tilts approach axis off straight-down toward
radial-outward, ``--roll`` spins around the approach axis." Forward and
inverse live together so the round-trip is easy to verify (see the
``__main__`` block at the bottom).
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from rclpy.node import Node
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
    TransformListener,
)
from tf_transformations import (
    euler_from_quaternion,
    quaternion_conjugate,
    quaternion_from_euler,
    quaternion_matrix,
    quaternion_multiply,
)


def lookup_ee_pose(
    node: Node,
    base_frame: str,
    ee_link: str,
    timeout_sec: float = 5.0,
) -> Pose | None:
    """Return the current pose of ``ee_link`` in ``base_frame`` via TF, or ``None``.

    Blocks the node's executor (via ``spin_once``) until either a
    transform is available or ``timeout_sec`` elapses. The TF buffer is
    created locally so the caller does not have to manage one; the
    listener is attached to ``node`` and is cleaned up when the node is
    destroyed.

    Returns ``None`` on timeout so callers can decide whether the missing
    pose is fatal (e.g. for planning) or just diagnostic (e.g. for
    logging current state).
    """
    buffer = Buffer()
    TransformListener(buffer, node)
    deadline = node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
    while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buffer.lookup_transform(base_frame, ee_link, rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            # LookupException: a frame on the chain hasn't been published yet.
            # ConnectivityException: /tf_static has arrived but dynamic /tf
            #   hasn't, so the robot's moving subtree isn't connected to base.
            # ExtrapolationException: frames exist but not at the requested
            #   time. rclpy.time.Time() asks for latest, so this is rare, but
            #   can occur during startup races between publishers.
            # All three are recoverable by retrying; fall through to spin.
            continue
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose
    return None


def format_pose_human(pose: Pose) -> str:
    """Human-friendly summary of a pose: mm + rpy degrees + raw quaternion.

    Position is reported in millimeters and roll/pitch/yaw in degrees so
    the output is directly comparable with the inputs to
    ``so101_move_to_pose`` (which also takes mm + degrees). The raw
    quaternion is included so the output is also unambiguous when RPY
    extraction hits a singularity.
    """
    rpy = euler_from_quaternion(
        [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    )
    return (
        f"xyz=({pose.position.x * 1000:+.1f}, {pose.position.y * 1000:+.1f}, "
        f"{pose.position.z * 1000:+.1f}) mm, "
        f"rpy=({math.degrees(rpy[0]):+.2f}, {math.degrees(rpy[1]):+.2f}, "
        f"{math.degrees(rpy[2]):+.2f}) deg, "
        f"quat=(x={pose.orientation.x:+.4f}, y={pose.orientation.y:+.4f}, "
        f"z={pose.orientation.z:+.4f}, w={pose.orientation.w:+.4f})"
    )


# ---------------------------------------------------------------------------
# 5-DoF orientation builder + its inverse
#
# These two functions are inverses of each other (modulo poses that lie
# outside the in-family manifold, which the inverse projects onto and
# reports as a residual angle). They are the single source of truth for
# the convention "position xy fixes base yaw, --pitch tilts approach
# axis off straight-down, --roll spins around it" used by
# ``so101_move_to_pose``.
# ---------------------------------------------------------------------------


def orientation_for_5dof(
    x_m: float,
    y_m: float,
    pitch_rad: float,
    roll_rad: float,
) -> tuple[Quaternion, float]:
    """Build the only orientation family a 5-DoF arm can produce at ``(x, y)``.

    Composition (extrinsic, applied right-to-left -- i.e. the listed
    rotations act on the local frame in left-to-right order)::

        q = Rz(yaw_t) · Ry(90° - pitch_rad) · Rx(roll_rad)

    where ``yaw_t = atan2(y, x)``.

    Decomposed:

    1. ``Rz(yaw_t)`` — aligns the gripper's local +Z with the
       radial-outward direction so the arm's swing plane goes through
       the target.
    2. ``Ry(90° - pitch)`` — at ``pitch=0`` this is exactly the home
       rotation ``Ry(+90°)`` that puts ``gripper_frame_link``'s local
       +X straight down (the approach axis); larger ``pitch`` tilts it
       off straight-down toward radial-outward.
    3. ``Rx(roll)`` — wrist roll around the approach axis (joint 5).

    The exact axis convention this is built around is described in the
    module docstring (and was verified against ``/compute_fk`` at all
    zero joints during the real-arm port).

    Returns the final quaternion (as ``geometry_msgs/Quaternion``) and
    the auto-computed ``yaw_t`` in radians for logging.
    """
    yaw_t = math.atan2(y_m, x_m)

    q_yaw = quaternion_from_euler(0.0, 0.0, yaw_t)
    q_pitch = quaternion_from_euler(0.0, math.pi / 2.0 - pitch_rad, 0.0)
    q_roll = quaternion_from_euler(roll_rad, 0.0, 0.0)

    q = quaternion_multiply(q_yaw, q_pitch)
    q = quaternion_multiply(q, q_roll)
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]), yaw_t


def decompose_pose_to_5dof_args(
    pose: Pose,
) -> tuple[tuple[float, float, float], float, float, float]:
    """Inverse of :func:`orientation_for_5dof`: return CLI args for ``pose``.

    Given a current EE ``pose`` in the planning base frame, recover the
    ``(xyz_mm, pitch_deg, roll_deg, residual_deg)`` triple that, fed
    into ``so101_move_to_pose``, would reconstruct the same pose.
    ``yaw_t`` is implicit in ``xy`` and not returned.

    The decomposition is exact when the pose lies on the in-family
    manifold ``Rz(atan2(y,x)) · Ry(90°-p) · Rx(r)``. Out-of-family
    poses are projected to the closest in-family pose; the angular
    residual between the input and the projection is returned in
    degrees so callers can warn when the printed CLI is not actually a
    no-op.

    Math: with ``A = Rz(yaw_t)``, ``C = Ry(90°-p)``, ``D = Rx(r)`` and
    ``q_target = A · C · D``, we left-cancel ``A`` to get
    ``M = C · D = A⁻¹ · q_target``. Expanding ``Ry(α) · Rx(β)`` with
    ``α = 90°-p`` and ``β = r``::

        [[ cα,    sα·sβ,  sα·cβ ],
         [  0,    cβ,     -sβ   ],
         [-sα,    cα·sβ,  cα·cβ ]]

    so ``α = atan2(-M[2,0], M[0,0])`` (giving ``p = 90° - α``) and
    ``β = atan2(-M[1,2], M[1,1])``. Out-of-family poses leave
    ``M[1,0] != 0`` (and the row/col constraints not exactly
    satisfied); the projection still picks the nearest ``(p, r)`` and
    the residual quantifies how far off it is.
    """
    x_m = pose.position.x
    y_m = pose.position.y
    z_m = pose.position.z
    yaw_t = math.atan2(y_m, x_m)

    q_target = [
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ]

    q_yaw = quaternion_from_euler(0.0, 0.0, yaw_t)
    # M = Ry(90°-p) · Rx(r) = Rz(yaw_t)⁻¹ · q_target.
    q_m = quaternion_multiply(quaternion_conjugate(q_yaw), q_target)

    R = quaternion_matrix(q_m)[:3, :3]
    alpha = math.atan2(-R[2, 0], R[0, 0])
    pitch_rad = math.pi / 2.0 - alpha
    roll_rad = math.atan2(-R[1, 2], R[1, 1])
    # ``alpha = atan2(...)`` lives in ``(-pi, pi]``, so naive
    # ``pitch = pi/2 - alpha`` covers ``[-pi/2, 3*pi/2)``. That can
    # surface a printed CLI like ``--pitch 240`` for a pose that is
    # equally well described as ``--pitch -120``. Wrap into
    # ``(-pi, pi]`` so log_state's no-op CLI stays human-readable. The
    # rebuilt quaternion below uses ``pitch_rad`` directly, so the
    # residual check still catches any out-of-family pose regardless of
    # which branch we picked.
    pitch_rad = ((pitch_rad + math.pi) % (2.0 * math.pi)) - math.pi

    rebuilt, _ = orientation_for_5dof(x_m, y_m, pitch_rad, roll_rad)
    rebuilt_q = [rebuilt.x, rebuilt.y, rebuilt.z, rebuilt.w]
    # Quaternion double-cover: |dot| handles the q vs -q ambiguity.
    dot = abs(sum(a * b for a, b in zip(q_target, rebuilt_q)))
    dot = min(dot, 1.0)
    residual_rad = 2.0 * math.acos(dot)

    return (
        (x_m * 1000.0, y_m * 1000.0, z_m * 1000.0),
        math.degrees(pitch_rad),
        math.degrees(roll_rad),
        math.degrees(residual_rad),
    )


def _round_trip_self_test() -> None:
    """In-process round-trip check for the 5-DoF builder + its inverse.

    Builds a quaternion for several ``(xyz, pitch, roll)`` triples,
    decomposes it back, and asserts the recovered pitch/roll match the
    inputs and the residual is essentially zero. Run via
    ``python -m so101_playground.pose_utils`` while iterating on the
    math; it does not require a running ROS stack.
    """
    cases = [
        # (x_m, y_m, z_m, pitch_deg, roll_deg)
        (0.20, 0.00, 0.20, 0.0, 0.0),
        (0.20, 0.00, 0.20, 30.0, 0.0),
        (0.20, 0.00, 0.20, 0.0, 45.0),
        (0.20, 0.00, 0.20, 30.0, 45.0),
        (0.15, 0.10, 0.15, 0.0, 0.0),
        (0.15, 0.10, 0.15, -20.0, -60.0),
        (-0.15, 0.10, 0.05, 10.0, 90.0),
        (0.30, -0.05, 0.10, 60.0, -30.0),
    ]
    tol_deg = 1e-6
    tol_residual_deg = 1e-3
    for x_m, y_m, z_m, pitch_deg, roll_deg in cases:
        q, yaw_t = orientation_for_5dof(
            x_m, y_m, math.radians(pitch_deg), math.radians(roll_deg)
        )
        pose = Pose()
        pose.position.x = x_m
        pose.position.y = y_m
        pose.position.z = z_m
        pose.orientation = q
        xyz_mm, p_deg, r_deg, residual_deg = decompose_pose_to_5dof_args(pose)
        # Wrist roll wraps at +/- 180; project both into [-180, 180]
        # before comparing so e.g. 90° vs -270° doesn't false-trip.
        def _wrap(d: float) -> float:
            return ((d + 180.0) % 360.0) - 180.0

        dp = abs(_wrap(p_deg - pitch_deg))
        dr = abs(_wrap(r_deg - roll_deg))
        ok = dp < tol_deg and dr < tol_deg and residual_deg < tol_residual_deg
        status = "OK" if ok else "FAIL"
        print(
            f"  [{status}] xyz=({x_m:+.3f},{y_m:+.3f},{z_m:+.3f}) "
            f"yaw_t={math.degrees(yaw_t):+7.2f} "
            f"in: p={pitch_deg:+6.1f}, r={roll_deg:+6.1f}  "
            f"out: p={p_deg:+9.6f}, r={r_deg:+9.6f}  "
            f"|dp|={dp:.2e}, |dr|={dr:.2e}, residual={residual_deg:.2e} deg"
        )
        assert ok, "round-trip mismatch"
    print(f"all {len(cases)} round-trip cases OK")


if __name__ == "__main__":
    _round_trip_self_test()
