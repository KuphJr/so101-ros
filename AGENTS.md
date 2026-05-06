# AGENTS.md — durable guidance for AI-assisted work in this repo

This file is for future AI coding agents (and humans) working in
`so101_playground`. Keep it short, current, and prescriptive.

## What this repo is

Application/control code for the **physical SO-101 follower arm**. It
depends on (does **not** reimplement) the workspace packages from the
`so101-ros-physical-ai` vendor stack — `so101_description`,
`so101_bringup`, `so101_moveit_config`, `so101_kinematics`. Long-term
home for pick-and-place and the livestream "spell-with-blocks"
application.

> **Real-arm only.** Earlier versions also drove a Gazebo simulation
> behind a `SO101_TARGET=sim|real` selector. That path was removed
> because keeping the URDFs and joint conventions consistent across
> two stacks wasn't worth the maintenance for a toy arm with no
> safety-critical constraint. There is no sim variant, no
> `SO101_TARGET` env var, and no runtime selector — every entry
> point imports the single `CONFIG` from
> `so101_playground.targets`.

## Repo layout on disk

The canonical source lives at **`~/repos/so101_playground/`**, outside
any ROS workspace. It is symlinked into the consuming workspace's
`src/`:

```
~/repos/so101_playground/                       # canonical, this is what Git tracks
~/ros2_ws/src/so101_playground    -> ~/repos/so101_playground   # the active workspace
~/so101_ws/src/so101_playground   -> ~/repos/so101_playground   # legacy sim symlink, unused
```

Implications:
- All file edits go to `~/repos/so101_playground/`. Editing through a
  symlinked path is harmless but the canonical path is what should be
  open in the editor and what `git status` sees.
- Build commands run from `~/ros2_ws` (`cd ~/ros2_ws && colcon build
  --symlink-install --packages-select so101_playground`).
- Don't move, rename, or delete the symlinks without updating
  `README.md` and this file. The legacy `~/so101_ws/src/so101_playground`
  symlink is left in place deliberately (cheap, hurts nothing) so that
  any old shell history or notes referencing it still resolve to a
  real path.

## Vendor repo is read-only

The vendor stack lives at `~/ros2_ws/src/so101-ros-physical-ai/`.
**Do not edit any file there.** If you discover something that
genuinely needs a vendor-side fix (URDF defect, launch arg, kinematics
solver setting), propose the exact diff in chat and stop — the user
will handle it. The architectural reason this matters: this repo is
designed around using the frames and conventions the vendor URDF gives
us, rather than adapting the vendor URDF to our conventions. The
adapter (e.g. for `gripper_frame_link`'s axis convention) lives here in
`pose_utils.py`, not in the URDF.

## Non-negotiables

1. **Keep the README current.** If you change a command, an entry
   point, a package name, a launch file, or the run instructions,
   update `README.md` in the same change.
2. **Preserve modular architecture.** The current split is:
   - `targets.py` — single source of truth for joint names, topics,
     action names, and MoveIt wiring. Exports a single `CONFIG`
     instance; entry points import it directly.
   - `robot_interface.py` — thin ROS interface (subs + action
     clients). No domain logic, no planning.
   - `pose_utils.py` / `ik_utils.py` — pure-math + thin service-call
     helpers, shared across the pose-goal entry points.
   - Demo / entry-point scripts (`move_arm_demo.py`,
     `move_to_pose.py`, `log_state.py`, `move_over_blocks.py`,
     `move_vertical.py`, `set_gripper.py`) — orchestration only.
   - Future: `motion_primitives.py` for reusable moves;
     `application/` for pick-and-place / spelling logic.

   Do not collapse these layers, and do not invent new layers without
   a concrete second use case justifying them.
3. **Ask before changing package names or workspace layout.** The
   package name `so101_playground`, the canonical source path
   `~/repos/so101_playground/`, and the symlink layout described
   above are load-bearing for the user's setup.
4. **Prefer small, verifiable changes.** Build with
   `colcon build --symlink-install --packages-select so101_playground`,
   then run the affected entry point. Don't ship speculative
   refactors.
5. **Don't reimplement vendor packages.** This repo *consumes*
   `so101_description`, `so101_bringup`, `so101_moveit_config`,
   `so101_kinematics`. If something needs to change in those packages,
   change it there (after checking with the user — they're read-only
   from here) — don't shadow it in this repo.

## ROS 2 conventions to follow

- ROS 2 **Jazzy** (matches the rest of the workspace).
- `ament_python` build type for this package.
- Units are SI: meters, radians, seconds. Convert at the boundary;
  never store degrees inside the interface.
- The arm is 5 DoF. Joint names are `shoulder_pan`, `shoulder_lift`,
  `elbow_flex`, `wrist_flex`, `wrist_roll`; the gripper is a separate
  joint named `gripper`. Treat the gripper as a separate
  controller/action group, not as joint 6 of the arm — even though on
  the follower it physically shares one `trajectory_controller`.
- Choose the lowest layer that actually does the job:
  - **Direct `FollowJointTrajectory`** when joint targets are already
    known and the path is known-safe (calibration moves, replaying
    recorded trajectories, simple joint-space transits).
  - **MoveIt joint-space goal** when joint targets are known but the
    path must be collision-checked against the scene.
  - **MoveIt Cartesian** (`compute_cartesian_path`) for any
    straight-line task-space move (block approach, retract, place).
  - **MoveIt full planner (OMPL)** for collision-aware free-space
    motion.
- Pick-and-place will use the upper three layers; that is expected,
  not a last resort. Wrap the choice inside `motion_primitives.py` so
  application code never sees the planner.
- See *Pre-flight reachability checks → 5-DOF specifics* below before
  constraining or relaxing any orientation axis.
- Use `rclpy` action clients with `spin_until_future_complete` for
  request/response style code; keep node lifecycle obvious in the
  entry point (one `rclpy.init()` / `rclpy.shutdown()` pair).

## Real arm wiring

`so101_playground/targets.py` is the single source of truth. It
exports one frozen dataclass instance, `CONFIG`, populated from the
vendor MoveIt + bringup configs:

| Field | Value | Source |
|---|---|---|
| joint_states topic | `/follower/joint_states` | `so101_bringup/follower.launch.py` |
| arm joints | `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll` | URDF chain |
| gripper joint | `gripper` | URDF chain |
| FollowJointTrajectory action | `/follower/trajectory_controller/follow_joint_trajectory` | `follower_controllers.yaml` |
| MoveIt planning group | `manipulator` | `so101_arm.srdf` |
| EE link | `gripper_frame_link` | `so101_arm.srdf` (chain tip) |
| Base frame | `base_link` | `so101_arm.srdf` (virtual joint child) |
| MoveIt action | `/move_action` | `move_group.launch.py` (root namespace) |

The arm and gripper share one `trajectory_controller` configured with
`allow_partial_joints_goal: false` — every goal must include all six
joints. `JointTrajectoryInterface.send_positions` does the fan-in:
when `commanded_joint_names ⊊ controller_joint_names` it fills the
un-commanded joints with their current measured positions.
Application code keeps the arm / gripper split — it never builds a
6-joint trajectory by hand.

Required bringup (three terminals; see README for full source/launch
sequence):
1. `ros2 launch so101_bringup follower.launch.py
   arm_controller:=trajectory_controller` — exposes
   `/follower/joint_states`, the trajectory action, and TF.
2. `ros2 launch so101_moveit_config move_group.launch.py` — exposes
   `/compute_ik` in the root namespace.
3. `ros2 run tf2_ros static_transform_publisher --frame-id world
   --child-frame-id base_link` — backs the SRDF's `world → base_link`
   virtual joint with a real TF, which `/compute_ik` requires.

The bringup's default `arm_controller:=forward_controller` does
**not** expose `FollowJointTrajectory` and is incompatible with this
package — surface that to the user, don't try to support both. If a
setup ever needs the split-controller layout from
`follower_split_controllers.yaml`, add a second `RobotTargetConfig`
in `targets.py` (or expose a single parameter on `CONFIG`) — don't
mutate `CONFIG` per call.

### `pose_utils` orientation convention

`pose_utils.orientation_for_5dof` produces the only orientation
family a 5-DoF arm can produce at a given xy. The convention is
written around `gripper_frame_link`'s native axes, observed at
all-zero joints (verified with `/compute_fk`):

- **Local +X = approach axis.** At the home pose, points straight
  down in `base_link`.
- **Local +Z = radial-out at `yaw_t = 0`.** Points along `+x_base`
  at home.
- **Local +Y = robot's left.**

So `q_home = Ry(+90°)`, and the full builder is
`q = Rz(yaw_t) · Ry(90° − pitch) · Rx(roll)` with
`yaw_t = atan2(y, x)`. `decompose_pose_to_5dof_args` is the exact
inverse on the in-family manifold and projects to the closest
in-family pose otherwise. The forward + inverse round-trip is
verified by `python -m so101_playground.pose_utils`; rerun it whenever
the math changes.

The kinematics solver in `so101_moveit_config/config/kinematics.yaml`
is `pick_ik/PickIkPlugin` (much better than the KDL plugin near
singularities, which 5-DoF arms hit constantly). No need to swap it
out before pick-and-place becomes serious.

## Pre-flight reachability checks

Goal: catch unreachable poses, infeasible Cartesian paths, and
collisions **before** sending a goal to the controller. The arm
should never produce "weird behavior" that could have been predicted
at planning time.

Most of these checks are not extra work — they're *return values
from calls you already need to make*. Don't ignore them.

### Order of checks for any task-space motion

Apply in order, fail fast:

1. **IK pre-check** (~1 ms, always do this).
   Call `/compute_ik` (or `moveit_py`'s `RobotState.set_from_ik`) on
   the target pose. If it fails, raise `UnreachableError` immediately.
   Cheaper and clearer than letting the planner time out. This is
   what `so101_move_to_pose --dry-run` does today.
2. **Cartesian path fraction** (free — it's the planner's return
   value). For LIN moves, `compute_cartesian_path` returns a
   `fraction` in `[0, 1]`. Require `fraction >= 0.99`. Anything less
   means the straight-line path crosses a singularity or joint limit
   and the controller will deviate.
3. **Plan success** (free — you'd plan anyway).
   For collision-aware moves, use `plan_only` first; only call
   `execute` when planning returned a valid trajectory.
4. **Joint-limit sanity check** (cheap, only when bypassing MoveIt).
   When sending raw `FollowJointTrajectory` goals, verify every
   commanded position is inside `joint_limits.yaml` before
   dispatching.

### What not to do (performance-wise)

- Don't run a full plan just as a "reachability check" when an IK
  call would do. IK is ~1 ms; planning can be tens of ms to seconds.
- Don't re-check the same pose multiple times in one operation. If
  `is_reachable(pre_grasp)` and `is_reachable(grasp)` both pass,
  don't re-run them inside the move call.
- Don't silently retry on failure. Raise a typed error
  (`UnreachableError`, `IncompletePathError`, `PlanFailedError`) and
  let the application layer decide whether to try a different grasp
  angle, skip the letter, or abort.

### 5-DOF specifics

- The 5-DOF limit only matters when the desired full 6D pose can't
  be reached. Which axis to relax — if any — depends on the task.
  There is no universal answer, and **roll is almost never the right
  one to relax** for letter blocks (see below).
- **Top-down picks on a flat workspace**: no relaxation needed. The
  5 DoF are exactly enough — base + shoulder + elbow position the
  wrist; wrist pitch points the gripper down; wrist roll aligns the
  jaws with the block. Use a strict 6D pose target.
- **Picks from the angled fixture** (raised, tilted slots): the
  approach pose is *designed*, not arbitrary — there is one ideal
  6D pose per slot (position + tilt direction + jaw alignment).
  Solve IK for that exact 6D pose. If a slot is consistently
  unreachable, the fix is to redesign that fixture slot, not to
  relax constraints at runtime.
- **If you ever do need to relax an axis** (e.g. an unforeseen
  tilted grasp): relax the **approach pitch** (let the gripper enter
  from a small cone of angles around the ideal direction), NOT the
  roll. Roll is load-bearing for letter blocks because it both
  decides which two sides the jaws clamp and the final letter
  orientation at placement. Express this as an
  `OrientationConstraint` with tolerance only on the approach axis,
  or via an IK solver that supports per-axis weighting.

### Where this lives in the architecture

Expose checks as predicates on the future `motion_planner.py`, so
application code can pre-flight cheaply without committing to
execution:

```python
class MotionPlanner:
    def is_reachable(self, pose) -> bool: ...                  # IK only
    def can_approach_linearly(self, start, end) -> float: ...  # fraction
    def plan_to_pose(self, pose) -> Plan | None: ...           # full plan
```

Application code calls `is_reachable` *before* moving the arm at
all, and catches typed errors from the move calls themselves. The
arm should fail at the planning boundary, never at the controller
boundary.

> Once `motion_planner.py` exists, delete this sketch and reference
> the real class instead — keep this doc from drifting out of sync
> with code.

## Code quality

- Type hints on public functions.
- Comments explain *why*, not *what*.
- No unused dependencies, no dead code, no commented-out blocks.
- **Log every commanded motion** (target joint values or pose,
  duration). The real arm is unforgiving and these logs become
  invaluable when behavior diverges from expectation. Use
  `node.get_logger()`.
- **No `time.sleep` in motion code.** Wait on action results (or
  future completion), not wall clock. Sleep silently desyncs from
  controller state and hides timing bugs.

## Before declaring a task done

- [ ] `colcon build --symlink-install --packages-select
      so101_playground` succeeds in `~/ros2_ws`.
- [ ] Affected entry points run end-to-end against the real robot
      (or you've clearly stated what was not runnable in your
      environment, and run `--dry-run` for the pose-goal commands).
- [ ] `python -m so101_playground.pose_utils` round-trip self-test
      passes if you touched `pose_utils`.
- [ ] `~/ros2_ws/src/so101-ros-physical-ai/` `git status` shows no
      modifications (vendor is read-only).
- [ ] `README.md` reflects any new/changed commands, entry points,
      or assumptions.
- [ ] `AGENTS.md` updated only if a durable rule has changed (rare).
