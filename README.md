# so101_playground

Application/control code for the **physical SO-101** follower arm,
talking to the ROS 2 stack shipped in
[`so101-ros-physical-ai`](https://github.com/TheRobotStudio/so101-ros-physical-ai).
The long-term goal is a robot that picks and places wooden letter
blocks to spell viewer messages on a livestream. Today this repo is
the thin Python entry point for moving the arm via ROS 2.

This package deliberately does **not** reimplement the description,
controllers, kinematics, or MoveIt configs -- it consumes the existing
vendor packages already present in the workspace.

> **Real arm only.** Earlier versions of this repo also drove a
> Gazebo simulation behind a `SO101_TARGET=sim|real` selector. That
> path has been removed; see [`AGENTS.md`](AGENTS.md) for why and the
> resulting architecture.

## Repository location & multi-workspace setup

The canonical source for this repo lives **outside** any ROS workspace:

```
~/repos/so101_playground/
```

It is symlinked into the `src/` directory of the consuming ROS workspace:

```
~/ros2_ws/src/so101_playground   ->  ~/repos/so101_playground
```

A second symlink at `~/so101_ws/src/so101_playground` is left in place
from the old sim setup but is unused; the package is no longer invoked
from any sim launch.

To set this up on a fresh machine:

```zsh
mkdir -p ~/repos
git clone <repo-url> ~/repos/so101_playground
ln -s ~/repos/so101_playground ~/ros2_ws/src/so101_playground
```

Always edit files under `~/repos/so101_playground/`. Editing through
the symlinked path works too, but the canonical path is the one you
should have open in your editor and the one Git operates on.

## Workspace assumptions

- Ubuntu + ROS 2 **Jazzy** + MoveIt installed.
- Real-robot workspace root: `~/ros2_ws`.
- Under `~/ros2_ws/src/`:
  - `so101-ros-physical-ai` (vendor, read-only).
  - `so101_playground` (symlink -> `~/repos/so101_playground`).
- Joint names are `shoulder_pan`, `shoulder_lift`, `elbow_flex`,
  `wrist_flex`, `wrist_roll` (5-DoF arm) plus `gripper` (1-DoF), all
  in the `/follower/` namespace.
- ROS units: meters, radians, seconds.
- Active controllers in `~/ros2_ws`
  (from `so101_bringup/config/ros2_control/follower_controllers.yaml`,
  launched in the `follower` namespace):
  - `trajectory_controller` --
    `joint_trajectory_controller/JointTrajectoryController` over all
    six joints, exposing
    `/follower/trajectory_controller/follow_joint_trajectory`.
  - `joint_state_broadcaster` -- publishes `/follower/joint_states`.
  - The default `arm_controller:=forward_controller` does **not**
    expose `FollowJointTrajectory` and is incompatible with this
    package; pass `arm_controller:=trajectory_controller` to the
    bringup (see [Bring up the arm](#bring-up-the-arm)).
- Kinematics solver in `so101_moveit_config/config/kinematics.yaml`
  is `pick_ik/PickIkPlugin` over the SRDF group `manipulator`
  (chain `base_link` -> `gripper_frame_link`). `gripper_frame_link`
  is also the EE link this package targets.

## Repo layout

```
so101_playground/
├── package.xml                  # ament_python package manifest
├── setup.py / setup.cfg
├── resource/so101_playground    # ament resource marker
└── so101_playground/
    ├── targets.py               # single CONFIG: joint names, topics, MoveIt wiring
    ├── robot_interface.py       # JointTrajectoryInterface — one per logical group (arm, gripper)
    ├── pose_utils.py            # TF lookup + 5-DoF orientation builder + its inverse + round-trip self-test
    ├── ik_utils.py              # /compute_ik wrapper + MoveIt error-code helpers
    ├── log_state.py             # entry point: log current joint positions + EE pose
    ├── move_arm_demo.py         # entry point: command per-joint targets
    ├── move_to_pose.py          # entry point: pose goal via IK + direct FollowJointTrajectory (--dry-run supported)
    ├── move_over_blocks.py      # entry point: xy nudge that holds z + orientation
    ├── move_vertical.py         # entry point: z nudge that holds xy + orientation
    ├── pick_place_fixture.py    # entry point: end-to-end 2-pocket fixture pick-and-place cycle
    ├── set_gripper.py           # entry point: open / close the gripper to an absolute angle
    └── teach_pose.py            # entry point: interactive unlock -> hand-place -> lock -> log
```

The split is intentionally small. Future growth slots:
- `motion_primitives.py` -- reusable moves (named poses, relative offsets, etc.).
- `application/` -- pick-and-place and spelling logic.

## Build

Only this package needs to be built; the vendor packages are already
built in `~/ros2_ws/install`.

```zsh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install --packages-select so101_playground
source ~/ros2_ws/install/setup.zsh
```

`--symlink-install` symlinks the Python source from `install/` back
to `src/`, so editing a `.py` file does **not** require a rebuild.

### When you need to rebuild (and when you don't)

Day-to-day inner loop after the initial build:

```
edit .py  ->  ros2 run so101_playground so101_<entry_point>
```

You only need to re-run `colcon build --symlink-install
--packages-select so101_playground` when you change something
processed at install time, not import time:

| Change | Rebuild needed? |
|---|---|
| Edit body of a function in any `.py` | No |
| Add a new `.py` file inside `so101_playground/` | No |
| Rename the function an entry point points to | **Yes** (regenerates the shim) |
| Add or rename a `console_scripts` entry in `setup.py` | **Yes** |
| Edit `package.xml` or `setup.py` for any reason | **Yes** |
| Edit launch files / YAML installed via `data_files` | **Yes** (those are copied, not symlinked) |
| Add a new ROS dependency | **Yes** |

You don't need to re-source `install/setup.zsh` after a `.py` edit --
sourcing only sets up environment variables for the shell. Re-source
only when opening a fresh terminal.

If a refactor leaves `build/` or `install/` in a confusing state,
the nuclear reset is:

```zsh
cd ~/ros2_ws
rm -rf build/ install/ log/
colcon build --symlink-install --packages-select so101_playground
source ~/ros2_ws/install/setup.zsh
```

## Bring up the arm

You need three terminals before any pose-goal entry point will work.
`so101_log_state` and `so101_move_arm_demo` only need terminal A.
`so101_set_gripper` only needs terminal A. Everything else
(`so101_move_to_pose`, `so101_move_over_blocks`,
`so101_move_vertical`) needs all three because they call
`/compute_ik`.

Each terminal first sources the workspace:

```zsh
source /opt/ros/jazzy/setup.zsh
source ~/ros2_ws/install/setup.zsh
```

**Terminal A -- the follower bringup** (gives us
`FollowJointTrajectory`, `/follower/joint_states`, robot_state_publisher
+ TF):

```zsh
ros2 launch so101_bringup follower.launch.py \
    arm_controller:=trajectory_controller
```

**Terminal B -- MoveIt** (gives us the `/compute_ik` service in the
root namespace; the `joint_states` topic is already remapped to
`/follower/joint_states` inside this launch file):

```zsh
ros2 launch so101_moveit_config move_group.launch.py
```

**Terminal C -- static `world -> base_link` TF** (the SRDF declares a
virtual joint `world -> base_link`; `move_group` needs an actual TF
backing it for `/compute_ik` to return solutions. The vendor's own
`moveit_py_test.launch.py` does this same thing.):

```zsh
ros2 run tf2_ros static_transform_publisher \
    --frame-id world --child-frame-id base_link
```

Verify everything is up:

```zsh
ros2 action list | grep follow_joint_trajectory
# expected: /follower/trajectory_controller/follow_joint_trajectory

ros2 service list | grep compute_ik
# expected: /compute_ik

ros2 topic echo --once /follower/joint_states
ros2 run tf2_ros tf2_echo base_link gripper_frame_link
```

> **Hardware safety.** Before commanding the real arm, complete the
> LeRobot motor setup + calibration steps documented in
> `~/ros2_ws/src/so101-ros-physical-ai/docs/`. Targets are still
> **absolute** joint positions or **6-D poses** with no pre-flight
> reachability or collision check beyond `--dry-run` (see below) --
> pick targets that are reachable from the current pose. Keep your
> hand near the e-stop. See `AGENTS.md -> Pre-flight reachability
> checks` for the planned check layer.

## Inspect current joint state

Logs the current arm and gripper joint positions in degrees and
radians, looks up the end-effector pose
(`gripper_frame_link`-in-`base_link`) via TF and prints it as
millimeters + roll/pitch/yaw degrees + raw quaternion -- the same
format `so101_move_to_pose` accepts as input -- and prints a
ready-to-paste `so101_move_to_pose` invocation that should reproduce
the current EE pose (a no-op move). Does not move the robot.

The no-op CLI is computed by inverting the orientation builder in
`so101_move_to_pose`: given the current `gripper_frame_link`-in
-`base_link` quaternion, it solves for the `(pitch, roll)` that the
builder would consume to produce the same orientation, with base yaw
implicit in the current xy. The line also reports an *orientation
residual* in degrees: the angular gap between the current EE
orientation and the closest orientation the builder can produce. With
the arm in a configuration the builder can have produced, this should
be small (~ a few deg from URDF chain offsets at most). A larger
residual usually means the arm was driven into a configuration the
5-DoF kinematics couldn't have reached from a builder-generated CLI
(e.g. `so101_move_arm_demo --arm 30 0 0 0 0` will rotate the wrist
out of the in-family manifold).

```zsh
ros2 run so101_playground so101_log_state
```

Requires terminals A, B, and C (B + C only for the EE pose lookup; A
alone is enough for the joint-state portion).

## Teach a pose by hand (unlock -> move -> lock -> log)

Interactive capture flow for repeated "hand-place then record" work:

1. Start command.
2. Press **SPACE** to unlock the arm (hardware component goes `inactive`,
   torque off).
3. Move the arm by hand to the desired pose.
4. Press **SPACE** again to re-lock (`active`, torque on).
5. The command immediately logs joint states + EE pose in the same format
   as `so101_log_state`, including the ready-to-paste no-op
   `so101_move_to_pose` CLI line.

To avoid snapping back to the pre-unlock target, the command temporarily
deactivates active command controllers before unlocking and re-activates
them after relock.

```zsh
ros2 run so101_playground so101_teach_pose
```

Optional flags:
- `--controller-manager NAME` -- controller manager root namespace.
  Default is inferred from `CONFIG.joint_states_topic` (typically
  `/follower/controller_manager`).
- `--hardware-component COMPONENT` -- exact hardware component name to
  toggle. If omitted, the command auto-selects the active Feetech
  component.

Requires terminal A (for `controller_manager` + hardware). For EE pose
logging, the same TF requirements as `so101_log_state` apply.

## Move per-joint (no IK, no MoveIt)

```zsh
# defaults: arm joints -> 10 deg each, gripper -> 20 deg
ros2 run so101_playground so101_move_arm_demo

# explicit per-joint targets in degrees
ros2 run so101_playground so101_move_arm_demo \
    --arm 10 -5 30 0 45 --gripper 25
```

Flags:
- `--arm <shoulder_pan> <shoulder_lift> <elbow_flex> <wrist_flex> <wrist_roll>`
  -- five absolute joint targets in degrees.
- `--gripper <gripper>` -- absolute gripper target in degrees.

Requires terminal A only. The arm and gripper share a single
`trajectory_controller`; `JointTrajectoryInterface` automatically
fans the goal out to all six joints, holding the un-commanded ones
at their current measured positions.

## Move to an end-effector pose (IK + direct trajectory)

Moves the SO-101 end-effector to a target pose by solving inverse
kinematics via MoveIt's `/compute_ik` service and sending the
resulting joint configuration straight to the follower's
`trajectory_controller` `FollowJointTrajectory` action as a
single-point trajectory.

This is **not** a MoveIt plan. There is no OMPL planner, no free-space
collision check, no `move_group` pose goal. The tradeoff is
deliberate: for positioning the 5-DoF SO-101 at a specific workspace
pose on an open table, the planner buys nothing and introduces opaque
failure modes. Scene-aware pick-and-place motions will re-introduce
the higher planning layers via a future `motion_primitives.py` /
`motion_planner.py` module; see
`AGENTS.md -> Choose the lowest layer that actually does the job`.

The IK wiring lives in `so101_playground/targets.py` and is taken
straight from the vendor MoveIt config:
- IK service: `/compute_ik` (type `moveit_msgs/srv/GetPositionIK`)
- planning group: `manipulator`
- end-effector link: `gripper_frame_link`
- base frame: `base_link`
- arm action: `/follower/trajectory_controller/follow_joint_trajectory`
  (the IK joints are forwarded here; the command never touches
  `/move_action`).

Requires terminals A, B, and C.

```zsh
# Top-down gripper, 25 cm forward and 15 cm up. ALWAYS --dry-run first.
ros2 run so101_playground so101_move_to_pose --xyz 250 0 150 --dry-run
ros2 run so101_playground so101_move_to_pose --xyz 250 0 150

# Same position, gripper tilted 30 deg from straight-down, jaws rotated 45 deg.
ros2 run so101_playground so101_move_to_pose \
    --xyz 250 0 150 --pitch 30 --roll 45 --dry-run
```

Flags:
- `--xyz X Y Z` -- target position in **millimeters**, in `--frame`.
- `--pitch DEG` -- gripper pitch in degrees: tilt of the approach
  axis away from straight-down, **toward the radial-outward
  direction** (away from the base column). `0` = straight down,
  `90` = horizontal-outward. Default: `0`.
- `--roll DEG` -- wrist roll in degrees, around the gripper's own
  approach axis (joint 5 of the SO-101). Default: `0`.
- `--frame` -- frame the target pose is expressed in. Default:
  `base_link`.
- `--duration SEC` -- trajectory duration in seconds (default `3.0`).
- `--dry-run` -- solve IK, log the planned joint targets, and exit
  **without sending the trajectory**. Always run this first to confirm
  the IK solution looks sane before driving the arm; it's the only
  safety check this command currently has.

> **Why no `--yaw`?** The SO-101 is a 5-DoF arm -- base yaw, then four
> pitch/roll joints. The base yaw must align the arm's swing plane
> with the target, so it's a function of position, not a free input.
> The script computes it as `atan2(y, x)` and bakes it into the
> quaternion internally. The remaining 2 DoF you can choose are
> pitch and wrist roll, which match `--pitch` and `--roll` exactly.

The final quaternion fed to IK is built as
`Rz(atan2(y, x)) * Ry(90 - pitch) * Rx(roll)` (intrinsic, applied
left-to-right), matching `gripper_frame_link`'s native axes (+X =
approach axis straight down at the home pose, +Z = radial-outward at
`yaw_t = 0`). See `so101_playground/pose_utils.py` for the math; you
can run the round-trip self-test in-process with:

```zsh
python3 -m so101_playground.pose_utils
```

### Picking a reachable pose

Because yaw is auto-computed, any reachable *position* can be
commanded top-down (`--xyz X Y Z` with default pitch and roll). Start
there to confirm the position is in-reach, then add `--pitch` /
`--roll`:
- Read the "Current EE pose" line printed at startup and perturb the
  position from there -- small position deltas with the same
  orientation are almost always reachable, and `/compute_ik` seeds
  from the current state so nearby poses converge to nearby joint
  configurations.
- Steeper `--pitch` reduces the reachable position envelope (the arm
  has to bend further to point the gripper outward instead of down).
  If a pose fails IK with non-zero pitch, try the same `--xyz` with
  `--pitch 0` first to confirm the position is the issue.

### Interpreting failures

The command has two failure surfaces: IK (before any motion) and the
controller (during/after execution). With `--dry-run` only the IK
surface is exercised.

IK failures (reported as `MoveItErrorCodes` name + integer):

| What you see | What it means |
|---|---|
| `IK OK (SUCCESS)` | A joint solution exists; the command then dispatches a trajectory (or, with `--dry-run`, just exits cleanly). |
| `NO_IK_SOLUTION (-31)` | Pose is kinematically unreachable for this group. Try the same `--xyz` with `--pitch 0 --roll 0` to test the position alone. |
| `INVALID_GROUP_NAME (-15)` / `INVALID_LINK_NAME (-18)` | `MoveItConfig` in `targets.py` has drifted from the running MoveIt config. |
| `GOAL_IN_COLLISION (-12)` | IK found a solution but it collides with the robot itself (the command calls `/compute_ik` with `avoid_collisions=true`). |

Controller failures (reported as `FollowJointTrajectory.error_code`
integer; see `control_msgs/action/FollowJointTrajectory.action` for
symbolic names):

| What you see | What it means |
|---|---|
| `error_code=0` (`SUCCESSFUL`) | Controller reached the goal within tolerance. |
| `error_code=-4` (`PATH_TOLERANCE_VIOLATED`) | Controller couldn't track the trajectory within path tolerance -- usually `--duration` is too short for the joint delta. Try a longer `--duration`. |
| `error_code=-5` (`GOAL_TOLERANCE_VIOLATED`) | Final joint positions were off -- check joint limits and that the arm isn't stalled. |
| `RuntimeError: ... goal was rejected` | The controller refused the goal outright -- usually a joint-name mismatch or the controller isn't in the `active` state. Verify `ros2 control list_controllers -c /follower/controller_manager`. |

## Move over the blocks (xy nudge, orientation + height held)

Task-level primitive for tabletop pick-and-place. This command only
exposes an xy target -- height and the full gripper orientation are
copied **byte-for-byte from the current
`gripper_frame_link`-in-`base_link` TF transform**. Whatever
orientation the gripper has right now is exactly the orientation
after the move.

This is deliberately a *narrower* command than `so101_move_to_pose`.
There is no orientation builder, no `atan2(y, x)` auto-yaw, no
pitch/roll arguments, no decomposition math. The only thing it
changes is xy.

```zsh
# Absolute xy target in mm (base frame). Z + orientation held.
ros2 run so101_playground so101_move_over_blocks --xy 30 -200

# Relative nudge from the current xy (mm, base frame).
ros2 run so101_playground so101_move_over_blocks --dxy 10 0
```

Flags (exactly one of `--xy` or `--dxy` is required):
- `--xy X Y` -- absolute xy target in **millimeters**, in `base_link`.
- `--dxy DX DY` -- relative xy nudge in **millimeters** from the
  current `gripper_frame_link` position, same frame.
- `--duration SEC` -- trajectory duration in seconds (default `3.0`).

Intended usage: position the arm once (via `so101_move_arm_demo` or
`so101_move_to_pose`) so the gripper hovers over the workspace with
the jaws pointed at the blocks, then use `so101_move_over_blocks` to
slide over the next block. The vertical dip / lift is handled by
[`so101_move_vertical`](#move-vertically-z-nudge-orientation--xy-held)
and the grasp itself by
[`so101_set_gripper`](#set-the-gripper-position-open--close).

Requires terminals A, B, and C.

### When IK fails here vs in `so101_move_to_pose`

Because the orientation is fixed to "whatever it is now," IK failures
on this command mean "the arm can't reach that xy *without
re-orienting the gripper*." The remedy depends on what you want:
- If the current orientation is right and you just asked for too big
  a step, command a smaller `--dxy` / `--xy`.
- If the arm needs to tilt or rotate the wrist to reach the new xy
  (e.g. you want to slide past the wrist-singular column directly
  over the base), fall back to `so101_move_to_pose` to re-orient
  first, then use `so101_move_over_blocks` for the xy work.

## Move vertically (z nudge, orientation + xy held)

Vertical sibling of [`so101_move_over_blocks`](#move-over-the-blocks-xy-nudge-orientation--height-held).
Same TF-snapshot pattern, but the axes are inverted: this command
exposes only a z target, and **xy + the full gripper orientation are
copied byte-for-byte from the current
`gripper_frame_link`-in-`base_link` transform.**

```zsh
# Absolute z target in mm (base frame). XY + orientation held.
ros2 run so101_playground so101_move_vertical --z 250

# Relative nudge from the current z (mm, base frame). +/- = lift / descend.
ros2 run so101_playground so101_move_vertical --dz +20    # lift 20 mm
ros2 run so101_playground so101_move_vertical --dz -20    # descend 20 mm
```

Flags (exactly one of `--z` or `--dz` is required):
- `--z Z` -- absolute z target in **millimeters**, in `base_link`.
- `--dz DZ` -- relative z nudge in **millimeters** from the current
  `gripper_frame_link` height. Positive lifts, negative descends.
- `--duration SEC` -- trajectory duration in seconds (default `3.0`).

> **No table-strike check.** This command will happily ask IK for any
> z, including ones that drive the TCP into or below the table. On
> hardware that needs a guard -- see `AGENTS.md -> Pre-flight
> reachability checks` for the planned check layer that belongs in
> the future `motion_planner.py`. For now, pick `--dz` / `--z` values
> that make sense given the current `gripper_frame_link` height and
> your tabletop geometry.

Requires terminals A, B, and C.

## Pick-and-place fixture demo (end-to-end cycle)

Runs a complete "pick from pocket 1, place in pocket 2, return home"
sequence as one command:

1. Move to start/end pose.
2. Open gripper.
3. Move over pocket 1.
4. Move onto pocket 1.
5. Close gripper.
6. Retreat over pocket 1.
7. Move over pocket 2.
8. Move onto pocket 2.
9. Open gripper (release).
10. Retreat over pocket 2.
11. Return to start/end pose.

Arm steps use the same architecture as the other pose-goal commands:
`/compute_ik` for IK plus direct `FollowJointTrajectory` dispatch (no
Cartesian planner). If a step's IK solve fails, the command falls back
to taught arm-joint waypoints by default for robustness.

```zsh
# Validate all arm waypoints through IK only.
ros2 run so101_playground so101_pick_place_fixture --dry-run

# Execute the full cycle.
ros2 run so101_playground so101_pick_place_fixture
```

Defaults were seeded from taught poses captured with
`so101_teach_pose`, and can be tuned from CLI without editing code:

- `--start-pose X Y Z PITCH ROLL`
- `--over-p1-open X Y Z PITCH ROLL`
- `--on-p1 X Y Z PITCH ROLL`
- `--over-p1-closed X Y Z PITCH ROLL`
- `--over-p2-closed X Y Z PITCH ROLL`
- `--on-p2 X Y Z PITCH ROLL`
- `--over-p2-open X Y Z PITCH ROLL`
- `--gripper-open-deg DEG` / `--gripper-closed-deg DEG`
- `--transit-duration SEC` / `--approach-duration SEC` /
  `--gripper-duration SEC`
- `--skip-open-at-start`
- `--pause-between-steps` (press SPACE between each step; Ctrl-C cancels)
- `--ik-timeout SEC`
- `--no-joint-fallback` (disable taught-joint fallback on IK failures)
- `--dry-run`

Requires terminals A, B, and C.

## Set the gripper position (open / close)

Open or close the gripper by commanding the single gripper joint to
an absolute angle in degrees. Direct `FollowJointTrajectory` call to
the follower's `trajectory_controller` -- no IK, no MoveIt, no TF.
Simplest entry point in the repo.

```zsh
# Open the gripper.
ros2 run so101_playground so101_set_gripper --deg 0

# Close on a block.
ros2 run so101_playground so101_set_gripper --deg 35
```

Flags:
- `--deg DEG` -- absolute gripper angle in degrees. Required.
- `--duration SEC` -- trajectory duration in seconds (default `1.5`).

Joint range and direction:
- The gripper joint's URDF range is approximately **[-10, +100]
  degrees** (calibration-dependent; see `so101-ros-physical-ai`).
- Smaller (more negative) values open the jaws and larger values
  close them. **Always verify on hardware** -- run a small `--deg`
  step (5--10 deg) first and watch the jaws.

Requires terminal A only.

> **Hardware safety.** A gripper close on the real arm will keep
> driving torque into whatever is between the jaws (or against the
> jaws' own hard stop) until the controller says it's done. Pick
> close angles by experiment with no fingers / fragile objects in
> the jaws.

## Current limitations / known assumptions

- Targets are **absolute** joint positions or 6-D poses. The arm
  starts moving from wherever it currently is. The only pre-flight
  check today is `--dry-run` on `so101_move_to_pose` (and even then,
  it only catches IK failures, not collisions on the path). Pick
  targets that make sense from the current pose. See `AGENTS.md ->
  Pre-flight reachability checks` for the planned check layer.
- The pose-goal entry points (`so101_move_to_pose`,
  `so101_move_over_blocks`, `so101_move_vertical`) all use MoveIt's
  `/compute_ik` service for IK only, then dispatch the joint solution
  as a single-point `FollowJointTrajectory` goal -- they do no
  free-space planning and no collision checking along the path
  (including no table-strike check on `so101_move_vertical`).
- Real-arm wiring lives in `so101_playground/targets.py` (single
  `CONFIG`). Bringup must be launched with
  `arm_controller:=trajectory_controller`; the bringup's default
  `forward_controller` does not expose `FollowJointTrajectory`.
- Only the default real-robot controller layout is supported (single
  6-joint `trajectory_controller`). The split layout from
  `follower_split_controllers.yaml` would require a second
  `RobotTargetConfig` (or a parameter on `CONFIG`) -- not currently
  pursued.
