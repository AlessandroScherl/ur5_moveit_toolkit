# 7. Servo trajectory mode (opt-in, added 2026-11-10)

> **Nothing changes unless you opt in.** With `servo_config:=default` or `servo_config:=visual_servoing` the toolkit behaves exactly as
> before. These changes were made for the world-model servo (`ur5-wm-real-robot`, private repo) and tested on the real UR5 on 2026-11-09.

## Why

Measured on the real UR5 with the stock configs (Float64 positions to `forward_position_controller`):

| problem | cause | effect |
|---|---|---|
| **Undershoot** | moveit_servo 2.12 computes every step from the *measured* joint state when it outputs positions | the arm executes only ~4 % of the commanded twist (mock hardware ~25 %); `check_frames`: 0.8 of 20 mm |
| **Deadband** | Servo turns each 4 ms step into joints with KDL IK, which stops at `epsilon = 1e-5` | commands below ~2.5 mm/s or 0.14°/s produce **no motion at all** (real arm: 1–3 % delivered at 0.2–0.8 mm/s) |

For a closed-loop controller with a gain (ART-VS, jogging) this only looks like a slow robot, which is why it went unnoticed. For a planner
that executes exact displacements it is a blocker.

## What the opt-in config changes (`config/servo_visual_servoing_jtc.yaml`)

Same as `servo_visual_servoing.yaml`, plus:

1. `command_out_type: trajectory_msgs/JointTrajectory`, `command_out_topic: /scaled_joint_trajectory_controller/joint_trajectory`:
   Servo integrates from its own commanded states → no undershoot.
2. `use_smoothing: false`: in that loop the Butterworth filter would scale the speed to 57 %.
3. `publish_joint_velocities: false`: otherwise the Jazzy JTC rejects every trajectory whose last point moves.
4. `robot_description_kinematics.ur_manipulator.epsilon: 1.0e-9` for servo_node only → no deadband.

Result: 100 % of the commanded motion in the sim, `check_frames` 20.1 / 20 mm on the arm, 97 % executed / commanded over all real runs.

## Code changes (backward compatible)

- `ur5_moveit_toolkit/controllers.py`: `switch_to("servo")` asks the running servo_node for `moveit_servo.command_out_topic` and activates
  that controller: `forward_position_controller` for the stock configs (as before), `scaled_joint_trajectory_controller` for the opt-in
  config (it then stays active; nothing is switched). Falls back to `forward_position_controller` if Servo's parameters can't be read.
- `launch/ur5_moveit.launch.py`: a top-level `robot_description_kinematics` key in a Servo yaml is passed to servo_node only (move_group
  keeps its own settings). Stock yamls have no such key.

## How to use it

```bash
ros2 launch ur5_moveit_toolkit ur5_moveit.launch.py \
    servo_config:=$HOME/ur5_ws/src/ur5_moveit_toolkit/config/servo_visual_servoing_jtc.yaml
# (or servo_config:=visual_servoing_jtc after a `colcon build --symlink-install` installs the new file)
```

Check: `ros2 param get /servo_node robot_description_kinematics.ur_manipulator.epsilon` → `1e-09`; a `jog` of 2 cm moves 2 cm.

## Safety rules in this mode

- **Speed slider at 100 %** while servoing (the scaled JTC would otherwise fall behind Servo's own integration; not testable on mock
  hardware).
- **After a protective stop / pause / e-stop:** stop your servo script, then restart the MoveIt terminal (or deactivate and re-activate
  the JTC) **before** resuming, so the controller does not jump to an old target.
- The arm trails the command by ~0.15 s; after a zero twist it coasts that much.

## Existing closed-loop users (ART-VS)

A controller tuned with the old config was tuned on a robot that delivered a few percent of each command. In this mode the same gains
move the arm up to ~25× further per command. **Re-tune (lower the gains) before switching.** ART-VS currently uses its own launch and
`ur_servo_vs.yaml` (identical to `servo_visual_servoing.yaml`) and switches to `forward_position_controller` itself, so it is not affected
by these changes; see `SERVO_FIX_OPTION.md` in the ART-VS folder.
