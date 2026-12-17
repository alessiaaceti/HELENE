# controller_helene

ROS 2 Humble hardware interface, launch files and force-control nodes for HELENE.

## Signal chain (hand guiding on the real robot)

```
force sensor board --CAN 0x20--> ESP32 joint 1 (micro-ROS)
  --raw_meas_vector (Vector3, mN)--> raw_meas_to_wrench
  --/force_torque_sensor (WrenchStamped, N, axis_6)--> helene_force_servo_teleop
  --/servo_node/delta_twist_cmds (TwistStamped, base_link)--> MoveIt Servo
  --/helene_velocity_controller/commands--> ros2_control + HeleneHardwareInterface
  --helene_trajectory_controller/joint_commands (JointState, rad/s)--> ESP32 --CAN--> joints 2-6
```

## Nodes and plugin

| Name | Type | Role |
|---|---|---|
| `HeleneHardwareInterface` | ros2_control `SystemInterface` | Velocity commands to the ESP32, joint states from `esp_joint_states`, force state interfaces (`tcp_force_torque_sensor/force.*`, N) from `raw_meas_vector`. Clamps each joint to `max_velocity` from the URDF, zeroes commands on NaN/Inf or when telemetry is older than 1 s. Waits up to 60 s for the first telemetry (homing). |
| `raw_meas_to_wrench` | node | `raw_meas_vector` / `scale_factor` (default 1000, mN to N) to `/force_torque_sensor` in `axis_6`. Drops non-finite samples. |
| `helene_force_servo_teleop` | node | Hand guiding: tare, axis signs, low-pass filter, rotation to `base_link`, mass-damper admittance at 100 Hz, twist to Servo. |
| `force_feedback_node` | node | Prototype peg-in-hole state machine (APPROACH / SEARCH / INSERTION) with KDL; publishes joint velocities directly. Thresholds not tuned yet. |
| `mock_force_sensor` | node | Fake sensor on `/force_torque_sensor` (no contact, contact with creep, drop into hole). |

## helene_force_servo_teleop parameters

| Parameter | Default | Meaning |
|---|---|---|
| `damping_x/y/z` | 25.0 N s/m | B: steady-state velocity is F / B |
| `time_constant_x/y/z` | 0.25 s | tau: rise time and coasting; virtual mass M = B tau |
| `deadzone` | 0.018 N | soft deadband on the filtered force |
| `force_sign_x/y/z` | -1, -1, +1 | sign of each sensor axis (mounting) |
| `force_filter_time_constant` | 0.07 s | noise low-pass, alpha = 1 - exp(-dt / Tf) (about 0.25 at 50 Hz) |
| `control_rate` | 100 Hz | admittance integration rate (uses the measured period) |
| `force_timeout` | 0.3 s | no fresh force: target set to zero |
| `max_linear_vel` | 0.08 m/s | Cartesian velocity clamp |
| `velocity_epsilon` | 0.0005 m/s | below this the velocity is set to zero |
| `sensor_frame` / `command_frame` | `axis_6` / `base_link` | TF frames |

B and tau defaults come from the recorded hand-guiding bags (Aug 2026).

## Safety timeouts

| Where | Timeout | Action |
|---|---|---|
| ESP32 firmware | 300 ms without commands | all motors stop, LED red |
| `helene_force_servo_teleop` | 300 ms without force | force target zero, smooth stop |
| `HeleneHardwareInterface` | 1 s without telemetry | commands zeroed |

## Known limitations

- MoveIt Servo runs with collision and singularity checks disabled. The Home pose (all joints 0) is exactly singular (q4 and q6 aligned), and typical working poses have a Jacobian condition number around 17-30, so the MoveIt defaults (17 / 30) would stop hand guiding. Thresholds must be chosen on the robot.
- The force message has no sequence counter or sensor timestamp: lost or repeated samples cannot be detected.
- There is no calibration file for the sensor (matrix, offsets); `scale_factor` 1000 only converts mN to N.

## Launch

- `helene_real.launch.py`: real robot with micro-ROS agent, Servo and force hand guiding.
- `helene_real_spacenav.launch.py`: real robot driven by a SpaceMouse.
- `helene_simulation.launch.py`: Gazebo simulation.
- `helene_servo.launch.py`: Servo, `raw_meas_to_wrench` and force teleop only.
