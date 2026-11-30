# F2a implemented, F2b and safe re-arm: analysis (no firmware touched)

## F2a: what is implemented

* `safety_gate_node` publishes `/helene/gate_alive` (`std_msgs/UInt32`), incremented in every 100 Hz tick.
* `HeleneHardwareInterface::write()` (inside `ros2_control_node`) sends commands to the firmware only while that
  counter CHANGED within `gate_alive_timeout` (URDF xacro arg, default 0.15 s, 0 = off):
  - gate never seen: nothing is published;
  - gate lost: 3 zero messages, then **no messages at all**, so the 300 ms firmware watchdog expires;
  - gate back: 5 cycles of forced zero before the held velocity-controller command could be used.
* Offline evidence (`test/test_f2a_launch.py`, real hardware interface in the real `ros2_control_node`, fake ESP32
  telemetry on `/esp_joint_states`, no agent, no firmware):
  - gate SIGKILL: last non zero command renewed +146 ms after the kill, last message +176 ms, then silence
    (checked for 400 ms to 2 s). The firmware watchdog (300 ms after the last message) would therefore stop the
    motors about 0.48 s after the gate died, instead of never.
  - negative control (`GATE_ALIVE_TIMEOUT=0`, F2a off): the same kill leaves the stale command renewed for the whole
    2 s of observation (201 messages, all non zero). So the test does see the hazard.
  - `ros2_control_node` SIGKILL: the stream stops at once (the publisher disappears).

### F2a is NOT complete while any of these holds
1. The firmware has not been exercised: nobody has shown that the real firmware stops when the stream goes silent
   (the 300 ms watchdog is read in `Helene_ESP_Master/src/main.cpp`, never run here). Same for the slaves.
2. A gate that is alive but wrong keeps the counter moving (a wedged tick thread is covered, a bad output is not).
   F2a covers *death or stall of the gate*, not a gate that publishes a wrong non zero command.
3. The counter proves the gate ticks, not that it is ARMED/correct, and not that the heartbeat chain behind it works.
4. The resume guard (5 zero cycles) is defence in depth: the offline test cannot show it matters (removing it did not
   fail any test, because the gate publishes zeros before its first alive message).
5. A SIGKILLed `ros2_control_node` is stopped by silence only: the micro-ROS agent, the serial link and the firmware
   must really honour the 300 ms watchdog. Not tested.
6. `gate_alive_timeout=0.15 s` is a guess: the jitter of the gate tick under real load (all MoveIt nodes up) is not
   measured on the robot PC.
7. The setting can be turned off by anybody who edits the URDF (it logs a warning). Not access controlled.
8. `telemetry_timeout_` (1.0 s) of the ESP telemetry and `read()` returning OK on stale telemetry are unchanged.

## F2b: end-to-end path of a sequence number (analysis only)

```
safety_gate (alive counter) -> /helene/gate_alive -> HW interface write() [100 Hz, rclcpp, reliable, depth 10]
 -> sensor_msgs/JointState on helene_trajectory_controller/joint_commands (DDS)
 -> micro_ros_agent (serial 460800, XRCE-DDS)  -> firmware rclc subscription (static buffers)
 -> sub_joint_commands_callback(): g_last_command_time = millis(); copy velocity[0..5]
 -> main loop (50 Hz block): if millis()-g_last_command_time > 300 -> stop motors, CAN stop frames
```
What the firmware message can carry (`Helene_ESP_Master/src/main.cpp` ~365-385): `header.stamp` (int32 sec,
uint32 nanosec, unused by the firmware), `velocity[6]`, `position`/`effort` (capacity 6, size 0 today), `name`
(capacity 6, strings of 20). `header.frame_id` has NO buffer: it must stay empty or the deserialisation can fail.
The callback today ignores the header, so using it needs no new message type or agent change.

Proposal for F2b (not implemented):
* The HW interface puts a magic value in `header.stamp.sec` and **the gate's alive counter** in
  `header.stamp.nanosec` (the same counter, forwarded, not a new counter of the HW interface: a HW interface that
  keeps writing a stale command then shows a frozen sequence to the firmware).
* Firmware: refresh the watchdog only when the magic is present and the sequence CHANGED; keep a compile flag to
  fall back to the legacy behaviour. Timeout from measured jitter, not from the 100 Hz nominal period.
* Anything else the sequence would not catch: duplicated old messages replayed by the agent/serial buffer (history
  depth of the XRCE stream is a build option of micro_ros_platformio, `micro_ros_custom_build=default`: not read).

Open questions that block F2b (to be answered on the bench, with the drivers disabled):
1. Jitter of the sequence arrival at the firmware over >= 10 min at 100 Hz, with the real agent.
2. XRCE stream history/queueing: does a burst of old messages arrive after a stall?
3. Cost of `rmw_uros_ping_agent(10, 1)` inside the callback (blocks up to 10 ms per command, at 100 Hz).
4. Slave behaviour in `g_state` other than 0/1 when the Master trips; what the Master sends on a watchdog trip.
5. Behaviour on recovery: after a trip the next command re-enables the motors (`g_first_command_received` stays true).
   The velocity step on resume must be zero (the PC side forces zeros for 5 cycles; the firmware has no ramp).
6. Serial load: about 80 bytes x 100 Hz = 8 kB/s out of ~46 kB/s at 460800 baud, plus telemetry back.

## Safe re-arm and producers that resume (analysis; P2/P3 not implemented)

Today `rearm()` clears the stored commands only. Anything still publishing resumes at once (seen in Gazebo).
A check "inputs quiet before rearm" is not enough: a producer that is waiting (insertion in APPROACH after the
monitor tripped, a teleop with a force on the sensor) resumes right after.

Proposed design, in order of dependency:
1. **Source selection (P3).** One input per source (`cmd_joint_servo`, `cmd_joint_direct`, `cmd_twist_teleop`,
   `cmd_twist_insertion`, ...) and a service `~/select_source`. The active source is **NONE after every lock and
   after start-up**; the gate ignores (and counts) every other source.
2. **Re-arm = two separate steps.** `~/rearm` arms the gate but leaves the source NONE: nothing can move.
   `~/select_source` is accepted only if (a) the gate is armed and the monitor OK, (b) the requested source has been
   quiet or below a small norm for >= 0.5 s, (c) no other source is publishing a non zero command, (d) the
   command of the selected source after the selection is limited by a ramp from zero (acceleration limit in the gate).
3. **Producers know the epoch.** The gate publishes its state and a lock counter (`~/status`, SafetyStatus-like).
   Insertion: on LOCKED it goes to a `STOPPED` state and needs `~/start` (tare again). Teleop: on LOCKED it zeroes its
   integrated velocity and requires the force to stay in the dead zone for >= 1 s before it publishes again.
4. **Ordering at re-arm is checked by the gate**, not trusted to the producers: step 2 (b) and (c) are the gate's own.

Dependencies: P3 (selector) is the base; re-arm rules sit on top; the producer changes are optional hardening.
Files: `safety_gate.hpp`, `safety_gate_node.cpp`, `servo_params.yaml` (Servo output topic), the launch files,
`screw_insertion_node.cpp`, `helene_force_servo_teleop.cpp`, `force_feedback_node.cpp`, `sim_go_to_start.py`.
Tests: unit tests of the selector with a fake clock (a lock resets the source; selection refused with a producer
active; ramp after selection), launch_testing with two producers (spurious zeros = 0), the Gazebo scenario C
repeated with re-arm (the robot must not move until the source is selected), and a mutation check on every rule.
Closure criteria: after a monitor death and re-arm with the insertion node still running, 0 mm of motion for 10 s;
after the explicit selection the motion starts from zero velocity; 10 000 cycles with two active producers give 0
spurious outputs.
