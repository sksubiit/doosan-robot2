# dsr_robotiq2f — Robotiq 2F-85 / Hand-E over Modbus RTU (RS-485)

Not part of the Doosan controller: the gripper has its own USB-RS485 adapter and is driven by this node.
Launch: `ros2 launch dsr_robotiq2f gripper.launch.py config:=hande.yaml` (Hand-E) or `config:=gripper.yaml` (2F-85).
Bench check without ROS: `python3 -m dsr_robotiq2f.gripper_check --port <by-id path> [--status-only]` (the motion test moves the fingers).

## Interface (names relative to the node namespace)
| Name | Type | Contract |
|---|---|---|
| `gripper/gripper_cmd` | action `control_msgs/GripperCommand` | `position` = finger gap in metres (Hand-E: 0.050 open ... 0.0 closed). `max_effort`: see *Force* below |
| `gripper/joint_states` | `sensor_msgs/JointState` | `position` = gap [m], `effort` = **finger motor current, raw units of about 10 mA (manual). Not a force** |
| `gripper/status` | `diagnostic_msgs/DiagnosticStatus` | fault text; keys: activated, object, fault, gto, moving, stopped_short_of_request, pos_raw, pos_req_raw, current_raw, current_a, width_m |
| `gripper/command` | `sensor_msgs/JointState` | one message per command written: `position` = requested gap [m], `velocity` = speed byte (0-255), `effort` = force byte (0-255). Exists so a rosbag holds the commanded values |
| `gripper/activate`, `reset`, `stop` | `std_srvs/Trigger` | activate **moves the fingers through their full range**; reset clears the faults and needs a new activation; stop clears the go-to bit (fingers hold) |

## Goal semantics
- **Reached**: the gripper reports object-status 3 and echoes the requested position -> succeeded, `reached_goal=True`.
- **Contact** (object while closing or opening, status 1/2): the fingers stopped on something -> succeeded, `stalled=True`, `reached_goal=False`.
  With a non-zero force byte the gripper's re-grasp feature stays on and may close further if the object slips (manual 4.5.2); the
  result reports the state at the first stop, so record `gripper/joint_states` for what happens afterwards.
- **Aborted**: not activated or faulted, status older than `status_timeout_s` (0.5 s) before or during motion, a fault appears, someone
  calls `stop`, the gripper never acknowledges the command (1 s), or `goal_timeout_s` (8 s) passes. `stop` is attempted.
- **Canceled**: a cancel request -> `stop`.
- **Rejected**: another goal is running, or any of the *Aborted* start conditions holds. Goals never queue.
- Only the first status after a command can still show the old state, therefore completion requires the echoed request to equal the new one.

## Communication loss
- Every failed read invalidates the stored status immediately; nothing is decided from old data.
- The port is closed and reopened every `reconnect_period_s` (1 s) while reads fail.
- The gripper raises fault 9 after 1 s without traffic. **Whether it clears by itself after traffic resumes is NOT verified on the
  device**: the node treats every non-zero fault as blocking until `gripper/reset` then `gripper/activate`.
- The fingers keep their last command when the node dies; a grasped object stays held. There is no automatic release.

## Units and unverified conversions
- Position byte 0 = open, 255 = closed. Linear map between `raw_open` and `raw_closed` (Hand-E: 3 and 249, measured empty) to
  `max_opening` (0.050 m). Manufacturer nominal 0.2 mm per count over 50 mm; resolution 0.2 mm, repeatability 0.025 mm
  (author-reported, Hand-E manual, generic PDF 2024). **Not verified with a caliper on this unit.**
- **Force**: the manual gives a grip-force range 20-185 N and a force byte 0-255, and does not state the mapping (byte 0 = lowest force with
  re-grasp off, 1-255 = re-grasp on). The node's `max_effort` (N) -> byte is a **linear guess** (255 at `max_effort_n`); it warns once when used.
  `max_force` (raw byte) is the real cap. Prefer leaving `max_effort` at 0 (uses `default_force`, raw).
- Maximum fingertip load 139 N (manual); the node does not measure force.

## Tests
`PYTHONPATH=test:.:$PYTHONPATH python3 -m pytest -q test` (source ROS first). `test/fake_hande.py` simulates the register behaviour; tests run in
their own ROS domain (97) so they cannot reach a real gripper node.

## Missed replies
An isolated missed status reply is retried once immediately and logged as a warning with a running count; two failures in a row are treated as
lost communication (status ERROR, reconnect). The retry hides nothing about the link: watch the count and fix the cabling if it grows.

## Safety behaviour (software; hardware behaviour UNVERIFIED on the unit)
Status: software and simulation tests pass; nothing here is validated on the real gripper. An independent hardware means of stopping gripper
actuation is a mandatory prerequisite for finger motion; removing 24 V by a plug or switch is **not** a verified emergency stop. The mounted finger
alignment differs from the robot model (observed 2026-12-02). No automatic recovery after an abnormal stop: inspect first.
- The robot's emergency stop does **not** act on the gripper (separate USB/RS-485 link and supply path unless wired otherwise).
  Stop the fingers with `ros2 service call /gripper/stop std_srvs/srv/Trigger`, by cancelling the goal, or by removing gripper power.
- Node shutdown sends a stop if a goal is running or the fingers are moving. If the process is killed hard, no stop is sent: the gripper
  finishes its last command and its own watchdog (fault 9) reports the silence.
- `default_speed` / `default_force` (raw 0-255) are read at each goal: `ros2 param set /gripper default_speed 20`.
  `max_force` stays the cap. A grasped object keeps being squeezed after the goal ends; open to release.
- `gripper_check` activates (moves through full range) and asks for a typed EXECUTE; `--status-only` sends nothing.
