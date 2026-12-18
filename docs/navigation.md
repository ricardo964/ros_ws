# Package `navigation`: `navigation_node`

The real-time, low-level layer. It estimates yaw with a Mahony filter, holds a heading or
turns in place with a PID, runs the `WAIT`/`RUNNING` state machine, enforces the ultrasonic
safety stop ([SAFETY.md](SAFETY.md)) and is the **only** node that writes to the motors. It
knows nothing about ArUco markers or missions.

All the logic is pure Python with no ROS dependency (`navigation/core.py` and the modules it
uses), so it is tested with `pytest`. `navigation_node.py` only converts messages.

| Module | Content |
|---|---|
| `attitude.py` | Gyro bias calibration plus the Mahony filter from `sensores.filters` |
| `pid.py` | PID with derivative on the measurement and anti-windup |
| `heading_controller.py` | PID per mode (`HOLD_HEADING` / `TURN_IN_PLACE`) and the `turn_done` logic |
| `mixer.py` | Differential mix, dead-zone compensation, acceleration ramp |
| `safety_gate.py` | Ultrasonic stop, slow-down zone, stopping-budget check |
| `fsm.py` | `step(state, events, readiness) -> (state, actions)` |
| `motor_io.py` | `MotorDriver` protocol, `GatedMotor`, `FakeMotorDriver` |
| `ros_io.py` | ROS parameters, and `TopicMotorDriver` (publishes to the `motor` package) |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `imu/data_raw` | `sensor_msgs/Imu` | in: `sensores` `imu` node, `base_link` axes, gyro bias not removed |
| `ultrasonic/front` | `sensor_msgs/Range` | in: remapped to `ultrasonic/range` by the launch files |
| `nav/command` | `robot_interfaces/NavCommand` | in: set-point, refreshed at least every 500 ms |
| `nav/control` | `std_msgs/String` | in: `start`, `start_mission` (also sets yaw 0), `stop`/`pause`/`halt`, `estop`, `reset` (clears the e-stop) |
| `nav/state` | `robot_interfaces/NavState` | out: 50 Hz and on every transition |
| `motor/pwm_left`, `motor/pwm_right`, `motor/en_*` | `std_msgs/Float64`, `Bool` | out: to `motor_driver` |

## State machine

| State | Meaning | Motors |
|---|---|---|
| `WAIT` | Idle. The gyro bias is calibrated here (only if there is no valid calibration yet), and the filter keeps running. | **Always 0** |
| `RUNNING` | Runs the active `NavCommand` through the PID and the `SafetyGate`. | From the command, gated |

- **WAIT → RUNNING.** On `start`, if the gyro is calibrated, the IMU and the ultrasonic sensor
  are healthy, there is no obstacle stop and no e-stop. Otherwise the start is refused and the
  log says why. `NavState.ready` tells the mission whether a start would be accepted.
- **RUNNING → WAIT.** When several causes come together, the highest wins:
  e-stop > obstacle > IMU watchdog (100 ms) > ultrasonic watchdog > command watchdog (500 ms) >
  driver error > `stop`/`pause`/`halt`.
- **Every transition** resets the PID, drops the active command back to `MODE_STOP`, logs the
  reason and publishes `wait_reason`.
- **Bias and yaw are kept in WAIT.** A WAIT in the middle of a mission does not recalibrate and
  does not move yaw 0. Only `start_mission` sets a new yaw 0.

## Yaw and its drift

Without a magnetometer, the accelerometer corrects roll and pitch only. Yaw is the
bias-corrected gyro, integrated over time, so it **drifts slowly**: a few degrees per minute
with an MPU-6050. In practice the ArUco landmarks correct the heading, because every `move`
steers on the bearing measured to the marker.

The robot must be **still** for `gyro_calib_s` (2 s) after `navigation_node` starts, for the
calibration. If it moves, the calibration starts over and the log says so.

## Motor output

1. `left = v − u`, `right = v + u` (`u > 0` turns left). If a wheel exceeds 1, both are scaled
   by the same factor.
2. The acceleration ramp (`max_accel`). Safety stops skip it.
3. Dead-zone compensation: `(0, 1]` is mapped to `[min_duty, 1]`.
4. `SafetyGate.filter()`, then `motor/pwm_*` in %.

Measure `min_duty`: lift the robot, raise the PWM of one wheel from 0 until it turns
reliably, and divide by 100.

## PID tuning guide

The two modes have separate gains: `pid_turn` for `MODE_TURN_IN_PLACE` and `pid_heading` for
`MODE_HOLD_HEADING`. The derivative acts on the measured yaw rate, so a target change gives no
kick. Start with `ki = 0` and `kd = 0`.

The examples below assume the robot sits at yaw ≈ 0. Watch it with:

```bash
ros2 topic echo /nav/state --field heading_error_rad
```

### 1. `TURN_IN_PLACE` with the robot lifted (wheels off the table)

1. Start navigation and send steps of ±90°:
   ```bash
   ros2 topic pub --once /nav/control std_msgs/String "data: start_mission"
   ros2 topic pub -r 20 /nav/command robot_interfaces/NavCommand "{mode: 2, target_yaw_rad: 1.57}"
   ```
   The robot is lifted, so its yaw does not change. Instead, check the **sign**: the right
   wheel turns forward and the left wheel backward for a positive (left) target. If not, fix
   `invert_*` in `motor.yaml`.
2. Rotate the robot **by hand** towards the target. The wheels must slow down as the error
   shrinks, and stop (dead zone) within the tolerance. This checks `kp` and `min_duty` without
   any risk.

### 2. `TURN_IN_PLACE` on the floor

1. `kp` alone: raise it until the robot reaches ±90° fast with **at most one small overshoot**.
   If it oscillates around the target, lower `kp`. If it stops short (dead zone, friction),
   raise `min_duty` before you raise `kp`.
2. `kd`: raise it in small steps (0.02) until the overshoot is gone. Too much makes the motion
   jerky, because the gyro noise passes through.
3. `ki`: only if the robot stops a few degrees short. Use `ki` 0.1–0.3, with `i_max` just high
   enough to overcome friction (0.2–0.3).
4. Check `turn_done`: it must turn true 0.2 s (`settle_time_s`) after the robot stops within 2°.
   If it never does, increase `turn_tolerance_deg` slightly, or reduce the yaw-rate noise
   (`rate_tolerance`).
5. Try 30°, 90° and 180°: the mission splits turns over 135° into two halves.

### 3. `HOLD_HEADING` on the floor

1. `{mode: 1, target_yaw_rad: 0.0, forward_speed: 0.4}`: the robot must drive straight. Push
   it sideways by hand; it must recover its heading without zig-zagging.
2. A lower `out_max` (0.3–0.4) than for turns keeps it from turning sharply while driving.
   Tune `kp` first, then a little `kd`.
3. `ki` corrects a constant pull to one side (wheels of different strength). Keep `i_max` small
   (0.1–0.2).
4. Repeat at the mission's `v_min` and `v_max`: the dead zone weighs more at low speed.

Write the values in `src/navigation/config/navigation.yaml`. They take effect after
`docker compose build`, or on the next launch for a native build.

## Parameters: `config/navigation.yaml`

Every parameter has a documented default in the YAML. The shared safety distances
(`obstacle_stop_distance_m`, `obstacle_release_distance_m`) come from
`src/robotbox_bringup/config/safety.yaml`.

## Tests

```bash
cd src/navigation && python3 -m pytest -q test
```

The tests cover:

- PID: saturation, anti-windup, no derivative kick.
- Mixer, dead zone and ramp.
- Mahony: yaw stable when still, a known rate integrates to the expected yaw, bad `dt` and bumps
  are rejected.
- `SafetyGate`: stop, hysteresis, invalid readings, timeouts, slow-down, stopping budget.
- Every FSM transition and the priority between simultaneous events.
- `NavigationCore` with a fake driver: the stop happens in the same callback, watchdogs, manual
  and auto resume, e-stop, yaw reference kept across WAIT.
