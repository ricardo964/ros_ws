# Safety: front ultrasonic stop

**Requirement.** If the front distance is **≤ 0.15 m**, the robot stops, whatever the mission,
the navigation command or the state of any other node.

## Where it lives

The stop is implemented in `navigation_node`, next to the motors. It is **not** in
`mission_node`, so it keeps working when the mission hangs, restarts or sends wrong commands.

```
ultrasonic (sensores) --ultrasonic/range--> navigation_node
                                             SafetyGate.on_range()  --(trips)--> motor.stop() now
                                             control loop 100 Hz:
                                               mix -> ramp -> dead zone -> SafetyGate.filter() -> MotorDriver
                                             motor/pwm_* --> motor_driver (applies 0 at once)
```

- **Only path to the motors.** `GatedMotor` (`navigation/motor_io.py`) is the only object that
  holds the `MotorDriver`, and its `write()` always passes through `SafetyGate.filter()`. While
  the gate is not OK, every command becomes `(0, 0)`, including in-place turns. Stopping needs
  no permission.
- **Checked in two places.**
  - In the ultrasonic callback: when a reading trips the stop, the motors get 0 in that same
    callback, without the acceleration ramp and without waiting for the control loop.
  - In every control cycle (100 Hz).
- **Motor side.** `motor_driver` applies a 0 command at once. If `navigation_node` dies, the
  `motor_driver` watchdog stops the wheels within 0.5 s.
- **Priority.** Safety (e-stop, obstacle, sensor watchdogs) > `WAIT` > `NavCommand` > mission.
  No lower layer can override a higher one: the mission can only *request* `start`, and
  navigation refuses it while the obstacle stop is active or a sensor is unhealthy.

## Behaviour

| Item | Value (parameter) |
|---|---|
| Filter | Median of the last 3 **valid** readings. One low spike does not stop the robot; two consecutive low readings do. |
| Stop | Median ≤ `obstacle_stop_distance_m` (0.15 m) |
| Release (hysteresis) | Median ≥ `obstacle_release_distance_m` (0.20 m) for `obstacle_release_time_s` (0.5 s) |
| On stop | PWM 0 without the ramp; `RUNNING → WAIT` with `wait_reason = "OBSTACLE"` and `obstacle_stop = true`; a `warn` log with the distance |
| Resume | `obstacle_resume_mode`: **`manual`** (default) stays in WAIT until a new `start` (`resume` on `mission/control`); `auto` returns to RUNNING when the stop is released, and the mission resumes the current instruction |
| Invalid readings | No echo, NaN, inf, or outside `[min_range, max_range]`. They are **never** counted as a clear path: they do not release the stop and they reset the release timer |
| Sensor watchdog | More than `us_max_invalid` (5) invalid readings in a row, or no message for `us_timeout_ms` (200 ms) → `WAIT` with `US_TIMEOUT`. This always needs a manual restart |
| Slow-down zone | Between `slowdown_distance_m` (0.40 m) and 0.15 m the forward speed is limited linearly down to `v_min_safe` (0.15), so the robot reaches the stop zone slowly. Only forward speed is limited, not the steering |

Shared values live in `src/robotbox_bringup/config/safety.yaml`, which both `navigation_node`
and `mission_node` load. `mission_node` rejects missions whose `stop` distance would trip the
safety stop before the `move` completes ([LANGUAGE.md](../src/mission/LANGUAGE.md#checks)). The
safety stop is never relaxed to let an instruction finish.

### Stopping budget (checked at startup)

`navigation_node` refuses to start unless

```
v_max_real × (us_period + median_delay + control_period) + braking_distance
    < obstacle_stop_distance_m − min_range
```

With the defaults:

- `v_max_real` = 0.35 m/s
- `us_period` = 1/30 s
- `median_delay` = 1/30 s (the median of 3 needs two low readings)
- `control_period` = 0.01 s
- `braking_distance` = 0.03 m

That gives 0.35 × 0.077 + 0.03 = **0.057 m < 0.13 m**. The startup log prints the worst-case
stopping distance.

**`v_max_real_mps` and `braking_distance_m` are assumptions.** Measure them and set them in
`src/navigation/config/navigation.yaml`:

- `v_max_real_mps`: drive straight at `forward_speed = 1` and time 1 m.
- `braking_distance_m`: drive at full speed, cut the PWM, and measure how far the robot coasts.

## Limitations

- **Narrow beam.** The HC-SR04 sees an obstacle only inside its cone, about ±15°. Chair legs,
  cables, anything low or anything to the side are invisible. This is a **front** protection,
  not a complete anti-collision system.
- **Bad surfaces.** Soft surfaces (fabric, foam), very slanted surfaces and thin objects
  reflect badly. They can produce no echo, which ends in `US_TIMEOUT` (a safe failure), or a
  reading of something farther away, which is an unsafe miss.
- **Blind zone.** Below ~2 cm (`min_range`) the sensor cannot measure. Those readings are
  invalid, so they also lead to `US_TIMEOUT`.
- **Open spaces.** With nothing within 4 m, the sensor returns no echo, and more than 5 such
  readings in a row stop the robot with `US_TIMEOUT`. This is deliberate (fail-safe). In large
  open areas, lower `max_range` is not a fix; put a wall or a box in range, or accept the stops.
- **Latency.** The reaction time is up to two ultrasonic periods (67 ms) plus one control
  period. Above `v_max_real_mps` the stopping budget no longer holds.
- **Reverse.** The mission never drives backwards (`backward` is rejected), and the sensor
  only looks forward.

## Bench test procedure

Do this before every change to the safety parameters, and before the first run on the floor.

1. Lift the robot (wheels off the table). Start everything (`docker compose up -d`, or
   `ros2 launch robotbox_bringup robot.launch.py`), then watch the state:
   ```bash
   ros2 topic echo /nav/state --field front_range_m   # check the reading against a ruler
   ```
2. Clear path (> 0.5 m). Start a constant command:
   ```bash
   ros2 topic pub --once /nav/control std_msgs/String "data: start"
   ros2 topic pub -r 20 /nav/command robot_interfaces/NavCommand \
       "{mode: 1, target_yaw_rad: 0.0, forward_speed: 0.4}"
   ```
   Both wheels spin.
3. Place a flat, hard obstacle (a book) square to the sensor, measuring from the sensor's front
   face:

   | Distance | Expected |
   |---|---|
   | **0.20 m** | Wheels spin, slowed down (slow-down zone). `obstacle_stop: false`. |
   | **0.15 m** | Wheels stop. `state: 0`, `wait_reason: OBSTACLE`, `obstacle_stop: true`, and the log shows `OBSTACLE at 0.1xx m`. Repeat a few times: at exactly 0.15 m the sensor's ±1 cm noise can make it trip or not. |
   | **0.10 m** | Wheels stop at once, every time. Moving the book quickly from 0.5 m to 0.10 m must also stop them. |

4. Release, manual mode: with the book at 0.18 m the stop stays active (hysteresis). Move the
   book beyond 0.20 m. `obstacle_stop` turns false after 0.5 s, but the wheels stay still
   (`state: 0`) until `ros2 topic pub --once /nav/control std_msgs/String "data: start"`.
5. Release, auto mode: repeat step 4 with `obstacle_resume_mode: auto`. The wheels start again
   by themselves 0.5 s after the book is gone.
6. In-place turn: send `{mode: 2, target_yaw_rad: 3.0}`, put the book at 0.10 m, and check that
   the rotation stops too.
7. Sensor failure: unplug the ultrasonic echo wire, or cover the sensor with cloth. Within
   0.2 s the state must be `wait_reason: US_TIMEOUT`, and plugging it back must **not** restart
   the robot on its own.
8. Process failure: while the wheels spin, kill `navigation_node` without warning
   (`docker compose kill -s SIGKILL autonomy`). The wheels must stop within 0.5 s
   (`motor_driver` watchdog). A clean stop (`docker compose stop autonomy`) must stop them at
   once.
9. On the floor, at full mission speed: drive at a wall and measure where the robot stops
   (front face of the sensor to the wall). It must be ≥ `min_range` and close to 0.15 m minus
   the stopping distance from the startup log. If it ends closer, lower `v_max` in
   `mission.yaml` or correct `v_max_real_mps` / `braking_distance_m`.
