# `motor` package

`ament_python` package that drives the two DC motors of the
[SBC MotorShield](https://github.com/sbcshop/MotorShield) with `RPi.GPIO` (**BOARD** numbering).
Each wheel has an enable pin (EN), which carries the speed PWM, and two direction pins.

| Wheel | Motor | Enable (EN, PWM) | Forward (F) | Reverse (R) |
|---|---|---|---|---|
| Left | MOTOR1 | pin 11 | pin 15 | pin 13 |
| Right | MOTOR2 | pin 22 | pin 16 | pin 18 |

## Launch

```bash
./docker/detect_devices.sh > .env    # writes RPI_LGPIO_REVISION
docker compose up -d motor
docker compose logs -f motor
```

Equivalent to `ros2 launch motor motor.launch.py` (node `motor_driver`).

## Topics (subscribed)

| Topic | Type | Content |
|---|---|---|
| `motor/pwm_left` | `std_msgs/Float64` | Left wheel, PWM % between −100 and 100 |
| `motor/pwm_right` | `std_msgs/Float64` | Right wheel, PWM % between −100 and 100 |
| `motor/en_left` | `std_msgs/Bool` | Enables the left wheel |
| `motor/en_right` | `std_msgs/Bool` | Enables the right wheel |

- PWM sign: **> 0 forward** (pin F), **< 0 backward** (pin R), 0 stop. Clamped to `max_pwm`.
- **The motors start disabled**: they do not move until `en_* = true` arrives.
- Disabled or PWM 0: EN and both direction pins low (coasting).
- When the direction changes, F and R are both set low before the new one is raised: they are
  never high at the same time.

```bash
ros2 topic pub --once /motor/en_left std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 10 /motor/pwm_left std_msgs/msg/Float64 "{data: 40.0}"
```

## Control loop and watchdog

At `rate_hz` (150 Hz) the node applies the last command to the pins; it only writes to the GPIO
when the value changes. If a wheel with a non-zero PWM receives no `motor/pwm_*` for
`command_timeout` seconds, it stops (watchdog): **whoever drives the motors has to publish the PWM
continuously**, not just once.

A 0 command or a disable is applied at once, in the subscription callback, without waiting
for the loop. `navigation_node` relies on this for its safety stops ([SAFETY.md](SAFETY.md)), and
the watchdog stops the wheels within 0.5 s if `navigation_node` dies.

## Parameters — `config/motor.yaml`

| Parameter | Value | Note |
|---|---|---|
| `rate_hz` | 150.0 | Control loop rate |
| `pwm_frequency_hz` | 1000 | PWM frequency on the EN pins |
| `command_timeout` | 0.5 s | Watchdog (0 = off) |
| `max_pwm` | 100.0 | PWM % limit |
| `pin_en_left` / `pin_forward_left` / `pin_reverse_left` | 11 / 15 / 13 | MOTOR1 |
| `pin_en_right` / `pin_forward_right` / `pin_reverse_right` | 22 / 16 / 18 | MOTOR2 |
| `invert_left` / `invert_right` | `false` | Reverses the direction if a motor is wired backwards |

## Tests

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest bash -c "cd src/motor && python3 -m pytest test"
```

They use a simulated GPIO (no Raspberry Pi needed): stopped at startup, PWM ignored while
disabled, forward / backward, PWM limit, disabling, watchdog, and F and R never high at the same
time.
