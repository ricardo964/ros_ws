# `sensores` package

`ament_python` package with the robot's sensors: those of the
[SBC MotorShield](https://github.com/sbcshop/MotorShield), read with `RPi.GPIO` (**BOARD**
numbering), and the MPU-6050 IMU over I2C:

| Sensor | Pins | Node | Filter | Topic |
|---|---|---|---|---|
| IR2, left wheel tachometer | 12 | `tachometers` | Exponential low-pass | `wheel/left/angular_velocity` |
| IR1, right wheel tachometer | 7 | `tachometers` | Exponential low-pass | `wheel/right/angular_velocity` |
| Ultrasonic (HC-SR04) | trigger 29, echo 31 | `ultrasonic` | Moving median | `ultrasonic/range` |
| MPU-6050 IMU | I2C bus 1, address 0x68 | `imu` | Mahony | `imu/*` |

In the Docker image, `RPi.GPIO` comes from `python3-rpi-lgpio` (the same API on top of `lgpio`),
which uses `/dev/gpiochip0`. This library identifies the board by reading `/proc/device-tree`,
which Docker hides, so the container gets the Pi revision code in `RPI_LGPIO_REVISION`:
`docker/detect_devices.sh` writes it to `.env` (default `c03115`, Pi 4B 4 GB rev 1.5).

## Launch

```bash
./docker/detect_devices.sh > .env    # writes RPI_LGPIO_REVISION
docker compose up -d sensors
docker compose logs -f sensors
```

Equivalent to `ros2 launch sensores sensors.launch.py`. Launch arguments:

- `config`: another parameters YAML (default `share/sensores/config/sensors.yaml`).
- `tachometers`: `true` also starts the `tachometers` node (off by default: the IR tachometers do
  not work reliably).

## Topics (published)

| Topic | Type | Unit | Rate |
|---|---|---|---|
| `wheel/left/angular_velocity` | `std_msgs/Float64` | rad/s | 150 Hz |
| `wheel/right/angular_velocity` | `std_msgs/Float64` | rad/s | 150 Hz |
| `ultrasonic/range` | `sensor_msgs/Range` | m | 30 Hz |
| `imu/raw_acc` | `geometry_msgs/Vector3Stamped` | m/s² | 150 Hz |
| `imu/raw_gyro` | `geometry_msgs/Vector3Stamped` | rad/s | 150 Hz |
| `imu/orientation` | `geometry_msgs/QuaternionStamped` | — | 150 Hz |
| `imu/orientation_euler` | `geometry_msgs/Vector3Stamped` | rad (x = roll, y = pitch, z = yaw) | 150 Hz |
| `imu/acc` | `geometry_msgs/Vector3Stamped` | m/s² | 150 Hz |
| `imu/gyro` | `geometry_msgs/Vector3Stamped` | rad/s | 150 Hz |
| `imu/data_raw` | `sensor_msgs/Imu` | m/s², rad/s | 150 Hz |

- The tachometers are optical slot sensors: **they cannot tell the direction of rotation**, the
  velocity is always ≥ 0.
- `ultrasonic/range` is `+inf` when there is no echo (nothing within `max_range`), as REP 117
  specifies.

## Tachometers — node `tachometers`

Each IR1/IR2 edge is counted with a GPIO interrupt. At `rate_hz` it computes

```
ω_raw = 2π · (new edges / edges_per_rev) / dt        edges_per_rev = slots × 2
ω[k]  = alpha · ω_raw + (1 − alpha) · ω[k−1]         (exponential low-pass)
```

| Parameter | Value | Note |
|---|---|---|
| `pin_left` / `pin_right` | 12 / 7 | IR2 / IR1 |
| `slots` | 20 | Slots of the encoder disk |
| `both_edges` | `true` | Counts rising and falling edges (40 edges per revolution) |
| `rate_hz` | 150.0 | Sampling and publishing rate |
| `alpha` | 0.05 | Time constant τ ≈ dt·(1−α)/α ≈ 0.13 s at 150 Hz |
| `bouncetime_ms` | 0 | Debounce (0 = off) |

At 150 Hz each period sees very few edges (one edge is ~24 rad/s), so `ω_raw` is very stepped:
the filter needs a small `alpha`. A larger `alpha` responds faster but is noisier.

## Ultrasonic — node `ultrasonic`

Each period it fires a 10 µs pulse, measures the echo width and converts it to meters
(`d = t · 343 / 2`). Readings outside `[min_range, max_range]` or without an echo are `+inf`. The
output is the median of the last `window` readings, which removes isolated spikes. The first
reading after startup is discarded.

| Parameter | Value | Note |
|---|---|---|
| `pin_trigger` / `pin_echo` | 29 / 31 | |
| `rate_hz` | 30.0 | Sampling and publishing rate |
| `window` | 1 | Median samples (odd). 1 = raw readings: `navigation_node`'s SafetyGate already takes the median of 3, and a second median would add ~66 ms to the obstacle stop |
| `min_range` / `max_range` | 0.02 / 4.0 m | |
| `field_of_view` | 0.26 rad | ~15° |
| `frame_id` | `ultrasonic_link` | |

> At 30 Hz (33 ms between pulses) a distant echo of the previous pulse can arrive late and give a
> false reading; the median filters it out. The HC-SR04 maker recommends ≥ 60 ms between pulses.
> With `window: 1` that median is the one in `navigation_node` (3 readings): see
> [SAFETY.md](SAFETY.md).

## IMU — node `imu`

MPU-6050 over I2C (`/dev/i2c-1`, address 0x68) with `smbus2`. On the Pi, I2C must be enabled
(`dtparam=i2c_arm=on`, or `raspi-config` → Interface Options → I2C).

### Mounting

| Sensor axis | Points | Robot axis (REP 103) |
|---|---|---|
| x | forward | x (forward) |
| y | up | z (up) |
| z | right | −y (the robot's y points left) |

This is the y ↔ z swap, with the sign a right-handed frame requires: a pure swap would give a
mirrored frame. It is a +90° rotation about x: `mount_rpy = [π/2, 0, 0]`.

The IMU is at `mount_xyz = [0, 0, 0.07]` m from `base_link`: 7 cm up (along the sensor's y axis,
which is the robot's z), with x = 0 and y = 0. The node publishes that transform as the static TF
`base_link → imu_link`.

It also publishes the TF `odom → base_link` with the Mahony orientation at `tf_rate_hz` (30 Hz).
The translation is always 0: there is no odometry, so this TF only shows the attitude (RViz).

### Processing (each sample, at `rate_hz`)

1. **Raw**: acceleration and angular velocity as read, in m/s² and rad/s, in the sensor axes
   (`imu_link`).
2. **Gyro bias**: at startup it averages `calibration_samples` readings (~2 s) and subtracts
   them. **The robot must be still when the node starts.**
3. **Robot axes**: acceleration and angular velocity are rotated with `mount_rpy`.
4. **Lever arm**: since the IMU is not at the origin, it also measures α × r + ω × (ω × r)
   (tangential and centripetal). Being 7 cm up, it only matters for roll and pitch rotations
   (bumps, braking); turning in place (yaw) does not move it. These terms are subtracted to get
   the acceleration of the `base_link` origin. α = dω/dt is the low-pass filtered derivative of
   the angular velocity (`angular_accel_alpha`).
5. **Mahony**: integrates the gyro and corrects roll and pitch with the gravity measured by the
   accelerometer (gains `mahony_kp`, `mahony_ki`). Without a magnetometer the **yaw drifts**: it
   starts at 0 and is relative to the orientation at startup.
6. **World frame**: `imu/acc` and `imu/gyro` are rotated to the world frame
   (`world_frame = odom`) with the estimated orientation. Gravity is subtracted from `imu/acc`, so
   it is the linear acceleration: ≈ 0 with the robot still.

| Topic | Frame (`frame_id`) | Content |
|---|---|---|
| `imu/raw_acc`, `imu/raw_gyro` | `imu_link` | Direct reading, no bias removal or rotation |
| `imu/orientation` | `odom` | Orientation of `base_link` in the world (Mahony) |
| `imu/orientation_euler` | `odom` | The same orientation as angles: `x` = roll, `y` = pitch, `z` = yaw, in rad (ZYX convention; pitch within ±π/2) |
| `imu/acc` | `odom` | Linear acceleration of the robot origin, gravity removed |
| `imu/gyro` | `odom` | Angular velocity of the robot in the world |
| `imu/data_raw` | `base_link` | Acceleration and angular velocity rotated to robot axes (mounting only): gyro bias **not** removed, no lever-arm compensation, no orientation (`orientation_covariance[0] = -1`). Input of `navigation_node`, which calibrates the bias in WAIT and runs its own Mahony filter ([navigation.md](navigation.md)) |

| Parameter | Value | Note |
|---|---|---|
| `i2c_bus` / `address` | 1 / 104 (0x68) | 105 (0x69) if AD0 is high |
| `rate_hz` | 150.0 | Sampling and publishing rate |
| `accel_range_g` | 4 | ±2, 4, 8, 16 g |
| `gyro_range_dps` | 500 | ±250, 500, 1000, 2000 °/s |
| `dlpf_hz` | 44 | MPU-6050 internal digital filter (below Nyquist at 150 Hz) |
| `mahony_kp` / `mahony_ki` | 1.0 / 0.0 | Higher `kp` = trusts the accelerometer more |
| `calibration_samples` | 300 | 0 = no calibration |
| `angular_accel_alpha` | 0.1 | Low-pass of dω/dt |
| `mount_rpy` | [π/2, 0, 0] | Sensor → robot rotation |
| `mount_xyz` | [0, 0, 0.07] m | IMU position in `base_link` (7 cm up) |
| `base_frame` / `imu_frame` / `world_frame` | `base_link` / `imu_link` / `odom` | |
| `tf_rate_hz` | 30.0 | TF `odom → base_link` (rotation only); 0 = off |

## Tests

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest python3 -m pytest src/sensores/test
```

They test the filters (Mahony included), the MPU-6050 driver and the `imu` node with a simulated
sensor: robot still (identity orientation, `imu/acc` ≈ 0) and turning in place at 2 rad/s
(`imu/gyro` ≈ (0, 0, 2), yaw ≈ 2 rad after 1 s). Also the Euler conversion and the lever-arm
compensation in roll and pitch. No hardware needed.
