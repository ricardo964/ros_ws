# robotbox — ROS 2 workspace

ROS 2 workspace (**Lyrical** distribution) of the *robotbox* robot. It runs on a Raspberry Pi 4
with an [SBC MotorShield](https://github.com/sbcshop/MotorShield). It only holds the drivers: the
sensors publish their readings and the motors subscribe to their commands.

| Service | What it does | Documentation |
|---|---|---|
| `sensors` | `sensores` package: publishes each wheel's angular velocity (IR tachometers), the ultrasonic range and the MPU-6050 IMU | [docs/sensors.md](docs/sensors.md) |
| `motor` | `motor` package: subscribes to the PWM and enable commands of the left and right motors | [docs/motor.md](docs/motor.md) |

## Layout

```
ros_ws/
├── Dockerfile                       ← ROS 2 image (builds the packages in src/)
├── docker-compose.yml               ← sensors and motor services
├── docker/entrypoint.sh
├── docker/detect_devices.sh         ← writes the Pi revision to .env
├── docs/motor.md
├── docs/sensors.md
├── src/motor/                       ← ament_python package
│   ├── motor/motor_driver.py        ← motor_driver node
│   ├── config/motor.yaml
│   ├── launch/motor.launch.py
│   └── test/test_motor_driver.py
└── src/sensores/                    ← ament_python package
    ├── sensores/tachometers.py      ← tachometers node (IR1, IR2)
    ├── sensores/ultrasonic.py       ← ultrasonic node
    ├── sensores/imu.py              ← imu node (MPU-6050)
    ├── sensores/mpu6050.py          ← I2C driver
    ├── sensores/filters.py          ← exponential low-pass, median and Mahony
    ├── sensores/rotations.py        ← quaternions and rotations
    ├── config/sensors.yaml
    ├── launch/sensors.launch.py
    └── test/                        ← test_filters.py, test_imu.py
```

## Docker

```bash
cd ~/Desktop/robotbox/ros_ws
./docker/detect_devices.sh > .env    # Pi revision
docker compose pull                  # prebuilt arm64 image from ghcr.io (no build on the Pi)
docker compose up -d sensors motor
docker compose logs -f sensors motor
docker compose down
```

The `ghcr.io/ricardo964/robotbox:latest` image is built on the PC for arm64 and pushed to
GitHub's registry, so the Pi only pulls it:

```bash
docker buildx build --platform linux/arm64 -t ghcr.io/ricardo964/robotbox:latest --push .
```

If the ghcr.io package is private, the Pi needs `docker login ghcr.io` (GitHub user and a token
with `read:packages`). `docker compose build` still builds it locally.

The `sensors` parameters are in `src/sensores/config/sensors.yaml` and the `motor` ones in
`src/motor/config/motor.yaml`; changing them requires rebuilding the image.

## Topics

Published (`sensors`):

| Topic | Type | Content |
|---|---|---|
| `wheel/left/angular_velocity` | `std_msgs/Float64` | Left wheel, rad/s (≥ 0), 150 Hz (node off by default: `tachometers:=true`) |
| `wheel/right/angular_velocity` | `std_msgs/Float64` | Right wheel, rad/s (≥ 0), 150 Hz (same) |
| `ultrasonic/range` | `sensor_msgs/Range` | Distance in meters, 30 Hz |
| `imu/raw_acc`, `imu/raw_gyro` | `geometry_msgs/Vector3Stamped` | IMU in sensor axes, 150 Hz |
| `imu/orientation` | `geometry_msgs/QuaternionStamped` | Robot orientation (Mahony), 150 Hz |
| `imu/orientation_euler` | `geometry_msgs/Vector3Stamped` | Roll (x), pitch (y), yaw (z) in rad, 150 Hz |
| `imu/acc`, `imu/gyro` | `geometry_msgs/Vector3Stamped` | Linear acceleration and angular velocity in the world frame, 150 Hz |
| static TF `base_link → imu_link` | | IMU mounting |

Subscribed (`motor`):

| Topic | Type | Content |
|---|---|---|
| `motor/pwm_left`, `motor/pwm_right` | `std_msgs/Float64` | PWM %, −100..100 (sign = direction); must be published continuously (0.5 s timeout) |
| `motor/en_left`, `motor/en_right` | `std_msgs/Bool` | Enable each motor (they start disabled) |
