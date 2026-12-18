# robotbox — ROS 2 workspace

ROS 2 workspace (**Lyrical** distribution) of the *robotbox* robot. It runs on a Raspberry Pi 4
with an [SBC MotorShield](https://github.com/sbcshop/MotorShield) and a USB webcam. It holds the
drivers (camera, sensors, motors) and the autonomy layer: navigation with the ultrasonic safety
stop, ArUco landmark detection and `.aru` missions.

| Service | What it does | Documentation |
|---|---|---|
| `camera` | USB webcam (Logitech C270, calibrated) in MJPG at 30 fps with `usb_cam`, configured from `config/` | [docs/camera.md](docs/camera.md) |
| `sensors` | `sensores` package: publishes each wheel's angular velocity (IR tachometers), the ultrasonic range and the MPU-6050 IMU | [docs/sensors.md](docs/sensors.md) |
| `motor` | `motor` package: subscribes to the PWM and enable commands of the left and right motors | [docs/motor.md](docs/motor.md) |
| `autonomy` | `navigation` (Mahony, heading PID, WAIT/RUNNING, ultrasonic safety stop, the only writer to the motors), `aruco_processing` (ArUco distance and bearing) and `mission` (`.aru` mission language) | [docs/navigation.md](docs/navigation.md), [docs/aruco.md](docs/aruco.md), [docs/mission.md](docs/mission.md), [docs/SAFETY.md](docs/SAFETY.md), [LANGUAGE.md](src/mission/LANGUAGE.md) |

## Layout

```
ros_ws/
├── Dockerfile                       ← ROS 2 image (builds usb_cam and the packages in src/)
├── docker-compose.yml               ← camera, sensors, motor and autonomy services
├── docker/entrypoint.sh
├── docker/detect_devices.sh         ← writes the webcam device and the Pi revision to .env
├── config/usb_cam.yaml              ← usb_cam parameters
├── config/webcam_calibration.yaml   ← K matrix and distortion (640×360)
├── docs/camera.md
├── docs/motor.md
├── docs/sensors.md
├── docs/navigation.md               ← navigation_node, PID tuning guide
├── docs/aruco.md                    ← aruco_processing_node, marker size check
├── docs/mission.md                  ← mission_node
├── docs/SAFETY.md                   ← ultrasonic safety stop, limits, bench test
├── src/robot_interfaces/            ← ament_cmake: ArucoDetection(Array), NavCommand, NavState, MissionStatus
├── src/navigation/                  ← ament_python: navigation_node (+ pure logic, pytest)
├── src/aruco_processing/            ← ament_python: aruco_processing_node
├── src/mission/                     ← ament_python: mission_node, aru_check, LANGUAGE.md, missions/*.aru
├── src/robotbox_bringup/            ← launch files (robot, autonomy) and config/safety.yaml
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
./docker/detect_devices.sh > .env    # webcam /dev/videoN and Pi revision
docker compose pull                  # prebuilt arm64 image from ghcr.io (no build on the Pi)
docker compose up -d camera sensors motor autonomy
docker compose logs -f camera sensors motor autonomy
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
`src/motor/config/motor.yaml`; changing them requires rebuilding the image. The camera files in
`config/` and the missions in `src/mission/missions/` are mounted into the containers: editing
them needs no rebuild.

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
| `imu/data_raw` | `sensor_msgs/Imu` | IMU in `base_link` axes, gyro bias not removed (input of `navigation_node`), 150 Hz |
| static TF `base_link → imu_link` | | IMU mounting |

Subscribed (`motor`):

| Topic | Type | Content |
|---|---|---|
| `motor/pwm_left`, `motor/pwm_right` | `std_msgs/Float64` | PWM %, −100..100 (sign = direction); must be published continuously (0.5 s timeout) |
| `motor/en_left`, `motor/en_right` | `std_msgs/Bool` | Enable each motor (they start disabled) |

Published (`camera`):

| Topic | Type | Content |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | 640×360 rgb8 image (30 fps) |
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | K matrix, distortion D, R, P |

Autonomy (`autonomy`):

| Topic | Type | Content |
|---|---|---|
| `nav/command` | `robot_interfaces/NavCommand` | Set-point: stop, hold heading, turn in place |
| `nav/control` | `std_msgs/String` | `start`, `start_mission`, `stop`, `estop`, `reset` |
| `nav/state` | `robot_interfaces/NavState` | WAIT/RUNNING, yaw, `turn_done`, front distance, obstacle stop, `wait_reason` |
| `aruco/detections` | `robot_interfaces/ArucoDetectionArray` | Id, distance, bearing, centering error, in-plane rotation per marker |
| `mission/control` | `std_msgs/String` | `load <path>`, `start`, `pause`, `resume`, `stop`, `estop` |
| `mission/status` | `robot_interfaces/MissionStatus` | Mission state, instruction and source line, distances, errors |

Run a mission:

```bash
ros2 topic pub --once /mission/control std_msgs/String "data: 'load /missions/example.aru'"
ros2 topic pub --once /mission/control std_msgs/String "data: start"
```

Tests without hardware (each package): `cd src/<package> && python3 -m pytest -q test`.
