# robotbox — workspace ROS 2

Workspace ROS 2 (distribución **Lyrical**) del robot *robotbox*. Corre en una Raspberry Pi 4
con un [SBC MotorShield](https://github.com/sbcshop/MotorShield):

| Servicio | Qué hace | Documentación |
|---|---|---|
| `camera` | Webcam USB (Logitech C270, calibrada) en MJPG a 30 fps con `usb_cam`, configurada desde `config/` | [docs/camera.md](docs/camera.md) |
| `motor` | Paquete `motor`: PWM y habilitación de los motores izquierdo y derecho | [docs/motor.md](docs/motor.md) |
| `sensors` | Paquete `sensores`: velocidad angular de cada rueda (tacómetros IR), distancia del ultrasónico e IMU MPU-6050 | [docs/sensors.md](docs/sensors.md) |

## Estructura

```
ros_ws/
├── Dockerfile                       ← imagen ROS 2 (compila usb_cam, sensores y motor; CMD = cámara)
├── docker-compose.yml               ← servicios camera, sensors y motor
├── docker/entrypoint.sh
├── docker/detect_devices.sh
├── config/usb_cam.yaml              ← parámetros de usb_cam
├── config/webcam_calibration.yaml   ← matriz K y distorsión (640×360)
├── docs/camera.md
├── docs/motor.md
├── docs/sensors.md
├── src/motor/                       ← paquete ament_python
│   ├── motor/motor_driver.py        ← nodo motor_driver
│   ├── config/motor.yaml
│   ├── launch/motor.launch.py
│   └── test/test_motor_driver.py
└── src/sensores/                    ← paquete ament_python
    ├── sensores/tachometers.py      ← nodo tachometers (IR1, IR2)
    ├── sensores/ultrasonic.py       ← nodo ultrasonic
    ├── sensores/imu.py              ← nodo imu (MPU-6050)
    ├── sensores/mpu6050.py          ← driver I2C
    ├── sensores/filters.py          ← pasa-bajos exponencial, mediana y Mahony
    ├── sensores/rotations.py        ← cuaterniones y rotaciones
    ├── config/sensors.yaml
    ├── launch/sensors.launch.py
    └── test/                        ← test_filters.py, test_imu.py
```

## Docker

```bash
cd ~/Desktop/robotbox/ros_ws
./docker/detect_devices.sh > .env    # webcam /dev/videoN y revisión de la Pi
docker compose build
docker compose up -d camera sensors motor
docker compose logs -f camera sensors motor
docker compose down
```

Para la Pi se puede construir en el PC:
`docker buildx build --platform linux/arm64 -t robotbox:latest --load .`

Los archivos de `config/` se montan en el contenedor de la cámara: tras editarlos basta con
`docker compose restart camera`. Los parámetros de `sensors` están en
`src/sensores/config/sensors.yaml` y los de `motor` en `src/motor/config/motor.yaml`; ambos
requieren `docker compose build`.

## Tópicos

Publicados:

| Tópico | Tipo | Contenido |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | Imagen 640×360 rgb8 (30 fps) |
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | Matriz K, distorsión D, R, P |
| `wheel/left/angular_velocity` | `std_msgs/Float64` | Rueda izquierda, rad/s (≥ 0), 150 Hz |
| `wheel/right/angular_velocity` | `std_msgs/Float64` | Rueda derecha, rad/s (≥ 0), 150 Hz |
| `ultrasonic/range` | `sensor_msgs/Range` | Distancia en metros, 30 Hz |
| `imu/raw_acc`, `imu/raw_gyro` | `geometry_msgs/Vector3Stamped` | IMU en ejes del sensor, 150 Hz |
| `imu/orientation` | `geometry_msgs/QuaternionStamped` | Orientación del robot (Mahony), 150 Hz |
| `imu/orientation_euler` | `geometry_msgs/Vector3Stamped` | Roll (x), pitch (y), yaw (z) en rad, 150 Hz |
| `imu/acc`, `imu/gyro` | `geometry_msgs/Vector3Stamped` | Aceleración lineal y giro en el marco mundo, 150 Hz |

Suscritos (`motor`):

| Tópico | Tipo | Contenido |
|---|---|---|
| `motor/pwm_left`, `motor/pwm_right` | `std_msgs/Float64` | % de PWM, −100..100 (signo = sentido) |
| `motor/en_left`, `motor/en_right` | `std_msgs/Bool` | Habilitar cada motor (arrancan deshabilitados) |
