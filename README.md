# robotbox — workspace ROS 2

Workspace ROS 2 (distribución **Lyrical**) del robot *robotbox*. Corre en una Raspberry Pi 4
con un [SBC MotorShield](https://github.com/sbcshop/MotorShield):

| Servicio | Qué hace | Documentación |
|---|---|---|
| `camera` | Webcam USB (Logitech C270, calibrada) en MJPG a 30 fps con `usb_cam`, configurada desde `config/` | [docs/camera.md](docs/camera.md) |
| `motor` | Paquete `motor`: PWM y habilitación de los motores izquierdo y derecho | [docs/motor.md](docs/motor.md) |
| `sensors` | Paquete `sensores`: velocidad angular de cada rueda (tacómetros IR), distancia del ultrasónico e IMU MPU-6050 | [docs/sensors.md](docs/sensors.md) |
| `control` | Paquete `control`: `cmd_vel` → cinemática inversa → PWM (ruedas en lazo abierto, giro corregido con el gyro), y odometría con la orientación de la IMU (`odom` + TF) | [docs/control.md](docs/control.md) |
| `localization` | Paquete `localizacion`: corrige la deriva de la odometría con la cámara (ORB, bag of words con KD-tree, triangulación y PnP) → TF `map → odom` | [docs/localization.md](docs/localization.md) |
| `navigation` | Paquete `navegacion`: grid log-odds (ultrasónico + puntos de la cámara), A*/D* Lite, regulated pure pursuit, recuperaciones y exploración → `cmd_vel` | [docs/navigation.md](docs/navigation.md) |

## Estructura

```
ros_ws/
├── Dockerfile                       ← imagen ROS 2 (compila usb_cam y los paquetes de src/; CMD = cámara)
├── docker-compose.yml               ← servicios camera, sensors, motor, control, localization y navigation
├── docker/entrypoint.sh
├── docker/detect_devices.sh
├── config/usb_cam.yaml              ← parámetros de usb_cam
├── config/webcam_calibration.yaml   ← matriz K y distorsión (640×360)
├── docs/camera.md
├── docs/control.md
├── docs/localization.md
├── docs/motor.md
├── docs/navigation.md
├── docs/sensors.md
├── rviz/robotbox.rviz               ← configuración de RViz2 (mapa, plan, odometría, localización, cámara)
├── src/control/                     ← paquete ament_python
│   ├── control/base_controller.py   ← nodo base_controller
│   ├── control/kinematics.py        ← cinemática diferencial y odometría
│   ├── control/pid.py               ← PID (lazo de giro) y feed-forward (ruedas)
│   ├── config/control.yaml
│   ├── launch/control.launch.py
│   └── test/                        ← test_kinematics.py, test_pid.py, test_base_controller.py
├── src/localizacion/                ← paquete ament_python
│   ├── localizacion/visual_localizer.py ← nodo visual_localizer
│   ├── localizacion/localizer.py    ← keyframes, triangulación, PnP y corrección map → odom
│   ├── localizacion/features.py     ← ORB (FAST score)
│   ├── localizacion/vocabulary.py   ← bag of words con KD-tree (FLANN) e índice invertido
│   ├── localizacion/geometry.py     ← SE2, cámara, triangulación y PnP
│   ├── config/localization.yaml
│   ├── launch/localization.launch.py
│   └── test/                        ← sim.py (habitación renderizada) y pruebas
├── src/motor/                       ← paquete ament_python
│   ├── motor/motor_driver.py        ← nodo motor_driver
│   ├── config/motor.yaml
│   ├── launch/motor.launch.py
│   └── test/test_motor_driver.py
├── src/navegacion/                  ← paquete ament_python
│   ├── navegacion/navigator.py      ← nodo navigator
│   ├── navegacion/grid.py           ← grid log-odds, campo de distancias e inflado
│   ├── navegacion/astar.py          ← A* (costes enteros, grafo compartido)
│   ├── navegacion/dstar_lite.py     ← D* Lite (replanificación incremental)
│   ├── navegacion/pathutils.py      ← objetivo a celda libre, suavizado any-angle
│   ├── navegacion/follower.py       ← regulated pure pursuit y chequeo de colisiones
│   ├── navegacion/dwa.py            ← Dynamic Window Approach (alternativa)
│   ├── navegacion/recovery.py       ← recuperaciones (retroceder, girar, limpiar)
│   ├── navegacion/exploration.py    ← exploración por fronteras
│   ├── navegacion/planner_worker.py ← planificador en su propio hilo
│   ├── config/navigation.yaml
│   ├── launch/navigation.launch.py
│   └── test/                        ← pruebas unitarias y del nodo con un mundo simulado (navsim.py)
├── src/navegacion_interfaces/       ← paquete ament_cmake: acción NavigateTo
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
docker compose pull                  # imagen arm64 precompilada de ghcr.io (sin compilar en la Pi)
docker compose up -d camera sensors motor control localization navigation
docker compose logs -f camera sensors motor control localization navigation
docker compose down
```

La imagen `ghcr.io/ricardo964/robotbox:latest` se compila en el PC para arm64 y se sube al
registro de GitHub, así la Pi sólo la descarga:

```bash
docker buildx build --platform linux/arm64 -t ghcr.io/ricardo964/robotbox:latest --push .
```

Si el paquete de ghcr.io es privado, la Pi necesita `docker login ghcr.io` (usuario de GitHub y
un token con `read:packages`). `docker compose build` sigue compilándola localmente.

Los archivos de `config/` se montan en el contenedor de la cámara: tras editarlos basta con
`docker compose restart camera`. Los parámetros de `sensors` están en
`src/sensores/config/sensors.yaml`, los de `motor` en `src/motor/config/motor.yaml` y los de
`control` en `src/control/config/control.yaml` y los de `navigation` en
`src/navegacion/config/navigation.yaml`; requieren recompilar la imagen.

## Visualización (RViz2)

Desde el PC, en la misma red y con el mismo `ROS_DOMAIN_ID` que la Pi:

```bash
rviz2 -d rviz/robotbox.rviz
```

Muestra en el frame `map`:
- **TF:** `map → odom → base_link`.
- **Navegación:** el grid de ocupación (`/map`) y el plan A* (`/plan`). El costmap viene desactivado; actívalo en el panel.
- **Odometría:** cruda (`/odom`, naranja, deriva) y corregida (`/localization/odometry`, azul).
- **Localización:** la medida de la cámara (`/localization/camera_pose`, amarillo) y los puntos del mapa visual.
- **Cámara:** la imagen de `/camera/image_raw`.

La herramienta **2D Goal Pose** publica en `/goal_pose`: un clic en el mapa envía al robot a ese
punto.

Sin `localization`, el frame `map` no existe: cambia *Fixed Frame* a `odom`.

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
| `odom` (+ TF `odom → base_link`) | `nav_msgs/Odometry` | Odometría: velocidad comandada + orientación de la IMU (`control`), 50 Hz |
| `motor/pwm_*`, `motor/en_*` | `std_msgs/Float64`, `Bool` | Publicados por `control` hacia `motor`, 50 Hz |
| `cmd_vel` | `geometry_msgs/Twist` | Publicado por `navigation` mientras navega, 20 Hz |
| `map`, `costmap` | `nav_msgs/OccupancyGrid` | Grid de ocupación y costes inflados (`navigation`), 1 Hz |
| `plan` | `nav_msgs/Path` | Trayectoria actual (`navigation`) |
| `navigation/status` | `std_msgs/String` | `idle`, `planning`, `following`, `rotating`, `recovering: …`, `reached`, `explored`, `failed: …` |

Suscritos:

| Tópico | Tipo | Contenido |
|---|---|---|
| `cmd_vel` (`control`) | `geometry_msgs/Twist` | `linear.x` m/s, `angular.z` rad/s; hay que publicarlo de forma continua (timeout 0.5 s) |
| `control/speed_limit` (`control`) | `std_msgs/Float64` | Límite de velocidad en tiempo real, % (0..100) |
| `target` (`navigation`) | `geometry_msgs/Vector3` | Objetivo relativo al robot: `x` adelante, `y` izquierda (m), `z` = giro (rad) |
| `goal_pose` (`navigation`) | `geometry_msgs/PoseStamped` | Objetivo absoluto en `odom` (RViz "2D Goal Pose") |
| `navigation/cancel` (`navigation`) | `std_msgs/Empty` | Cancela la navegación (y la exploración) |
| `navigation/explore` (`navigation`) | `std_msgs/Empty` | Explora: va a las fronteras hasta que no quedan |
| `navigate_to` (`navigation`) | acción `navegacion_interfaces/NavigateTo` | Objetivo con feedback, resultado y cancelación |

Suscritos (`motor`):

| Tópico | Tipo | Contenido |
|---|---|---|
| `motor/pwm_left`, `motor/pwm_right` | `std_msgs/Float64` | % de PWM, −100..100 (signo = sentido) |
| `motor/en_left`, `motor/en_right` | `std_msgs/Bool` | Habilitar cada motor (arrancan deshabilitados) |
