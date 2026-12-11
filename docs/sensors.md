# Paquete `sensores`

Paquete `ament_python` con los sensores del robot: los del
[SBC MotorShield](https://github.com/sbcshop/MotorShield), leídos con `RPi.GPIO` (numeración
**BOARD**), y la IMU MPU-6050 por I2C:

| Sensor | Pines | Nodo | Filtro | Tópico |
|---|---|---|---|---|
| IR2, tacómetro rueda izquierda | 12 | `tachometers` | Pasa-bajos exponencial | `wheel/left/angular_velocity` |
| IR1, tacómetro rueda derecha | 7 | `tachometers` | Pasa-bajos exponencial | `wheel/right/angular_velocity` |
| Ultrasónico (HC-SR04) | trigger 29, echo 31 | `ultrasonic` | Mediana móvil | `ultrasonic/range` |
| IMU MPU-6050 | I2C bus 1, dirección 0x68 | `imu` | Mahony | `imu/*` |

En la imagen Docker, `RPi.GPIO` lo da `python3-rpi-lgpio` (la misma API sobre `lgpio`), que usa
`/dev/gpiochip0`. Esta librería identifica la placa leyendo `/proc/device-tree`, que Docker oculta,
así que el contenedor recibe el código de revisión de la Pi en `RPI_LGPIO_REVISION`:
`docker/detect_devices.sh` lo escribe en `.env` (por defecto `c03115`, Pi 4B 4 GB rev 1.5).

## Lanzar

```bash
./docker/detect_devices.sh > .env    # incluye RPI_LGPIO_REVISION
docker compose up -d sensors
docker compose logs -f sensors
```

Equivale a `ros2 launch sensores sensors.launch.py`; el argumento `config` permite pasar otro YAML
(por defecto `share/sensores/config/sensors.yaml`).

## Tópicos

| Tópico | Tipo | Unidad | Frecuencia |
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

- Los tacómetros son ópticos de ranura: **no detectan el sentido de giro**, la velocidad siempre es ≥ 0.
- `ultrasonic/range` vale `+inf` cuando no hay eco (nada dentro de `max_range`), según REP 117.

## Tacómetros — nodo `tachometers`

Cada flanco de IR1/IR2 se cuenta con una interrupción GPIO. A `rate_hz` se calcula

```
ω_raw = 2π · (flancos nuevos / flancos_por_vuelta) / dt        flancos_por_vuelta = slots × 2
ω[k]  = alpha · ω_raw + (1 − alpha) · ω[k−1]                   (pasa-bajos exponencial)
```

| Parámetro | Valor | Nota |
|---|---|---|
| `pin_left` / `pin_right` | 12 / 7 | IR2 / IR1 |
| `slots` | 20 | Ranuras del disco |
| `both_edges` | `true` | Cuenta subida y bajada (40 flancos por vuelta) |
| `rate_hz` | 150.0 | Frecuencia de muestreo y publicación |
| `alpha` | 0.05 | Constante de tiempo τ ≈ dt·(1−α)/α ≈ 0.13 s a 150 Hz |
| `bouncetime_ms` | 0 | Antirrebote (0 = desactivado) |

A 150 Hz cada periodo ve muy pocos flancos (un flanco equivale a ~24 rad/s), así que `ω_raw` es
muy escalonado: el filtro necesita un `alpha` pequeño. Subir `alpha` responde más rápido pero con
más ruido.

## Ultrasónico — nodo `ultrasonic`

Cada periodo dispara un pulso de 10 µs, mide el ancho del eco y lo convierte a metros
(`d = t · 343 / 2`). Lecturas fuera de `[min_range, max_range]` o sin eco son `+inf`. La salida es
la mediana de las últimas `window` lecturas, que elimina picos aislados. La primera lectura tras
arrancar se descarta.

| Parámetro | Valor | Nota |
|---|---|---|
| `pin_trigger` / `pin_echo` | 29 / 31 | |
| `rate_hz` | 30.0 | Frecuencia de muestreo y publicación |
| `window` | 5 | Muestras de la mediana (impar) |
| `min_range` / `max_range` | 0.02 / 4.0 m | |
| `field_of_view` | 0.26 rad | ~15° |
| `frame_id` | `ultrasonic_link` | |

> A 30 Hz (33 ms entre disparos) un eco lejano del disparo anterior puede llegar tarde y dar una
> lectura falsa; la mediana lo filtra. El fabricante del HC-SR04 recomienda ≥ 60 ms entre disparos.

## IMU — nodo `imu`

MPU-6050 por I2C (`/dev/i2c-1`, dirección 0x68) con `smbus2`. En la Pi el I2C tiene que estar
activado (`dtparam=i2c_arm=on`, o `raspi-config` → Interface Options → I2C).

### Montaje

| Eje del sensor | Apunta a | Eje del robot (REP 103) |
|---|---|---|
| x | adelante | x (adelante) |
| y | arriba | z (arriba) |
| z | derecha | −y (y del robot apunta a la izquierda) |

Es el intercambio y ↔ z, con el signo que exige un sistema de mano derecha: un intercambio puro
daría un sistema espejado. Equivale a girar +90° alrededor de x: `mount_rpy = [π/2, 0, 0]`.

La IMU está en `mount_xyz = [0, 0, 0.07]` m respecto a `base_link`: 7 cm hacia arriba (sobre el
eje y del sensor, que es el z del robot), con x = 0 e y = 0. El nodo publica esa transformación como TF estática
`base_link → imu_link`.

### Procesamiento (cada muestra, a `rate_hz`)

1. **Raw**: aceleración y giro leídos, en m/s² y rad/s, en los ejes del sensor (`imu_link`).
2. **Bias del giroscopio**: al arrancar promedia `calibration_samples` lecturas (~2 s) y las
   resta. **El robot tiene que estar quieto al arrancar el nodo.**
3. **Ejes del robot**: rota aceleración y giro con `mount_rpy`.
4. **Brazo de palanca**: como la IMU no está en el origen, mide además α × r + ω × (ω × r)
   (tangencial y centrípeta). Al estar 7 cm arriba, solo afecta a los giros de roll y pitch
   (baches, frenadas); girar sobre sí mismo (yaw) no la mueve. Se restan para obtener la aceleración del origen de `base_link`.
   α = dω/dt se calcula derivando el giro y filtrándolo (`angular_accel_alpha`).
5. **Mahony**: integra el giro y corrige roll y pitch con la gravedad que mide el
   acelerómetro (ganancias `mahony_kp`, `mahony_ki`). Sin magnetómetro, el **yaw deriva**:
   parte de 0 y es relativo a la orientación al arrancar.
6. **Respecto a la orientación**: `imu/acc` y `imu/gyro` se rotan al marco mundo
   (`world_frame = odom`) con la orientación estimada. A `imu/acc` se le resta la gravedad, así
   que es la aceleración lineal: ≈ 0 con el robot quieto.

| Tópico | Marco (`frame_id`) | Contenido |
|---|---|---|
| `imu/raw_acc`, `imu/raw_gyro` | `imu_link` | Lectura directa, sin bias ni rotación |
| `imu/orientation` | `odom` | Orientación de `base_link` en el mundo (Mahony) |
| `imu/orientation_euler` | `odom` | La misma orientación en ángulos: `x` = roll, `y` = pitch, `z` = yaw, en rad (convención ZYX; pitch en ±π/2) |
| `imu/acc` | `odom` | Aceleración lineal del origen del robot, sin gravedad |
| `imu/gyro` | `odom` | Velocidad angular del robot en el mundo |

| Parámetro | Valor | Nota |
|---|---|---|
| `i2c_bus` / `address` | 1 / 104 (0x68) | 105 (0x69) si AD0 está en alto |
| `rate_hz` | 150.0 | Frecuencia de muestreo y publicación |
| `accel_range_g` | 4 | ±2, 4, 8, 16 g |
| `gyro_range_dps` | 500 | ±250, 500, 1000, 2000 °/s |
| `dlpf_hz` | 44 | Filtro digital interno del MPU-6050 (por debajo de Nyquist a 150 Hz) |
| `mahony_kp` / `mahony_ki` | 1.0 / 0.0 | Más `kp` = confía más en el acelerómetro |
| `calibration_samples` | 300 | 0 = sin calibración |
| `angular_accel_alpha` | 0.1 | Pasa-bajos de dω/dt |
| `mount_rpy` | [π/2, 0, 0] | Rotación sensor → robot |
| `mount_xyz` | [0, 0, 0.07] m | Posición de la IMU en `base_link` (7 cm arriba) |
| `base_frame` / `imu_frame` / `world_frame` | `base_link` / `imu_link` / `odom` | |

## Pruebas

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest python3 -m pytest src/sensores/test
```

Prueban los filtros (incluido Mahony), el driver del MPU-6050 y el nodo `imu` con un sensor
simulado: robot quieto (orientación identidad, `imu/acc` ≈ 0) y girando sobre sí mismo a
2 rad/s (`imu/gyro` ≈ (0, 0, 2), yaw ≈ 2 rad en 1 s). También la conversión a Euler y la
compensación del brazo de palanca en roll y pitch. No necesitan hardware.
