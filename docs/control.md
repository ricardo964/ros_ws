# Paquete `control`

Paquete `ament_python` con la **capa de control** del robot diferencial: cinemática inversa,
control de motores y odometría. No sabe nada de mapas ni de caminos: eso es la capa de
navegación. El contrato entre las dos capas es `cmd_vel` (entrada) y `odom` + TF (salida).

**Sin encoders:** los tacómetros no funcionan, así que no se usan. Nada mide la velocidad de
cada rueda, pero la IMU sí mide **cómo gira el robot**:

| Qué | Cómo |
|---|---|
| Velocidad de cada rueda | **Lazo abierto**: PWM = feed-forward de la consigna |
| Giro del robot | **Lazo cerrado con el giroscopio**: un PID sobre la velocidad de yaw corrige la ω comandada |
| Orientación (odometría) | **Sólo de la IMU** (yaw de Mahony). Deriva lentamente (no hay magnetómetro) |
| Posición (odometría) | Velocidad **comandada** integrada con la orientación de la IMU |

```
cmd_vel ──► límites ──► rampa ──► (v, ω_ref) ─┬───────────────────────────────► odometría (x, y)
                                               │          imu/gyro z                    ▲
                                               ▼              │                         │
                                  ω_ref + PID_yaw(ω_ref − gyro_z)          imu/orientation_euler z
                                               │                            (orientación)
                                               ▼                                        ▼
                          cinemática inversa ──► feed-forward ──► motor/pwm_*      odom + TF
```

Es un solo nodo, `base_controller`, que no toca hardware: habla por tópicos con `motor` y
`sensores`. La capa de navegación no cambia: sigue recibiendo `odom`.

## Geometría

| Parámetro | Valor |
|---|---|
| `wheel_radius` | 0.03 m (diámetro 0.06 m) |
| `wheel_separation` | 0.17 m (entre los puntos de apoyo de las ruedas) |

## Lanzar

```bash
docker compose up -d sensors motor control
docker compose logs -f control
```

Equivale a `ros2 launch control control.launch.py` (argumento `config` para otro YAML).
**El robot tiene que estar quieto al arrancar `sensors`**: la IMU calibra el giroscopio en ese
momento, y de ella dependen el lazo de giro y la orientación. Para moverlo a mano:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
# o con teclado:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Tópicos

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `cmd_vel` | entrada | `geometry_msgs/Twist` | `linear.x` (m/s) y `angular.z` (rad/s) |
| `imu/gyro` | entrada | `geometry_msgs/Vector3Stamped` | `z` = velocidad de yaw (rad/s), para el lazo de giro |
| `imu/orientation_euler` | entrada | `geometry_msgs/Vector3Stamped` | `z` = yaw (rad), para la orientación de la odometría |
| `control/speed_limit` | entrada | `std_msgs/Float64` | Límite en tiempo real, % de las velocidades máximas (0..100) |
| `motor/pwm_left`, `motor/pwm_right` | salida | `std_msgs/Float64` | % de PWM, −100..100 |
| `motor/en_left`, `motor/en_right` | salida | `std_msgs/Bool` | `true` mientras llegue `cmd_vel` |
| `odom` | salida | `nav_msgs/Odometry` | Pose en `odom`, velocidad en `base_link` |
| TF `odom → base_link` | salida | | Si `publish_tf` |
| `control/wheel_left/setpoint` (y `right`) | salida | `std_msgs/Float64` | Consigna de cada rueda, rad/s |
| `control/yaw_rate/setpoint`, `…/measured` | salida | `std_msgs/Float64` | ω pedida y medida por el gyro, para ajustar el lazo de giro |

`motor/pwm_*` y `motor/en_*` se publican en cada ciclo, porque el watchdog de `motor` necesita
un flujo continuo. Los tacómetros (`wheel/*/angular_velocity`) ya no se usan.

## Cinemática

```
inversa:  ω_l = (v − ω·L/2) / r        ω_r = (v + ω·L/2) / r
directa:  v = r·(ω_r + ω_l) / 2        ω = r·(ω_r − ω_l) / L
```

`cmd_vel` se limita a `max_linear_velocity` y `max_angular_velocity`, multiplicadas por el
`speed_limit` actual. Si una rueda supera `max_wheel_speed`, **las dos se escalan por el mismo
factor**: así el robot sigue la misma curva, pero más despacio. Después, la consigna de cada
rueda pasa por una rampa (`max_wheel_acceleration`).

## Ruedas en lazo abierto (feed-forward)

```
PWM = feedforward_gain · ω_rueda + feedforward_offset · signo(ω_rueda)        (0 si ω_rueda = 0)
```

- `feedforward_gain` ≈ 100 / velocidad de la rueda sin carga al 100 % de PWM (rad/s).
- `feedforward_offset` es el PWM con el que la rueda empieza a girar (zona muerta del motor).

Sin medida no hay corrección: la velocidad real depende de la batería, del peso y del suelo, y
la odometría hereda ese error.

## Lazo de giro con el giroscopio

```
ω_comandada = ω_ref + PID(ω_ref − gyro_z)        (limitada a ±yaw_max_correction)
```

Si un motor es más débil, al ir recto el robot gira; el gyro lo detecta y el PID empuja más la
rueda débil. Con un PI sobre la velocidad de giro, el robot **deja de girar** pero puede quedar
un pequeño desvío de rumbo, de ≈ perturbación / `yaw_ki` (unos 3° con un motor un 15 % más débil
y `yaw_ki` = 5). Al seguir una trayectoria, la capa de navegación corrige ese desvío.
El lazo también ayuda a girar en el sitio venciendo la zona muerta de los motores.

Con el robot parado (consignas a 0) el PWM es 0 y el PID se reinicia. Sin datos del gyro durante
`imu_timeout`, avisa y sigue en lazo abierto.

### Ajuste

Las ganancias se pueden cambiar en vivo mientras miras `rqt_plot`:

1. Con `yaw_kp = yaw_ki = 0` y un `cmd_vel` constante hacia adelante, ajusta
   `feedforward_gain` hasta que la velocidad real se parezca a la pedida (mide la distancia
   recorrida en un tiempo). Sube `feedforward_offset` hasta que arranque con consignas bajas.
2. Con un giro constante (`angular.z`), compara `control/yaw_rate/setpoint` con
   `control/yaw_rate/measured`. Sube `yaw_ki` hasta que coincidan sin oscilar y luego `yaw_kp`
   para responder más rápido.

> Los valores por defecto son un **punto de partida**, no un ajuste: dependen del motor, la
> batería y el peso del robot.

## Odometría

En cada ciclo (Δt = 1 / `rate_hz`):

```
Δs = v_ref·Δt                         (velocidad comandada tras límites y rampa)
Δθ = yaw_IMU(t) − yaw_IMU(t − Δt)     (o ω_ref·Δt si no llega la IMU)
x += Δs·cos(θ + Δθ/2)
y += Δs·sin(θ + Δθ/2)
θ += Δθ
```

- **Orientación:** sólo la IMU. Parte de 0 al arrancar y **deriva** lentamente (Mahony sin
  magnetómetro). Va una muestra por detrás de la IMU.
- **Posición:** si la velocidad real difiere de la pedida (batería baja, suelo, cuesta), el
  error se acumula. Si el robot está bloqueado, la odometría cree que avanza.
- **Por qué no se integra el acelerómetro:** la doble integración de un MPU-6050 deriva decenas
  de centímetros en pocos segundos.

La forma de corregir esta deriva es una referencia externa, por ejemplo **marcadores ArUco con
la cámara** (que ya está calibrada): un nodo de localización que publique `map → odom`. No
requiere cambiar este paquete ni el de navegación.

## Seguridad

| Situación | Reacción |
|---|---|
| Sin `cmd_vel` durante `cmd_vel_timeout` | Consignas a 0, PWM 0 y motores deshabilitados |
| Sin IMU durante `imu_timeout` | Lazo abierto (sin corrección de giro) y orientación integrada del comando |
| Nodo detenido | Publica PWM 0 y `en = false` |

Además, `motor` tiene su propio watchdog de 0.5 s.

## Velocidad máxima en tiempo real

Hay dos mecanismos, con propósitos distintos:

| | Parámetros `max_*` | Tópico `control/speed_limit` |
|---|---|---|
| Qué es | Lo que el robot **puede** hacer (límite físico y de configuración) | Lo que se le **permite** ahora (% de lo anterior) |
| Quién lo cambia | Una persona, al ajustar | Otro nodo: navegación, o seguridad con el ultrasónico |
| Cómo | `ros2 param set` / `rqt_reconfigure` | Publicar un `Float64` de 0 a 100 |
| Persistencia | Se pierde al reiniciar: copia los valores al YAML | Se mantiene hasta el siguiente mensaje, y vuelve a 100 % al reiniciar |

```bash
ros2 param set /base_controller max_linear_velocity 0.3        # con decimal: 0.3, no 1
ros2 topic pub --once /control/speed_limit std_msgs/msg/Float64 "{data: 50.0}"
ros2 run rqt_reconfigure rqt_reconfigure                        # deslizadores con los rangos
```

Velocidad efectiva = `max_*` × `speed_limit` / 100. Con 0 % el robot se detiene pero sigue
habilitado. Los cambios afectan al comando que ya se está ejecutando, sin esperar al siguiente
`cmd_vel`.

## Parámetros — `config/control.yaml`

Los marcados con **●** se pueden cambiar en tiempo real (`ros2 param set`, `rqt_reconfigure`).
ROS rechaza los valores fuera de rango. El resto son de sólo lectura y necesitan reiniciar el
nodo. Los valores por defecto del código (`LIVE_PARAMETERS` en `base_controller.py`) sólo se usan
si no se carga el YAML: **las constantes se editan en `config/control.yaml`**.

| Parámetro | Valor | Nota |
|---|---|---|
| ● `wheel_radius` / `wheel_separation` | 0.03 / 0.17 m | |
| `rate_hz` | 50.0 | Bucle de control y odometría |
| ● `cmd_vel_timeout` / `imu_timeout` | 0.5 / 0.2 s | |
| ● `max_linear_velocity` / `max_angular_velocity` | 0.5 m/s / 3.0 rad/s | Límite de `cmd_vel` |
| ● `max_wheel_speed` | 20.0 rad/s | Escala las dos ruedas (0 = sin límite) |
| ● `max_wheel_acceleration` | 40.0 rad/s² | Rampa de la consigna (0 = sin rampa) |
| ● `max_pwm` | 100.0 | % |
| ● `feedforward_gain` / `feedforward_offset` | 5.0 / 0.0 | %/(rad/s) y zona muerta (%) |
| ● `yaw_kp` / `yaw_ki` / `yaw_kd` | 1.0 / 5.0 / 0.0 | Lazo de giro con el gyro |
| ● `yaw_max_correction` | 2.0 rad/s | Límite de la corrección |
| `odom_frame` / `base_frame` / `publish_tf` | `odom` / `base_link` / `true` | |

## Pruebas

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest bash -c "cd src/control && python3 -m pytest test"
```

Prueban la cinemática y la odometría con la geometría del robot (recta, giro en el sitio,
cuarto de círculo, orientación medida frente a comandada), el PID y el feed-forward. También
prueban el nodo completo con un robot e IMU simulados y **motores desiguales**: sin gyro el robot
curva y con gyro va recto; orientación de la IMU y posición del comando; giro en el sitio;
rampa, límites, parámetros en vivo y parada por falta de `cmd_vel`. No necesitan hardware.
