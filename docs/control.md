# Paquete `control`

Paquete `ament_python` con la **capa de control** del robot diferencial: cinemática inversa, PID
de velocidad por rueda y odometría. No sabe nada de mapas ni de caminos: eso es la capa de
navegación. El contrato entre las dos capas es `cmd_vel` (entrada) y `odom` + TF (salida).

```
cmd_vel ──► límites ──► cinemática inversa ──► consignas (ω_l, ω_r) ──► PID ──► motor/pwm_*
                                                                          ▲
wheel/*/angular_velocity (tacómetros, sin signo) ──► signo del PWM ───────┤
                                                                          ▼
imu/gyro (z = velocidad de yaw, opcional) ───────────────────────► odometría ──► odom + TF
```

Es un solo nodo, `base_controller`, que no toca hardware: habla por tópicos con `motor` y
`sensores`.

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
Para moverlo a mano:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
# o con teclado:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Tópicos

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `cmd_vel` | entrada | `geometry_msgs/Twist` | `linear.x` (m/s) y `angular.z` (rad/s) |
| `wheel/left/angular_velocity`, `wheel/right/…` | entrada | `std_msgs/Float64` | Tacómetros, rad/s ≥ 0 |
| `imu/gyro` | entrada | `geometry_msgs/Vector3Stamped` | `z` = velocidad de yaw (rad/s) |
| `control/speed_limit` | entrada | `std_msgs/Float64` | Límite en tiempo real, % de las velocidades máximas (0..100) |
| `motor/pwm_left`, `motor/pwm_right` | salida | `std_msgs/Float64` | % de PWM, −100..100 |
| `motor/en_left`, `motor/en_right` | salida | `std_msgs/Bool` | `true` mientras llegue `cmd_vel` |
| `odom` | salida | `nav_msgs/Odometry` | Pose en `odom`, velocidad en `base_link` |
| TF `odom → base_link` | salida | | Si `publish_tf` |
| `control/wheel_left/setpoint`, `…/velocity` (y `right`) | salida | `std_msgs/Float64` | Consigna y velocidad medida con signo, para ajustar el PID |

`motor/pwm_*` y `motor/en_*` se publican en cada ciclo, porque el watchdog de `motor` necesita
un flujo continuo.

## Cinemática

```
inversa:  ω_l = (v − ω·L/2) / r        ω_r = (v + ω·L/2) / r
directa:  v = r·(ω_r + ω_l) / 2        ω = r·(ω_r − ω_l) / L
```

`cmd_vel` se limita a `max_linear_velocity` y `max_angular_velocity`, multiplicadas por el
`speed_limit` actual. Si una rueda supera
`max_wheel_speed`, **las dos se escalan por el mismo factor**: así el robot sigue la misma curva,
pero más despacio. Después, la consigna de cada rueda pasa por una rampa
(`max_wheel_acceleration`).

## PID de velocidad por rueda

```
PWM = kf·ω_ref + offset·signo(ω_ref) + kp·e + ki·∫e dt − kd·dω_med/dt        e = ω_ref − ω_med
```

- **Feed-forward** (`pid_kf`, `pid_offset`): `kf` lleva la consigna directamente a PWM
  (≈ 100 / velocidad sin carga de la rueda), así que el PID sólo corrige el error. `offset`
  compensa la zona muerta del motor (el PWM mínimo con el que arranca).
- **Derivada sobre la medida**: un escalón en la consigna no produce un pico.
- **Anti-windup**: si la salida está saturada, la integral sólo acumula cuando el error la
  saca de la saturación.
- Con consigna 0 el PWM es 0 y el PID se reinicia: el robot parado no se arrastra.

**Signo de la velocidad:** los tacómetros no detectan el sentido de giro. Cada velocidad medida
toma el signo del último PWM distinto de 0 aplicado a esa rueda. Justo al invertir el sentido,
la rueda puede seguir girando un instante hacia el lado anterior y se mide con el signo nuevo:
el PID y la odometría toleran ese error breve.

### Ajuste

Las ganancias se pueden cambiar en vivo mientras miras `rqt_plot`:

1. Con `pid_kp = pid_ki = 0`, publica un `cmd_vel` constante y compara
   `control/wheel_*/setpoint` con `control/wheel_*/velocity` (`rqt_plot`). Ajusta `pid_kf`
   hasta que estén cerca, y `pid_offset` hasta que arranque con consignas bajas.
2. Sube `pid_ki` hasta que el error permanente desaparezca sin oscilar.
3. Sube `pid_kp` para responder más rápido. La medida de los tacómetros está filtrada
   (τ ≈ 0.13 s), así que valores altos oscilan. `pid_kd` normalmente se queda en 0.

> Los valores por defecto son un **punto de partida**, no un ajuste: dependen del motor, la
> batería y el peso del robot.

## Odometría

En cada ciclo (Δt = 1 / `rate_hz`), con las velocidades de rueda con signo:

```
Δs = v·Δt
Δθ = gyro_z·Δt     (use_imu_heading y la IMU publica)   o   ω·Δt (ruedas)
x += Δs·cos(θ + Δθ/2)
y += Δs·sin(θ + Δθ/2)
θ += Δθ
```

Es la regla del punto medio: supone que el robot avanza en arco, lo que es más preciso que usar
el ángulo del principio del paso. El giro se toma del **giroscopio** porque las ruedas patinan al
girar y el gyro no. Si `imu/gyro` deja de llegar durante `imu_timeout`, se usa el de las ruedas.
El yaw parte de 0 al arrancar y deriva lentamente, igual que el de la IMU.

## Seguridad

| Situación | Reacción |
|---|---|
| Sin `cmd_vel` durante `cmd_vel_timeout` | Consignas a 0, PWM 0 y motores deshabilitados |
| Sin tacómetro durante `wheel_timeout` mientras se mueve | PWM 0 en esa rueda y PID reiniciado (si no, la integral subiría hasta el 100 %) |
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
| ● `cmd_vel_timeout` / `wheel_timeout` / `imu_timeout` | 0.5 / 0.5 / 0.2 s | |
| ● `max_linear_velocity` / `max_angular_velocity` | 0.5 m/s / 3.0 rad/s | Límite de `cmd_vel` |
| ● `max_wheel_speed` | 20.0 rad/s | Escala las dos ruedas (0 = sin límite) |
| ● `max_wheel_acceleration` | 40.0 rad/s² | Rampa de la consigna (0 = sin rampa) |
| ● `max_pwm` | 100.0 | % |
| ● `pid_kf` / `pid_offset` | 5.0 / 0.0 | Feed-forward (%/(rad/s)) y zona muerta (%) |
| ● `pid_kp` / `pid_ki` / `pid_kd` | 2.0 / 10.0 / 0.0 | |
| `use_imu_heading` | `true` | Giro de la odometría desde `imu/gyro` |
| `odom_frame` / `base_frame` / `publish_tf` | `odom` / `base_link` / `true` | |

## Pruebas

```bash
docker run --rm robotbox:latest bash -c "cd src/control && python3 -m pytest test"
```

Prueban la cinemática y la odometría con la geometría del robot (recta, giro en el sitio,
cuarto de círculo, gyro frente a ruedas) y el PID (feed-forward, integral, anti-windup, sin pico
derivativo). También prueban el nodo completo con motores y tacómetros simulados: seguimiento de
velocidad, marcha atrás con tacómetros sin signo, rampa, límites y paradas por falta de `cmd_vel`
o de tacómetro. No necesitan hardware.
