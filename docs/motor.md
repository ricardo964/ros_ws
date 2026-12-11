# Paquete `motor`

Paquete `ament_python` que mueve los dos motores DC del
[SBC MotorShield](https://github.com/sbcshop/MotorShield) con `RPi.GPIO` (numeración **BOARD**).
Cada rueda tiene un pin de habilitación (EN), por el que va el PWM de velocidad, y dos pines de
sentido.

| Rueda | Motor | Habilitar (EN, PWM) | Adelante (F) | Atrás (R) |
|---|---|---|---|---|
| Izquierda | MOTOR1 | pin 11 | pin 15 | pin 13 |
| Derecha | MOTOR2 | pin 22 | pin 16 | pin 18 |

## Lanzar

```bash
./docker/detect_devices.sh > .env    # incluye RPI_LGPIO_REVISION
docker compose up -d motor
docker compose logs -f motor
```

Equivale a `ros2 launch motor motor.launch.py` (nodo `motor_driver`).

## Tópicos (suscritos)

| Tópico | Tipo | Contenido |
|---|---|---|
| `motor/pwm_left` | `std_msgs/Float64` | Rueda izquierda, % de PWM entre −100 y 100 |
| `motor/pwm_right` | `std_msgs/Float64` | Rueda derecha, % de PWM entre −100 y 100 |
| `motor/en_left` | `std_msgs/Bool` | Habilita la rueda izquierda |
| `motor/en_right` | `std_msgs/Bool` | Habilita la rueda derecha |

- Signo del PWM: **> 0 adelante** (pin F), **< 0 atrás** (pin R), 0 parado. Se limita a `max_pwm`.
- **Los motores arrancan deshabilitados**: no se mueven hasta recibir `en_* = true`.
- Deshabilitado o PWM 0: EN y los dos pines de sentido en bajo (rueda libre).
- Al cambiar de sentido, los pines F y R se ponen en bajo antes de activar el nuevo: nunca están
  los dos en alto a la vez.

```bash
ros2 topic pub --once /motor/en_left std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 10 /motor/pwm_left std_msgs/msg/Float64 "{data: 40.0}"
```

## Bucle de control y watchdog

A `rate_hz` (150 Hz) el nodo aplica el último comando a los pines; sólo escribe en el GPIO
cuando el valor cambia. Si una rueda con PWM distinto de 0 no recibe `motor/pwm_*` durante
`command_timeout` segundos, se detiene (watchdog): **quien controle los motores tiene que publicar
el PWM continuamente**, no una sola vez.

## Parámetros — `config/motor.yaml`

| Parámetro | Valor | Nota |
|---|---|---|
| `rate_hz` | 150.0 | Frecuencia del bucle de control |
| `pwm_frequency_hz` | 1000 | Frecuencia del PWM en los pines EN |
| `command_timeout` | 0.5 s | Watchdog (0 = desactivado) |
| `max_pwm` | 100.0 | Límite del % de PWM |
| `pin_en_left` / `pin_forward_left` / `pin_reverse_left` | 11 / 15 / 13 | MOTOR1 |
| `pin_en_right` / `pin_forward_right` / `pin_reverse_right` | 22 / 16 / 18 | MOTOR2 |
| `invert_left` / `invert_right` | `false` | Invierte el sentido si un motor está cableado al revés |

## Pruebas

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest bash -c "cd src/motor && python3 -m pytest test"
```

Usan un GPIO simulado (no necesitan la Raspberry): arranque parado, PWM ignorado sin habilitar,
adelante / atrás, límite de PWM, deshabilitar, watchdog y que F y R nunca estén en alto a la vez.
