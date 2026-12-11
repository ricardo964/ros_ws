# Paquete `navegacion`

Paquete `ament_python` con la **capa de navegación**: un grid de ocupación construido con el
ultrasónico, planificación con **A*** y seguimiento de la trayectoria con **pure pursuit**.
Envía `cmd_vel` a la capa de control y sólo necesita la pose del robot (`odom`). No toca
hardware ni conoce las ruedas.

```
target / goal_pose ──► A* sobre el costmap ──► plan ──► pure pursuit ──► cmd_vel ──► control
                            ▲                                 ▲
ultrasonic/range ──► grid de ocupación (+ inflado)            │ odom (pose, de control)
                     │ obstáculo nuevo sobre el plan ──► replanificar
                     └ obstáculo a menos de stop_distance ──► frenar y girar hacia el plan nuevo
```

Es un solo nodo, `navigator`. Cambiar cómo se llena el grid (lidar, cámara) o el algoritmo de
planificación no afecta a `control`, que sólo ve `cmd_vel`.

## Lanzar

```bash
docker compose up -d sensors motor control navigation
docker compose logs -f navigation
```

Equivale a `ros2 launch navegacion navigation.launch.py` (argumento `config` para otro YAML).

### Enviar un objetivo

`target` es **relativo a la posición actual del robot**: `x` hacia adelante y `y` hacia la
izquierda en metros, y `z` el giro final en radianes (positivo = izquierda). Se usa
`geometry_msgs/Vector3` porque ROS Lyrical ya no trae `Pose2D`.

```bash
# 1 m adelante, 0.5 m a la izquierda, y terminar girado 90° a la izquierda
ros2 topic pub --once /target geometry_msgs/msg/Vector3 "{x: 1.0, y: 0.5, z: 1.57}"

# girar 180° en el sitio
ros2 topic pub --once /target geometry_msgs/msg/Vector3 "{x: 0.0, y: 0.0, z: 3.14}"

ros2 topic echo /navigation/status                        # following → rotating → reached
ros2 topic pub --once /navigation/cancel std_msgs/msg/Empty
```

Con `target_relative: false`, `target` es absoluto en `odom`. Además, `goal_pose`
(`PoseStamped` absoluto en `odom`) es el tópico del botón **2D Goal Pose** de RViz. En RViz pon
*Fixed Frame* = `odom` y añade `Map` (`/map` o `/costmap`, con *Durability* = *Transient Local*),
`Path` (`/plan`) y `Odometry` (`/odom`).

## Tópicos

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `target` | entrada | `geometry_msgs/Vector3` | Objetivo relativo al robot (x, y, ángulo en z) |
| `goal_pose` | entrada | `geometry_msgs/PoseStamped` | Objetivo absoluto en `odom` |
| `navigation/cancel` | entrada | `std_msgs/Empty` | Detiene y olvida el objetivo |
| `odom` | entrada | `nav_msgs/Odometry` | Pose del robot (de `control`) |
| `ultrasonic/range` | entrada | `sensor_msgs/Range` | Distancia al frente (`+inf` = sin eco) |
| `cmd_vel` | salida | `geometry_msgs/Twist` | Sólo mientras navega; al terminar publica un 0 |
| `map` | salida | `nav_msgs/OccupancyGrid` | −1 desconocido, 0 libre … 100 ocupado |
| `costmap` | salida | `nav_msgs/OccupancyGrid` | Costes inflados que usa A* (100 = letal) |
| `plan` | salida | `nav_msgs/Path` | Trayectoria actual |
| `navigation/status` | salida | `std_msgs/String` | `idle`, `following`, `rotating`, `reached`, `failed: <motivo>` |

Como `navigator` sólo publica `cmd_vel` mientras navega, cuando está en reposo se puede mover el
robot con `teleop_twist_keyboard` sin conflicto.

## Grid de ocupación

Grid fijo en `odom` de `map_width` × `map_height` (6 × 6 m) con celdas de `resolution`
(5 cm). Está centrado en el punto donde arrancó el robot, que es el origen de la odometría.

Cada lectura del ultrasónico se traza como un abanico de rayos del ancho del haz
(`sonar_half_angle`) desde la posición del sensor (`sonar_pose`):

- Las celdas que **atraviesa** el haz bajan `miss_decrement` (están libres).
- Las celdas donde **rebota**, a la distancia medida, suben `hit_increment` (hay algo).
- Una celda desconocida empieza en 50; es **ocupada** con un valor ≥ `occupied_threshold`.

Así, un eco falso se borra con las lecturas siguientes que pasan a través de él. Los ecos más
allá de `sonar_max_range` (1.5 m) no se escriben, porque son poco fiables. Las celdas
**desconocidas se tratan como libres**: con un único sensor al frente casi todo el mapa es
desconocido, y los obstáculos se descubren al avanzar.

## Planificación — A*

Antes de planificar, el grid se **infla** para tratar al robot como un punto:

| Coste | Dónde | A* |
|---|---|---|
| obstáculo | Celda ocupada | Nunca entra |
| 100 (letal) | A menos de `robot_radius` de un obstáculo | No entra: el cuerpo del robot chocaría |
| 99 → 1 | Entre `robot_radius` e `inflation_radius` | Entra, pero le cuesta más |
| 0 | Resto | Libre |

A* usa 8 vecinos (sin cortar esquinas entre obstáculos), la heurística octil y un coste por
paso de `longitud × (1 + cost_weight × coste / 100)`. El camino resultante es el más corto que
mantiene distancia a los obstáculos cuando hay sitio. Si el robot arranca dentro de la zona
letal (porque frenó junto a un obstáculo recién detectado), A* le deja **salir** de ella, pero
nunca volver a entrar.

**Replanificación:** cada vez que una celda pasa a ocupada o a libre, se recalcula el costmap. Si
algún punto pendiente del plan queda en zona letal, se vuelve a ejecutar A* desde la posición
actual. Si no hay camino, la navegación termina con `failed: no path to the goal`.

## Seguimiento — pure pursuit

1. Busca el punto del plan que está a `lookahead` (0.25 m) por delante del robot.
2. Si ese punto está muy a un lado (más de `rotate_threshold`), **gira en el sitio** hacia él.
3. Si no, avanza por el arco que lo alcanza: `ω = v · 2·y / L²`, con `y` el desplazamiento lateral
   del punto y `L` su distancia.
4. Frena a partir de `slowdown_distance` del objetivo (sin bajar de `min_linear_velocity`).
5. Al llegar a `goal_tolerance` (5 cm), **gira en el sitio** hasta el ángulo final
   (`angle_tolerance`, ~3°) → `reached`.

## Obstáculos al frente

Además de escribirlos en el grid, el ultrasónico limita la velocidad:

| Distancia del sensor | Reacción |
|---|---|
| > `slow_distance` (0.5 m) | Normal |
| Entre `stop_distance` y `slow_distance` | Reduce la velocidad proporcionalmente |
| < `stop_distance` (0.2 m) | No avanza, sólo gira hacia el plan nuevo (que ya rodea el obstáculo) |
| Bloqueado más de `blocked_timeout` (5 s) | `failed: blocked by an obstacle` |

En la simulación de las pruebas, una caja de 20 × 30 cm en la línea recta hacia un objetivo a
1.5 m se detecta en el primer segundo, se replanifica y se rodea con 15 cm de margen sin llegar a
frenar.

## Limitaciones

- **Sin localización:** el grid y los objetivos están en `odom`, que deriva con la odometría.
  En trayectos largos los obstáculos del mapa se "desplazan". La solución sería un nodo de
  localización (SLAM) que publique `map → odom`; no requiere cambiar este paquete, salvo el
  frame.
- **Un solo sensor al frente:** no ve los lados ni detrás. Al girar en el sitio junto a un
  obstáculo lateral no lo detecta.
- **HC-SR04:** un objeto muy cerca (< 2 cm) da `+inf` (sin eco) y se interpreta como libre.
  Superficies inclinadas o blandas pueden no devolver eco.
- El grid es fijo (6 × 6 m): los objetivos fuera de él fallan con `failed: goal outside the
  grid`.

## Parámetros — `config/navigation.yaml`

> Mide `robot_radius` (la mitad del ancho del robot más un margen) y `sonar_pose` (dónde está
> el sensor respecto al centro entre las ruedas): los valores por defecto son estimaciones.

| Parámetro | Valor | Nota |
|---|---|---|
| `rate_hz` / `map_publish_hz` | 20.0 / 1.0 | Bucle de seguimiento / publicación de mapas |
| `odom_frame` | `odom` | Frame del grid, de los objetivos y del plan |
| `target_relative` | `true` | `target` relativo al robot (`false` = absoluto en `odom`) |
| `resolution` | 0.05 m | |
| `map_width` / `map_height` / `map_origin` | 6.0 / 6.0 m / [−3, −3] | Centrado en el arranque |
| `hit_increment` / `miss_decrement` / `occupied_threshold` | 30 / 10 / 65 | |
| `robot_radius` / `inflation_radius` | 0.12 / 0.25 m | |
| `cost_weight` | 3.0 | Cuánto evita A* las celdas cercanas a obstáculos |
| `sonar_pose` | [0.08, 0.0, 0.0] | x, y (m) y yaw (rad) del sensor en `base_link` |
| `sonar_max_range` / `sonar_half_angle` | 1.5 m / 0.13 rad | |
| `sonar_timeout` | 0.5 s | Lecturas más viejas no frenan |
| `stop_distance` / `slow_distance` | 0.20 / 0.50 m | Medidas desde el sensor |
| `blocked_timeout` | 5.0 s | |
| `lookahead` | 0.25 m | Mayor = más suave, pero recorta más las esquinas |
| `max_linear_velocity` / `max_angular_velocity` | 0.2 m/s / 1.5 rad/s | Por debajo de los límites de `control` |
| `min_linear_velocity` / `min_angular_velocity` | 0.04 m/s / 0.4 rad/s | Para no quedarse parado por la zona muerta |
| `angular_gain` / `rotate_threshold` | 2.0 / 0.8 rad | Giro en el sitio |
| `slowdown_distance` / `goal_tolerance` / `angle_tolerance` | 0.3 m / 0.05 m / 0.05 rad | |

## Pruebas

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest python3 -m pytest src/navegacion/test
```

Prueban el grid (coordenadas, eco, borrado de ecos falsos, ancho del haz, inflado), A* (línea
recta, rodear una pared con margen, pasar por un hueco suficiente, objetivo bloqueado o
inalcanzable, escape desde la zona letal) y el seguimiento (camino en L, giro en el sitio,
frenado). También prueban el nodo completo con un robot y un ultrasónico simulados: objetivo
libre con ángulo final, objetivo relativo, rodear una caja desconocida sin tocarla, objetivo
fuera del grid y cancelación. No necesitan hardware.
