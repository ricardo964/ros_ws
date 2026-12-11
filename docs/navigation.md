# Paquete `navegacion`

Paquete `ament_python` con la **capa de navegación**: un grid de ocupación **log-odds** construido
con el ultrasónico (y los puntos de la cámara), planificación con **A\*** (o D\* Lite), seguimiento
con **regulated pure pursuit** (o DWA), **recuperaciones** cuando se bloquea y **exploración** por
fronteras. Envía `cmd_vel` a la capa de control y sólo necesita la pose del robot (`odom`). No toca
hardware ni conoce las ruedas.

```
target / goal_pose / navigate_to ──► hilo del planificador (A* / D* Lite) ──► plan ──► RPP / DWA ──► cmd_vel ──► control
                                             ▲                                     ▲  ▲
ultrasonic/range ──► grid log-odds ──► costmap + campo de distancias ─────────────┘  │ odom (pose)
localization/map_points ──┘ │ obstáculo sobre el plan ──► replanificar
imu/acc (golpe) ────────────┴ bloqueado / sin camino / golpe ──► recuperaciones ──► fallo
```

Es un solo nodo, `navigator`, más el paquete `navegacion_interfaces` con la acción `NavigateTo`.

## Lanzar

```bash
docker compose up -d sensors motor control localization navigation
docker compose logs -f navigation
```

Equivale a `ros2 launch navegacion navigation.launch.py localization:=true` (argumento `config`
para otro YAML). Con `localization:=true` la pose viene de `localization/odometry`, todo está en el
frame `map` y se usan los puntos de la cámara como obstáculos. **Necesita el servicio
`localization` corriendo**: sin él no hay pose y el navegador ignora los objetivos (lo avisa en el
log a los 5 s). Sin localización usa `localization:=false`.

### Enviar un objetivo

`target` es **relativo a la posición actual del robot**: `x` hacia adelante y `y` hacia la
izquierda en metros, y `z` el giro final en radianes (positivo = izquierda).

```bash
# 1 m adelante, 0.5 m a la izquierda, y terminar girado 90° a la izquierda
ros2 topic pub --once /target geometry_msgs/msg/Vector3 "{x: 1.0, y: 0.5, z: 1.57}"

# con la acción: feedback (estado, distancia, recuperaciones) y resultado
ros2 action send_goal --feedback /navigate_to navegacion_interfaces/action/NavigateTo \
  "{x: 1.0, y: 0.5, theta: 1.57, relative: true}"

# explorar hasta que no queden fronteras
ros2 topic pub --once /navigation/explore std_msgs/msg/Empty

ros2 topic echo /navigation/status    # planning → following → rotating → reached
ros2 topic pub --once /navigation/cancel std_msgs/msg/Empty
```

Con `target_relative: false`, `target` es absoluto. `goal_pose` (`PoseStamped` absoluto) es el
tópico del botón **2D Goal Pose** de RViz. Un objetivo nuevo, por cualquier vía, sustituye al
anterior (una acción en curso termina como *preempted*).

## Tópicos y acción

| Nombre | Dirección | Tipo | Contenido |
|---|---|---|---|
| `target` | entrada | `geometry_msgs/Vector3` | Objetivo relativo al robot (x, y, ángulo en z) |
| `goal_pose` | entrada | `geometry_msgs/PoseStamped` | Objetivo absoluto |
| `navigate_to` | acción | `navegacion_interfaces/NavigateTo` | Objetivo (absoluto o relativo) con feedback y cancelación |
| `navigation/cancel` | entrada | `std_msgs/Empty` | Detiene y olvida el objetivo (y la exploración) |
| `navigation/explore` | entrada | `std_msgs/Empty` | Exploración por fronteras |
| `odom` | entrada | `nav_msgs/Odometry` | Pose del robot (de `control`, o `localization/odometry`) |
| `ultrasonic/range` | entrada | `sensor_msgs/Range` | Distancia al frente (`+inf` = sin eco) |
| `imu/acc` | entrada | `geometry_msgs/Vector3Stamped` | Aceleración: un pico = golpe |
| `localization/map_points` | entrada | `sensor_msgs/PointCloud2` | Puntos de la cámara (si `camera_obstacles`) |
| `cmd_vel` | salida | `geometry_msgs/Twist` | Sólo mientras navega; al terminar publica un 0 |
| `map` | salida | `nav_msgs/OccupancyGrid` | −1 desconocido, 0 libre … 100 ocupado |
| `costmap` | salida | `nav_msgs/OccupancyGrid` | Costes inflados que usa el planificador (100 = letal) |
| `plan` | salida | `nav_msgs/Path` | Trayectoria actual (suavizada) |
| `navigation/status` | salida | `std_msgs/String` | `idle`, `planning`, `following`, `rotating`, `recovering: <cuál> (<por qué>)`, `reached`, `explored`, `failed: <motivo>` |

Como `navigator` sólo publica `cmd_vel` mientras navega, en reposo se puede mover el robot con
`teleop_twist_keyboard` sin conflicto.

## Grid de ocupación (log-odds)

Grid de `map_width` × `map_height` (6 × 6 m) con celdas de `resolution` (5 cm), centrado al
arrancar en el origen de la odometría. Con `rolling_grid` **se mueve con el robot**: cuando éste se
acerca a menos de `roll_margin` del borde, se recentra (si cabe, entre el robot y el objetivo), así
que se puede ir a objetivos fuera del grid inicial, hasta `map_width − 2·roll_margin` (4 m) del
robot en cada eje; más lejos falla con `failed: goal outside the grid`. Lo que queda fuera se
olvida.

Cada celda guarda el **log-odds** de estar ocupada (0 = 50 %). Cada lectura del ultrasónico suma
evidencia con un **modelo inverso del cono** del sensor:

| Celdas | Evidencia |
|---|---|
| Atravesadas por el haz antes del eco | `log_odds_miss` (−0.4): libres |
| En el arco a la distancia medida | `log_odds_hit` (+0.85): ocupadas |
| Sin eco (`+inf`), hasta `sonar_max_range` | `log_odds_no_echo` (−0.05): sólo un poco libres |

Las dos primeras se ponderan por el ángulo respecto al eje del haz (los bordes del cono valen la
mitad). Consecuencias:

- **Un eco aislado sólo marca el centro del arco**, no toda su anchura: el eco del marco de una
  puerta ya no la cierra, y una celda que se vio libre muchas veces no se ocupa por un eco suelto.
- **"Sin eco" no borra obstáculos**: el HC-SR04 no devuelve eco de superficies inclinadas o blandas
  ni de objetos a menos de 2 cm. Hace falta mirar ~6 s seguidos sin eco un obstáculo confirmado para
  que desaparezca; un obstáculo que se movió desaparece en ~10 lecturas con eco más lejos.
- Los valores se limitan a [`log_odds_min`, `log_odds_max`]: todo puede cambiar, en tiempo acotado.
- Una celda está **ocupada** con probabilidad ≥ `occupied_threshold` %.

Además:

- **Retardo del sensor:** la mediana del ultrasónico retrasa la lectura ~70 ms. Cada lectura se
  escribe con la pose de `stamp − sonar_delay` (interpolada de la odometría), y no se escribe
  mientras el robot gira a más de `mapping_max_angular` (la dirección del haz es incierta).
- **Cámara** (`camera_obstacles`, activado con `localization:=true`): los puntos triangulados del
  localizador entre `camera_min_height` y `camera_max_height` (ni el suelo ni lo que está por
  encima del robot), a menos de `camera_max_range`, con al menos `camera_min_points` por celda,
  son obstáculos en una **capa aparte** que se reemplaza con cada nube. Ven a los lados y lejos,
  donde el sonar no llega.
- Las celdas **desconocidas se tratan como libres**: los obstáculos se descubren al avanzar.

## Costmap y campo de distancias

Para cada celda se calcula la **distancia al obstáculo más cercano** (hasta `inflation_radius`), y
de ella el coste:

| Coste | Dónde | Planificador |
|---|---|---|
| obstáculo | Celda ocupada | Nunca entra |
| 100 (letal) | A menos de `robot_radius` de un obstáculo | No entra: el cuerpo del robot chocaría |
| 99 → 1 | Entre `robot_radius` e `inflation_radius` | Entra, pero le cuesta más |
| 0 | Resto | Libre |

El seguidor usa el mismo campo de distancias para frenar cerca de obstáculos y para el chequeo de
colisiones.

## Planificación — A\* (o D\* Lite)

Grafo de 8 vecinos (sin cortar esquinas entre obstáculos), heurística octil y coste por paso de
`longitud × (1 + cost_weight × coste / 100)`, en **enteros** (aritmética exacta). Si el robot
arranca dentro de la zona letal, puede **salir** de ella pero nunca volver a entrar.

- **A\*** (`planner: astar`, por defecto): ~20 ms en un grid de 120 × 120 en un PC (~50 ms si el
  objetivo es inalcanzable), 4–6 veces más en la Pi.
- **D\* Lite** (`planner: dstar_lite`) busca desde el objetivo hacia el robot y, cuando cambian
  algunas celdas o el robot se mueve, **repara** sólo la parte de la búsqueda afectada: tras un
  obstáculo nuevo ~8 ms y si sólo se movió el robot <1 ms. Pero la primera búsqueda (cada objetivo
  nuevo y cada vez que el grid se mueve) es mucho más cara que A\* (70–380 ms en laberintos o
  sin camino), así que en total no compensa con un grid de este tamaño: es opcional. Da el mismo
  coste óptimo que A\* (las pruebas lo comparan en mapas aleatorios).
- **Suavizado any-angle** (`smooth_path`): como Theta\*, el camino sólo conserva un vértice donde la
  línea recta al siguiente está bloqueada. Un atajo sólo se toma si ninguna celda bajo él es más
  cara que la peor celda del tramo que sustituye: no cambia holgura por longitud.
- **Objetivo sobre un obstáculo:** se mueve a la celda libre más cercana dentro de
  `goal_snap_radius`, **alcanzable desde el robot** (un objetivo sobre una pared queda del lado del
  robot, no detrás). Siempre se mueve desde el objetivo pedido, así que no se desplaza más de
  `goal_snap_radius` aunque se replanifique muchas veces.
- **En su propio hilo** (`plan_in_background`): el bucle de 20 Hz nunca espera al planificador;
  mientras tanto sigue el plan anterior (el chequeo de colisiones lo protege). El intervalo de
  cambio del GIL se baja a 1 ms para que el hilo del planificador no retrase el bucle (en un PC,
  `_update` pasa de ~36 ms a ~7 ms mientras se planifica).
- Un objetivo idéntico al actual (re-publicado) se ignora; uno distinto para el robot hasta tener
  el plan nuevo.

**Replanificación:** cuando un obstáculo nuevo cae sobre el plan (urgente), cuando el robot se
bloquea, y cada `replan_period` (1 s, barato con D\* Lite: encuentra caminos más cortos cuando un
eco falso desaparece).

## Seguimiento — regulated pure pursuit (o DWA)

1. **Lookahead adaptativo:** busca el punto del plan a `velocidad × lookahead_time` por delante,
   entre `lookahead` y `max_lookahead`.
2. Si ese punto está muy a un lado (más de `rotate_threshold`), **gira en el sitio** (el robot es
   redondo: girar en el sitio nunca choca).
3. Si no, avanza por el arco que lo alcanza: `ω = v · 2·y / L²`, con tres regulaciones de `v`:
   arcos más cerrados que `regulated_min_radius`, cercanía a obstáculos (`slow_near_obstacle`) y
   llegada (`slowdown_distance`, sin bajar de `min_linear_velocity`).
4. **Chequeo de colisiones:** antes de publicar, simula el arco durante `collision_time` (como
   mínimo `min_collision_distance`, nunca más allá del objetivo) contra el campo de distancias. Si
   el cuerpo tocaría algo, prueba a ½ y ¼ de la velocidad; si no, para y cuenta como bloqueado.
5. Al llegar a `goal_tolerance`, **gira en el sitio** hasta el ángulo final (`angle_tolerance`,
   con detección de sobrepaso para no oscilar) → `reached`. Si mientras gira la pose salta lejos
   del objetivo (corrección de la localización), vuelve a planificar.

`controller: dwa` usa en su lugar el **Dynamic Window Approach**: muestrea las velocidades
alcanzables en un ciclo, simula cada arco 1.5 s, descarta los que chocan y puntúa cercanía al plan,
al punto perseguido, holgura y velocidad (todo vectorizado con numpy). Ignora los puntos del plan
que caen sobre obstáculos que el planificador aún no conoce. RPP es el valor por defecto: DWA, como
todo planificador local, puede quedarse en un mínimo local frente a un obstáculo que bloquea el
camino de lleno; ahí actúa la replanificación global.

## Obstáculos al frente

El ultrasónico limita la velocidad con la **distancia al frente**, que es la menor de:

- la lectura del sonar (si tiene menos de `sonar_timeout`);
- el último eco cercano, durante `sonar_dropout_hold` s si el sonar deja de dar eco de repente;
- la **lectura virtual** del mapa: el obstáculo más cercano del grid dentro del cono del sensor.

| Distancia del sensor | Reacción |
|---|---|
| > `slow_distance` (0.5 m) | Normal |
| Entre `stop_distance` y `slow_distance` | Reduce la velocidad proporcionalmente |
| < `stop_distance` (0.2 m) | No avanza; replanifica y gira hacia el plan nuevo |
| Bloqueado más de `blocked_timeout` (3 s) | Recuperaciones |

Si el objetivo está antes del punto donde el cuerpo tocaría el obstáculo, sigue acercándose
despacio en lugar de pararse.

**Golpes:** un pico de aceleración horizontal (`imu/acc`) mayor que `bump_acceleration` mientras
se mueve se interpreta como un choque contra algo que el sonar no vio (cristal, objeto bajo,
lateral): marca un arco de obstáculo en el punto de contacto (opuesto a la aceleración), para y
retrocede. Tras `max_bumps` golpes en el mismo objetivo: `failed`. Ajusta el umbral muy por
encima de la vibración normal de `imu/acc` al conducir.

## Recuperaciones

Cuando no hay camino, el robot está bloqueado o choca, en lugar de fallar ejecuta en orden
`recovery_behaviors`, replanificando después de cada una:

| Recuperación | Qué hace |
|---|---|
| `backup` | Retrocede `backup_distance` (sólo si el grid detrás está libre: el sonar no ve detrás) |
| `spin` | Gira una vuelta completa a `spin_speed` mientras el sonar mapea los lados |
| `clear` | Olvida los obstáculos poco confirmados en `clear_radius` (ecos falsos) y espera |

Si se acerca `recovery_progress` al objetivo, la secuencia vuelve a empezar. Si se agotan sin
progreso: `failed: <motivo>`.

## Exploración

`navigation/explore` busca **fronteras** (celdas libres junto a desconocidas), las agrupa (descarta
grupos de menos de `explore_min_frontier` celdas) y navega a la más cercana; al llegar o fallar
(la pone en una lista negra) pasa a la siguiente, hasta que no quedan o tras `explore_max_goals`:
`explored`. Con un sonar de haz estrecho conviene combinarla con la cámara.

## Limitaciones

- **Odometría sin encoders:** la posición de `odom` sale de la velocidad comandada (los tacómetros
  no funcionan). Si el robot se atasca sin que el sonar lo vea, la odometría sigue avanzando; el
  detector de golpes cubre los choques bruscos, no los atascos lentos. Con `localization:=true` la
  cámara corrige la deriva.
- **Un solo sensor al frente:** no ve los lados ni detrás (la cámara y `spin` lo compensan en
  parte; `backup` sólo confía en lo ya mapeado).
- El grid móvil olvida lo que queda fuera de los 6 × 6 m.

## Parámetros — `config/navigation.yaml`

> Mide `robot_radius` (la mitad del ancho del robot más un margen), `sonar_pose` (dónde está el
> sensor respecto al centro entre las ruedas) y la vibración de `imu/acc` para `bump_acceleration`:
> los valores por defecto son estimaciones.

Todos los parámetros están comentados en el YAML. Los principales:

| Parámetro | Valor | Nota |
|---|---|---|
| `planner` / `controller` | `astar` / `rpp` | `dstar_lite` / `dwa` como alternativas |
| `rolling_grid` / `roll_margin` | `true` / 1.0 m | Grid que sigue al robot |
| `log_odds_hit` / `log_odds_miss` / `log_odds_no_echo` | 0.85 / −0.4 / −0.05 | Modelo del sonar |
| `robot_radius` / `inflation_radius` | 0.12 / 0.25 m | |
| `replan_period` / `goal_snap_radius` | 1.0 s / 0.3 m | |
| `sonar_delay` / `sonar_dropout_hold` / `mapping_max_angular` | 0.07 s / 0.6 s / 1.0 rad/s | |
| `stop_distance` / `slow_distance` / `blocked_timeout` | 0.20 / 0.50 m / 3 s | |
| `bump_acceleration` / `max_bumps` | 6.0 m/s² / 5 | 0 = desactivado |
| `recovery_behaviors` | `[backup, spin, clear]` | |
| `lookahead` / `max_lookahead` / `lookahead_time` | 0.25 / 0.45 m / 1.5 s | |
| `collision_time` / `regulated_min_radius` / `slow_near_obstacle` | 1.0 s / 0.3 m / 0.25 m | |
| `max_linear_velocity` / `max_angular_velocity` | 0.2 m/s / 1.5 rad/s | Por debajo de los límites de `control` |

## Pruebas

```bash
colcon build --packages-select navegacion_interfaces navegacion && source install/setup.bash
cd src/navegacion && python3 -m pytest test
```

`test/conftest.py` ejecuta las pruebas en el dominio ROS 87 con descubrimiento sólo local
(`NAVEGACION_TEST_DOMAIN_ID` para cambiarlo): los nodos de prueba publican y **no deben llegar al
robot real** si está encendido en la misma red.

Las pruebas unitarias cubren el grid (modelo del sonar, puertas, ecos falsos, saturación, grid
móvil, fronteras), D\* Lite contra A\* en mapas aleatorios cambiantes, el suavizado, RPP y el
chequeo de colisiones, DWA, las recuperaciones y el hilo del planificador. Las del nodo usan un
mundo simulado (`test/navsim.py`: robot que no atraviesa cajas, ultrasónico por ray-casting y
golpes en la IMU) para probar: rodear cajas desconocidas con cada planificador y controlador,
planificar en segundo plano, objetivo sobre un obstáculo, objetivo encerrado (falla tras las
recuperaciones), caja que aparece de golpe, grid móvil, cortes del sonar, cristal invisible (golpe),
obstáculos de la cámara, exploración, entradas NaN y la acción (éxito, cancelación, preempción),
además de regresiones de los fallos que encontró una batería de pruebas adversarias (grid móvil con
planificación en segundo plano, deriva del objetivo, saltos de pose, objetivos re-publicados,
nubes de puntos malformadas, golpes repetidos).
No necesitan hardware.
