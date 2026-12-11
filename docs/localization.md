# Paquete `localizacion`

Paquete `ament_python` con la **localización visual**: corrige la deriva de la odometría con la
cámara. Es una capa entre control y navegación. `control` sigue publicando `odom`, que deriva;
este paquete publica la corrección `map → odom`, como cualquier localización de ROS (REP 105), y
la pose corregida. No modifica `control` ni `navegacion`.

```
camera/image_raw ──► ORB ──► bag of words (KD-tree) ──► keyframes candidatos
                                                            │
odom ───────────────────────────► pose predicha             ▼
                                        │        emparejar con sus puntos 3D ──► PnP + RANSAC
                                        │                                           │
                                        ▼                                           ▼
                       corrección map → odom ◄── se acerca un 30 % ◄── pose medida (plausible)
                                        │
                     TF map → odom, localization/odometry ──► navegacion (localization:=true)

cada 0.15 m o 15°: keyframe ──► triangular con los 3 anteriores ──► nuevos puntos 3D del mapa
```

## Cómo funciona

1. **ORB** (`features.py`): esquinas FAST y descriptores binarios BRIEF rotados de 256 bits.
   Se usa `ORB_FAST_SCORE`, que ordena las esquinas por el score FAST en vez de Harris: es la
   variante **más rápida** de OpenCV (9 ms frente a 29 ms por imagen de 640×360 en el PC).
2. **Bag of words** (`vocabulary.py`):
   - **Vocabulario:** k-means de los descriptores, con los centros binarizados (regla
     k-majority).
   - **Imagen:** un histograma de palabras ponderado con TF-IDF.
   - **Comparación:** el score L1 de DBoW2.
   - **Búsqueda rápida de palabras con un KD-tree:** FLANN, varios KD-trees aleatorizados sobre
     los 256 bits del descriptor, donde la distancia L2² coincide con la distancia Hamming.
     ~7 ms por imagen, con la palabra exacta el 70–77 % de las veces (`kd_checks` = 32).
     **Comparación honesta:** con 500 palabras, el emparejador exacto de OpenCV
     (`BFMatcher`, SIMD) es más rápido (1.6–6 ms). El KD-tree compensa con vocabularios grandes,
     porque su coste crece con log(palabras).
   - **Búsqueda rápida de keyframes:** todos los vectores en una matriz densa. Para vectores
     normalizados, el score L1 es `Σ min(a, b)`, así que una sola operación vectorizada puntúa
     todos los keyframes: 0.3 ms con 300 keyframes, frente a 26 ms uno a uno.
3. **Candidatos:** los 3 últimos keyframes y los 5 más parecidos según el bag of words. Así se
   reconoce un lugar visto hace mucho sin comparar con todo el mapa.
4. **Pose de la cámara:**
   - **Emparejamiento:** los descriptores se emparejan (Hamming, *ratio test*) con los puntos 3D
     de los candidatos.
   - **Estimación:** PnP + RANSAC, refinada con Levenberg-Marquardt, da la pose de la cámara y,
     de ahí, la del robot.
   - **Aceptación:** solo si hay al menos 30 inliers y es físicamente plausible: robot en el
     suelo (altura y tilt ~0) y a menos de 1 m de lo que dice la odometría.
5. **Corrección:** la deriva es la transformación `map → odom` que hace coincidir la odometría con
   la cámara. Cada pose aceptada la acerca un 30 % (`correction_gain`), así que una medida mala
   aislada no hace saltar al robot.
6. **Mapa (triangulación):** cada 0.15 m o 15° se guarda un keyframe con su pose corregida.
   - **Puntos nuevos:** sus keypoints se emparejan con los de los 3 keyframes anteriores y se
     triangulan desde las dos poses conocidas.
   - **Filtros:** se descartan los puntos detrás de la cámara, con error de reproyección > 2 px o
     con paralaje < 2°, porque su profundidad es muy incierta, por ejemplo lo que está justo
     delante al avanzar.
   - **Escala:** la da la odometría; una sola cámara no puede medir distancias.

El vocabulario se entrena con los primeros 20 keyframes y se guarda en `vocabulary_path`
(`./data/vocabulary.npz` en el host). En las siguientes ejecuciones se carga desde ahí.

## Resultados en simulación

Las pruebas renderizan una habitación de 3 × 3 m con paredes texturizadas. El robot hace un
circuito: avanza 1 m, gira 180°, vuelve, gira 180° y repasa el inicio.

| Caso | Resultado |
|---|---|
| Odometría perfecta | Error máximo 4 cm; localizado en 53 de 92 imágenes |
| Odometría con deriva (+10 % de distancia, 0.03 rad/s de rumbo) | Al volver al inicio el error baja de **24 cm a 3–4 cm** en ~1 s, al reconocer los primeros keyframes |
| Pose imposible (cámara a otra altura) | Rechazada, la corrección no cambia |

Ajustes que salieron de estas pruebas:
- **`min_inliers` = 30:** con 15–20 inliers, al girar en el sitio, una PnP tenía 14 cm de error
  y contaminaba el mapa.
- **`min_parallax_deg` = 2°:** baja el error de los puntos.
- **Triangular con 3 keyframes:** con solo el anterior se localizaba en 8 de 92 imágenes; con 3,
  en 53.
- **`max_tilt` = 0.10 rad y `max_height_error` = 5 cm:** frente a una pared plana, la PnP puede
  confundir "cámara más alta" con "cámara inclinada". Con 15° de margen, la prueba de la
  cámara elevada 45 cm se aceptaba como inclinada 9.5°. Ninguna pose buena queda fuera.

Dos revisiones independientes (agentes) añadieron:
- **El nodo no muere si un frame falla:** antes, 20 keyframes sin textura (habitación a oscuras)
  hacían fallar el entrenamiento del vocabulario y mataban el nodo.
- **Vocabulario solo con textura suficiente:** se entrena con al menos 5 × `vocabulary_size`
  descriptores, para no guardar para siempre un vocabulario diminuto.
- **Tolerancia al emparejar imagen y odometría (`pairing_tolerance`):** si los relojes
  difieren, usa la última odometría y avisa.
- **`camera_info` sin calibrar (K = 0):** se ignora.
- **Sin duplicados:** un punto del mapa ya no se asocia dos veces en un keyframe.
- **Sin bloquear la odometría:** la nube de puntos se publica en su propio hilo.

## Rendimiento

En el PC, con el bucle de las pruebas:
- **Mediana:** ~25 ms por imagen.
- **ORB:** ~6–9 ms.
- **PnP:** ~5–7 ms.
- **Bag of words:** ~6 ms.
- **Keyframe nuevo:** ~20 ms.

En la **Pi 4**, la estimación es de 4–5 veces más: unos **70–150 ms por imagen**. Por eso
`rate_hz` = 3 por defecto; súbelo tras medir con `ros2 topic hz /localization/status`.

El primer arranque entrena el vocabulario: ~2 s en el PC, estimado 10–20 s en la Pi, una sola
vez. Después se carga desde `./data/vocabulary.npz`.

## Lanzar

```bash
docker compose up -d camera sensors motor control localization navigation
docker compose logs -f localization
ros2 topic echo /localization/status       # keyframes, puntos, localizado, inliers
```

Con `docker-compose.yml`, `navigation` arranca con `localization:=true`. Su grid, sus objetivos y
su plan quedan en el marco `map` y usan la pose corregida (`localization/odometry`). Sin el
localizador, quita ese argumento en `docker-compose.yml`.

En RViz: *Fixed Frame* = `map`. Añade `PointCloud2` (`/localization/map_points`), `Odometry`
(`/localization/odometry`) y `Pose` (`/localization/camera_pose`).

## Tópicos

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `camera/image_raw` | entrada | `sensor_msgs/Image` | mono8, rgb8, bgr8, rgba8, bgra8, yuv422(_yuy2) |
| `camera/camera_info` | entrada | `sensor_msgs/CameraInfo` | K y distorsión (de la calibración) |
| `odom` | entrada | `nav_msgs/Odometry` | Pose de la odometría (de `control`) |
| TF `map → odom` | salida | | Corrección de la deriva |
| `localization/odometry` | salida | `nav_msgs/Odometry` | Pose corregida en `map`, a la frecuencia de `odom` |
| `localization/camera_pose` | salida | `geometry_msgs/PoseStamped` | Pose medida por la cámara, cuando la hay |
| `localization/map_points` | salida | `sensor_msgs/PointCloud2` | Puntos 3D triangulados (1 Hz) |
| `localization/status` | salida | `std_msgs/String` | Keyframes, puntos, localizado, inliers |

Las imágenes se procesan como mucho `rate_hz` veces por segundo (3 Hz), en un hilo propio, para
que la odometría y la TF sigan fluyendo. Cada imagen se empareja con la muestra de odometría más
cercana en el tiempo.

## Limitaciones

- **Sin optimización global** (bundle adjustment ni grafo de poses): los puntos mapeados mientras
  la odometría derivaba conservan ese error. La corrección se obtiene sobre todo al volver a
  lugares ya vistos, como el punto de partida.
- **El mapa crece sin límite** y se pierde al reiniciar; solo se guarda el vocabulario.
- **Necesita textura:** paredes lisas, poca luz o desenfoque por movimiento dan pocas esquinas.
- **Escala de la odometría:** si la velocidad comandada difiere mucho de la real, los puntos
  nuevos se triangulan con esa escala.
- **Rendimiento en la Pi 4:** estimado, no medido. Si va justo, baja `rate_hz`; bajar
  `orb_features` ahorra poco, porque domina la detección FAST.

## Parámetros — `config/localization.yaml`

> Mide `camera_pose` en el robot: la posición de la cámara respecto al centro entre las ruedas.

| Parámetro | Valor | Nota |
|---|---|---|
| `rate_hz` | 3.0 | Imágenes procesadas por segundo (súbelo tras medir en la Pi) |
| `camera_pose` | [0.08, 0, 0.15, 0, 0, 0] | x, y, z (m), roll, pitch, yaw de `camera_link` en `base_link` |
| `map_frame` / `odom_frame` / `base_frame` / `publish_tf` | `map` / `odom` / `base_link` / `true` | |
| `vocabulary_path` | `/data/vocabulary.npz` | Se carga si existe; si no, se entrena y se guarda |
| `orb_features` / `orb_fast_threshold` / `orb_levels` / `orb_scale_factor` | 500 / 20 / 8 / 1.2 | |
| `keyframe_distance` / `keyframe_angle` | 0.15 m / 0.26 rad | |
| `vocabulary_size` / `vocabulary_training_keyframes` | 500 / 20 | |
| `kd_trees` / `kd_checks` | 4 / 32 | Más `checks` = palabra exacta más a menudo, pero más lento |
| `candidate_keyframes` / `recent_keyframes` | 5 / 3 | |
| `max_hamming` / `ratio` | 50 / 0.8 | Emparejamiento |
| `min_inliers` / `pnp_reprojection_px` | 30 / 3.0 px | |
| `max_height_error` / `max_tilt` / `max_jump` | 0.05 m / 0.10 rad / 1.0 m | Plausibilidad de la pose |
| `correction_gain` | 0.3 | Fracción de la corrección aplicada por imagen |
| `triangulation_reprojection_px` / `min_parallax_deg` / `max_depth` | 2.0 px / 2° / 6 m | |
| `association_reprojection_px` / `triangulation_keyframes` | 5.0 px / 3 | |

## Pruebas

```bash
docker run --rm ghcr.io/ricardo964/robotbox:latest python3 -m pytest src/localizacion/test
```

Cubren los descriptores ORB, el vocabulario (KD-tree frente a fuerza bruta, TF-IDF,
recuperación de la imagen correcta, guardar y cargar) y la geometría (SE2, extrínsecos,
proyección, triangulación con ruido y filtro de paralaje, PnP con un 30 % de outliers). También
cubren el renderizador, que usa las mismas convenciones con un error de 0.01 px. Por último,
prueban el localizador de extremo a extremo (odometría perfecta, cierre de lazo con deriva,
rechazo de poses imposibles) y el nodo ROS (conversión de imágenes y odometría corregida). No
necesitan hardware ni cámara.
