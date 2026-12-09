# Cámara

Webcam USB (Logitech C270) leída con [`usb_cam`](https://github.com/ros-drivers/usb_cam) en
**MJPG a 30 fps**, 640×360. No hay paquete propio: el contenedor ejecuta directamente el nodo
de `usb_cam` con la configuración y la **calibración (matriz K)** de `config/`.

`usb_cam` no está empaquetado para Lyrical: la imagen Docker lo compila desde el código fuente.

## Lanzar

```bash
./docker/detect_devices.sh > .env    # elige la webcam /dev/videoN
docker compose up -d camera
```

El comando del contenedor (`CMD` del `Dockerfile`) es:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __ns:=/camera -r __node:=camera \
  --params-file /config/usb_cam.yaml \
  -p camera_info_url:=file:///config/webcam_calibration.yaml
```

`docker-compose.yml` monta `./config` en `/config` (sólo lectura), así que los cambios en los
YAML se aplican con `docker compose restart camera`. La imagen también lleva una copia de
`config/` por si se ejecuta sin compose.

## Tópicos

| Tópico | Tipo | Contenido |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | 640×360, `rgb8` (MJPG decodificado), 30 fps |
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG (vía `image_transport`), ideal por red / WiFi |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | K, D, R, P de la calibración |

`frame_id = camera_optical_link` (convención óptica de ROS: z hacia adelante, x a la
derecha, y hacia abajo).

## Parámetros — `config/usb_cam.yaml`

| Parámetro | Valor | Nota |
|---|---|---|
| `video_device` | `/dev/video0` | Dentro del contenedor; el dispositivo real del host lo fija `VIDEO_DEVICE` en `.env` |
| `pixel_format` | `mjpeg2rgb` | MJPG de la cámara decodificado a `rgb8` (YUYV sólo da 10 fps a 1280×720) |
| `io_method` | `mmap` | |
| `image_width` × `image_height` | 640 × 360 | Debe coincidir con la calibración |
| `framerate` | 30.0 | |
| `camera_name` | `webcam` | Debe coincidir con `camera_name` del archivo de calibración |
| `frame_id` | `camera_optical_link` | |

## Calibración — `config/webcam_calibration.yaml`

Calibración hecha a 1280×720 y escalada por 0.5 a 640×360:

```
fx' = fx / 2        cx' = (cx + 0.5) / 2 − 0.5
fy' = fy / 2        cy' = (cy + 0.5) / 2 − 0.5
```

| Parámetro | 640×360 (en uso) |
|---|---|
| Distancia focal fx, fy | 722.95 / 724.15 px |
| Centro óptico cx, cy | 321.85 / 188.45 px |
| Distorsión k1, k2, p1, p2, k3 | 0.092, 0.174, 0.0025, 0.0026, −1.43 |

> ⚠️ Sólo vale para **640×360**. Para máxima precisión conviene recalibrar a esa resolución.

### Recalibrar

```bash
sudo apt install ros-lyrical-camera-calibration
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 \
  --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

Copiar los valores de `ost.yaml` a `config/webcam_calibration.yaml` y ejecutar
`docker compose restart camera`.

## Diagnóstico

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
docker compose logs -f camera
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```
