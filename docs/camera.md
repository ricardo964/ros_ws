# Camera

USB webcam (Logitech C270) read with [`usb_cam`](https://github.com/ros-drivers/usb_cam) in
**MJPG at 30 fps**, 640×360. There is no package of its own: the `camera` container runs the
`usb_cam` node with the configuration and the **calibration (K matrix)** in `config/`. It feeds
`aruco_processing_node` ([aruco.md](aruco.md)).

`usb_cam` is not packaged for Lyrical, so the Docker image builds it from source.

## Launch

```bash
./docker/detect_devices.sh > .env    # picks the webcam /dev/videoN
docker compose up -d camera
```

The container runs:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __ns:=/camera -r __node:=camera \
  --params-file /config/usb_cam.yaml \
  -p camera_info_url:=file:///config/webcam_calibration.yaml
```

`docker-compose.yml` mounts `./config` at `/config` (read-only), so YAML changes apply with
`docker compose restart camera`. The image also carries a copy of `config/` for runs without
compose.

## Topics

| Topic | Type | Content |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | 640×360, `rgb8` (decoded MJPG), 30 fps |
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG (through `image_transport`), best over the network / WiFi |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | K, D, R, P from the calibration |

`frame_id = camera_optical_link` (ROS optical convention: z forward, x right, y down).

## Parameters: `config/usb_cam.yaml`

| Parameter | Value | Note |
|---|---|---|
| `video_device` | `/dev/video0` | Inside the container; the host device is set by `VIDEO_DEVICE` in `.env` |
| `pixel_format` | `mjpeg2rgb` | MJPG from the camera decoded to `rgb8` (YUYV only gives 10 fps at 1280×720) |
| `io_method` | `mmap` | |
| `image_width` × `image_height` | 640 × 360 | Must match the calibration |
| `framerate` | 30.0 | |
| `camera_name` | `webcam` | Must match `camera_name` in the calibration file |
| `frame_id` | `camera_optical_link` | |

## Calibration: `config/webcam_calibration.yaml`

Calibrated at 1280×720 and scaled by 0.5 to 640×360:

```
fx' = fx / 2        cx' = (cx + 0.5) / 2 − 0.5
fy' = fy / 2        cy' = (cy + 0.5) / 2 − 0.5
```

| Parameter | 640×360 (in use) |
|---|---|
| Focal length fx, fy | 722.95 / 724.15 px |
| Optical centre cx, cy | 321.85 / 188.45 px |
| Distortion k1, k2, p1, p2, k3 | 0.092, 0.174, 0.0025, 0.0026, −1.43 |

> Only valid for **640×360**. For the best accuracy, recalibrate at that resolution. ArUco
> distances depend directly on fx and fy.

### Recalibrate

```bash
sudo apt install ros-lyrical-camera-calibration
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 \
  --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

Copy the values from `ost.yaml` into `config/webcam_calibration.yaml` and run
`docker compose restart camera`.

## Diagnostics

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
docker compose logs -f camera
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```
