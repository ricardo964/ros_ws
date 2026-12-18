# Package `aruco_processing`: `aruco_processing_node`

Perception only: it detects ArUco markers (`DICT_4X4_50`) in the camera image and measures
them. It does not decide anything. Requires OpenCV ≥ 4.7 with the `cv2.aruco.ArucoDetector`
API; the node checks the version at startup and stops with a clear message if the API is
missing.

## Topics

| Topic | Type | Note |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | in. `KEEP_LAST`, depth 1: when processing is slower than the camera, old frames are dropped and the newest is always processed. |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | in. Intrinsics. Until it arrives, the YAML defaults are used and a warning says distances are approximate. |
| `aruco/detections` | `robot_interfaces/ArucoDetectionArray` | out. Every processed frame, possibly empty. Several detections can share an id. |
| `aruco/debug_image` | `sensor_msgs/Image` (bgr8) | out. Only when `debug_image: true`. Shows the marker outline, its axes and the distance. |

The image callback only stores the latest frame; a worker thread processes it. A slow frame
therefore never blocks the executor.

## What is measured

The detector is `cv2.aruco.ArucoDetector(...).detectMarkers(gray)`. The pose comes from
`cv2.solvePnP(..., flags=SOLVEPNP_IPPE_SQUARE)` with the corner points
`(-s/2, s/2, 0), (s/2, s/2, 0), (s/2, -s/2, 0), (-s/2, -s/2, 0)`, in the detector's corner order
(the deprecated `estimatePoseSingleMarkers` is not used).

| Field | Definition |
|---|---|
| `distance_m` | `‖tvec‖`, camera–marker distance. Smoothed with an EMA (`distance_ema_alpha`) per **track**: detections of the same id are kept apart by bearing, so two markers with id 0 seen at once do not mix. |
| `bearing_rad` | `atan2(−tvec.x, tvec.z)`, + = marker to the left |
| `center_error_norm` | `(cx − W/2) / (W/2)` in [−1, 1], where `cx` is the mean of the 4 corners; + = right of the image centre |
| `in_plane_rot_deg` | 0/90/180/270, from the direction of the marker's top edge (corner 0 → 1), counter-clockwise as seen |
| `marker_yaw_rad` | Yaw of the marker relative to the camera: 0 when it faces the camera squarely |
| `area_px` | Area of the marker in the image. Detections below `min_area_px` are discarded. |

## Marker size: verify it

`marker_size_m` (0.193 m, replacing the old `aruco_marke_side_lenght` constant) is the side
of the **black outer square**, **without the white margin**. If it was measured with the
margin, every distance comes out too large, in proportion.

1. Measure the printed black square with a ruler, edge to edge of the black border. Set it in
   `config/aruco.yaml` (`marker_size_m`), and in `mission.yaml` (`marker_size_m`) as well.
2. Put the camera 1.00 m from the marker, measured from the lens and with the marker facing it.
   Run `ros2 topic echo /aruco/detections --field detections`. `distance_m` must read
   1.00 ± 0.02 m.
3. Repeat at 0.6 m and 2.0 m. An error that is the same **percentage** at every distance means
   a wrong `marker_size_m`. An error that grows towards the image edges means a wrong
   calibration (`config/webcam_calibration.yaml`).

A marker of a different size can still be used: give its landmark `size=` in the `.aru` file,
and `mission_node` rescales the distance.

## Closest usable distance

With the C270 at 640×360 (fy ≈ 724 px), a 0.193 m marker fills the whole image height at
`0.193 × 724 / 360 ≈ 0.39 m`. Closer than that it cannot be detected. The mission compiler
asks for stop distances ≥ 0.49 m (80 % of the height, `max_marker_fill`). For closer stops, use
smaller markers (`size=`). A lower camera resolution does not help: the ratio stays the same.

## Parameters: `config/aruco.yaml`

| Parameter | Default | Note |
|---|---|---|
| `marker_size_m` | 0.193 | Black square, without the margin |
| `aruco_dictionary` | `DICT_4X4_50` | |
| `default_camera_matrix`, `default_dist_coeffs` | C270 640×360 | Only used without `camera_info` |
| `min_area_px` | 400 | Smaller detections are discarded |
| `distance_ema_alpha` | 0.5 | 1 = no smoothing |
| `track_gate_rad`, `track_max_age_s` | 0.2, 0.5 | Matching of same-id detections across frames |
| `debug_image` | false | |

## Tests

```bash
cd src/aruco_processing && python3 -m pytest -q test
```

The tests render synthetic images of markers at known poses (with OpenCV) and check:

- distance, bearing, sign conventions, in-plane rotation and the area filter;
- the per-track EMA with repeated ids;
- the OpenCV version check.
