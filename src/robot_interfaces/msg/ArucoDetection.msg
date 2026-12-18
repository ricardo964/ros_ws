# One ArUco marker seen in one camera frame (published by aruco_processing_node).
builtin_interfaces/Time stamp   # stamp of the image the marker was detected in
int32   id
float64 distance_m         # ||tvec||, Euclidean camera -> marker distance (EMA-filtered per track)
float64 bearing_rad        # atan2(-tvec.x, tvec.z); + = marker to the left (REP-103)
float64 center_error_norm  # (cx - W/2) / (W/2), in [-1, 1]; + = marker right of the image center
float64 in_plane_rot_deg   # 0/90/180/270: marker rotation in the image plane, counter-clockwise as seen
float64 marker_yaw_rad     # marker yaw relative to the camera (from rvec); 0 = facing the camera
float64 area_px            # marker area in the image, px^2
