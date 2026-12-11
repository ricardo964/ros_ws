# Robot ROS 2 Lyrical image (amd64 and arm64 / Raspberry Pi 4)
#   docker build -t ghcr.io/ricardo964/robotbox:latest .
#   docker compose up -d camera sensors motor control localization navigation
# For the Pi it can be built on a PC:
#   docker buildx build --platform linux/arm64 -t ghcr.io/ricardo964/robotbox:latest --load .
FROM ros:lyrical-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_WS=/ros_ws \
    LG_WD=/tmp

# usb_cam is not packaged for Lyrical: built from source below. v4l-utils for diagnostics.
# python3-rpi-lgpio: RPi.GPIO API on top of lgpio (/dev/gpiochip0), used by the sensores and motor packages.
RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        v4l-utils \
        python3-rpi-lgpio \
    && rm -rf /var/lib/apt/lists/*

WORKDIR ${ROS_WS}
ARG USB_CAM_REF=main
RUN git clone --depth 1 --branch ${USB_CAM_REF} https://github.com/ros-drivers/usb_cam.git src/usb_cam

# usb_cam in its own layer (slow to compile): changes in src/ do not rebuild it.
# rosdep pulls its dependencies (ffmpeg, cv_bridge, camera_info_manager, image_transport...)
# usb_cam builds with -Werror and uses APIs deprecated in Lyrical: keep those as warnings.
RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/* \
    && . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release \
        "-DCMAKE_CXX_FLAGS=-Wno-error=deprecated-declarations" \
    && rm -rf build log

# Workspace packages (sensores, motor, control, navegacion, localizacion)
COPY src ./src
RUN apt-get update \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/* \
    && . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --event-handlers console_direct- --packages-skip usb_cam \
    && rm -rf build log

# Default camera parameters and calibration (docker-compose mounts ./config over them)
COPY config /config

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

# usb_cam publishes /camera/image_raw, /camera/image_raw/compressed and /camera/camera_info
CMD ["ros2", "run", "usb_cam", "usb_cam_node_exe", "--ros-args", \
     "-r", "__ns:=/camera", "-r", "__node:=camera", \
     "--params-file", "/config/usb_cam.yaml", \
     "-p", "camera_info_url:=file:///config/webcam_calibration.yaml"]
