# Robot ROS 2 Lyrical image (amd64 and arm64 / Raspberry Pi 4): motor and sensores packages
#   docker build -t ghcr.io/ricardo964/robotbox:latest .
#   docker compose up -d sensors motor
# For the Pi it can be built on a PC:
#   docker buildx build --platform linux/arm64 -t ghcr.io/ricardo964/robotbox:latest --load .
FROM ros:lyrical-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_WS=/ros_ws \
    LG_WD=/tmp

# python3-rpi-lgpio: RPi.GPIO API on top of lgpio (/dev/gpiochip0), used by sensores and motor
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-rpi-lgpio \
    && rm -rf /var/lib/apt/lists/*

WORKDIR ${ROS_WS}
COPY src ./src
RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/* \
    && . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --event-handlers console_direct- \
    && rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

CMD ["ros2", "launch", "sensores", "sensors.launch.py"]
