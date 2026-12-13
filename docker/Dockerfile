FROM osrf/ros:lyrical-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=lyrical \
    PYTHONUNBUFFERED=1

# Sync base Lyrical ABI packages and install UR5e simulation, Gazebo (Jetty), MoveIt 2, TF2, and Python deps
RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
    git \
    mosquitto-clients \
    python3-colcon-common-extensions \
    python3-defusedxml \
    python3-paho-mqtt \
    python3-pytest \
    python3-rosdep \
    python3-vcstool \
    ros-lyrical-controller-manager \
    ros-lyrical-gz-ros2-control \
    ros-lyrical-joint-trajectory-controller \
    ros-lyrical-moveit \
    ros-lyrical-moveit-msgs \
    ros-lyrical-ros-gz \
    ros-lyrical-ros2controlcli \
    ros-lyrical-tf2-geometry-msgs \
    ros-lyrical-tf2-ros \
    ros-lyrical-ur-description \
    ros-lyrical-ur-moveit-config \
    ros-lyrical-ur-robot-driver \
    ros-lyrical-ur-simulation-gz \
    ros-lyrical-vision-msgs \
    && rm -rf /var/lib/apt/lists/*

# Install Mosquitto broker in-container on localhost (separate layer preserves ROS base cache)
RUN apt-get update && apt-get install -y --no-install-recommends \
    mosquitto \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Copy workspace sources and build
COPY ros2_ws/src /ros2_ws/src

SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build --symlink-install

COPY mosquitto/config/mosquitto.conf /etc/mosquitto/mosquitto.conf
COPY docker/entrypoint.sh /entrypoint.sh
RUN sed -i 's/\r$//' /entrypoint.sh /etc/mosquitto/mosquitto.conf && chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
