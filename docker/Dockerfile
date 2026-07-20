FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-pip \
    ros-humble-cv-bridge \
    ros-humble-realsense2-camera \
    ros-humble-rosidl-default-generators \
    ros-humble-rosidl-default-runtime \
    ros-humble-geometry-msgs \
    ros-humble-std-msgs \
    ros-humble-rqt-image-view \
    ros-humble-rviz2 \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-sensor-msgs \
    ros-humble-tf2-ros \
    ros-humble-rmw-fastrtps-cpp \
    usbutils \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

# The live SO-101 feedback publisher talks directly to the STS3215 read
# registers.  It does not depend on a full LeRobot installation.
RUN python3 -m pip install --no-cache-dir feetech-servo-sdk

WORKDIR /camera_ws
COPY ros2_ws/src ./src

RUN source /opt/ros/humble/setup.bash && colcon build --symlink-install

CMD ["bash"]
