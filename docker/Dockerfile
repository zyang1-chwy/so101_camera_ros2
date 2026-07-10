FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    ros-humble-cv-bridge \
    ros-humble-realsense2-camera \
    ros-humble-rosidl-default-generators \
    ros-humble-rosidl-default-runtime \
    ros-humble-geometry-msgs \
    ros-humble-std-msgs \
    ros-humble-rqt-image-view \
    ros-humble-rviz2 \
    ros-humble-sensor-msgs \
    ros-humble-tf2-ros \
    ros-humble-rmw-fastrtps-cpp \
    usbutils \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /camera_ws
COPY ros2_ws/src ./src

RUN source /opt/ros/humble/setup.bash && colcon build --symlink-install

CMD ["bash"]
