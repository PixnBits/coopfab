# SPDX-License-Identifier: Apache-2.0
# Headless Jazzy image for the dual-Panda shared-band check.
# No GPU, RViz, Gazebo, or desktop packages.
FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git \
        python3-colcon-common-extensions \
        python3-pytest \
        ros-jazzy-moveit \
        ros-jazzy-moveit-configs-utils \
        ros-jazzy-moveit-kinematics \
        ros-jazzy-moveit-planners-ompl \
        ros-jazzy-moveit-ros-move-group \
        ros-jazzy-dual-arm-panda-moveit-config \
        ros-jazzy-rosbag2 \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-launch-testing-ros \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-joint-state-broadcaster \
        ros-jazzy-joint-trajectory-controller \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -m 777 /ws

WORKDIR /ws
