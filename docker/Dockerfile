# SPDX-License-Identifier: Apache-2.0
# Headless Jazzy image for the dual-Panda shared-band check.
# No GPU, RViz, Gazebo, or desktop packages.
# Base digest and apt versions pinned 2026-11-30 (America/Phoenix)
# from coopfab-sim:jazzy / ros:jazzy-ros-base-noble.
FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git=1:2.43.0-1ubuntu7.4 \
        python3-colcon-common-extensions=0.3.0-100 \
        python3-pytest=7.4.4-1 \
        ros-jazzy-moveit=2.12.4-1noble.20261105.193356 \
        ros-jazzy-moveit-configs-utils=2.12.4-1noble.20261105.125911 \
        ros-jazzy-moveit-kinematics=2.12.4-1noble.20261105.175232 \
        ros-jazzy-moveit-planners-ompl=2.12.4-1noble.20261105.174055 \
        ros-jazzy-moveit-ros-move-group=2.12.4-1noble.20261105.180211 \
        ros-jazzy-dual-arm-panda-moveit-config=3.1.0-1noble.20261105.114918 \
        ros-jazzy-rosbag2=0.26.11-1noble.20261105.164454 \
        ros-jazzy-rosbag2-storage-mcap=0.26.11-1noble.20261105.125916 \
        ros-jazzy-launch-testing-ros=0.26.13-1noble.20261105.101710 \
        ros-jazzy-ros2-control=4.50.0-1noble.20261105.150451 \
        ros-jazzy-ros2-controllers=4.43.1-1noble.20261105.164907 \
        ros-jazzy-joint-state-broadcaster=4.43.1-1noble.20261105.142814 \
        ros-jazzy-joint-trajectory-controller=4.43.1-1noble.20261105.142658 \
        ros-jazzy-robot-state-publisher=3.3.4-1noble.20261105.103958 \
        ros-jazzy-xacro=2.1.1-1noble.20261025.230251 \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -m 777 /ws

WORKDIR /ws
