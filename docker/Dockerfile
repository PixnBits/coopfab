# SPDX-License-Identifier: Apache-2.0
# Headless Jazzy image for the dual SO-101 shared-band check.
# No GPU, no MuJoCo, and no desktop packages. The launch does not start
# gz-gui or RViz and does not use a GPU. rviz2 stays in the image:
# ros-jazzy-ros-gz Depends on ros-gz-sim-demos, and ros-jazzy-moveit
# Depends on moveit-ros-visualization; both Depends include rviz2.
# Dropping the ros-gz metapackage does not remove rviz2 while moveit stays.
# Gazebo Harmonic (gz sim 8.x) is installed for the optional server-only
# launch/headless_gz.launch.py path. The default launch is still mock
# hardware.
# Base digest and the original apt versions pinned 2026-11-30 (America/Phoenix)
# from coopfab-sim:jazzy / ros:jazzy-ros-base-noble.
# gz-* vendor, sdformat-vendor, and rviz pins match dpkg-query on that image
# (2026-12-04).
# SO-101 description: https://github.com/ros-physical-ai/ros2_so_arm
#   e166df9d51f43b24da9b99047c6c51c306bda74f (package so_arm101_description only).
# feetech_ros2_driver apt pin matches package.xml at
#   18aed7fb26d3e2b4c0b47762f39d8698b7032422 (not built from source).
FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# Gazebo transport stays on loopback so `docker run --network none` can
# still pass discovery between gz sim and ros_gz_bridge.
ENV GZ_IP=127.0.0.1
ENV GZ_PARTITION=coopfab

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
        ros-jazzy-rosbag2=0.26.11-1noble.20261105.164454 \
        ros-jazzy-rosbag2-storage-mcap=0.26.11-1noble.20261105.125916 \
        ros-jazzy-launch-testing-ros=0.26.13-1noble.20261105.101710 \
        ros-jazzy-ros2-control=4.50.0-1noble.20261105.150451 \
        ros-jazzy-ros2-controllers=4.43.1-1noble.20261105.164907 \
        ros-jazzy-joint-state-broadcaster=4.43.1-1noble.20261105.142814 \
        ros-jazzy-joint-trajectory-controller=4.43.1-1noble.20261105.142658 \
        ros-jazzy-parallel-gripper-controller=4.43.1-1noble.20261105.143416 \
        ros-jazzy-position-controllers=4.43.1-1noble.20261105.145637 \
        ros-jazzy-feetech-ros2-driver=0.2.2-1noble.20261105.145749 \
        ros-jazzy-robot-state-publisher=3.3.4-1noble.20261105.103958 \
        ros-jazzy-xacro=2.1.1-1noble.20261025.230251 \
        ros-jazzy-ros-gz=1.0.25-1noble.20261105.155008 \
        ros-jazzy-ros-gz-sim=1.0.25-1noble.20261105.125630 \
        ros-jazzy-ros-gz-bridge=1.0.25-1noble.20261105.093704 \
        ros-jazzy-gz-ros2-control=1.2.20-1noble.20261105.145510 \
        ros-jazzy-gz-cmake-vendor=0.0.12-1noble.20261025.230435 \
        ros-jazzy-gz-common-vendor=0.0.10-1noble.20261031.120939 \
        ros-jazzy-gz-dartsim-vendor=0.0.3-1noble.20260225.232143 \
        ros-jazzy-gz-fuel-tools-vendor=0.0.6-1noble.20261031.123122 \
        ros-jazzy-gz-gui-vendor=0.0.5-1noble.20261031.124008 \
        ros-jazzy-gz-math-vendor=0.0.11-1noble.20261025.231053 \
        ros-jazzy-gz-msgs-vendor=0.0.8-1noble.20261031.121010 \
        ros-jazzy-gz-ogre-next-vendor=0.0.5-1noble.20260225.232146 \
        ros-jazzy-gz-physics-vendor=0.0.10-1noble.20261031.122410 \
        ros-jazzy-gz-plugin-vendor=0.0.5-1noble.20261025.231105 \
        ros-jazzy-gz-rendering-vendor=0.0.8-1noble.20261031.121817 \
        ros-jazzy-gz-sensors-vendor=0.0.7-1noble.20261031.124010 \
        ros-jazzy-gz-sim-vendor=0.0.13-1noble.20261031.125555 \
        ros-jazzy-gz-tools-vendor=0.0.8-1noble.20261025.230735 \
        ros-jazzy-gz-transport-vendor=0.0.9-1noble.20261031.122401 \
        ros-jazzy-gz-utils-vendor=0.0.5-1noble.20261025.230754 \
        ros-jazzy-sdformat-vendor=0.0.14-1noble.20261031.120928 \
        ros-jazzy-rviz-assimp-vendor=14.1.24-1noble.20260911.033744 \
        ros-jazzy-rviz-common=14.1.24-1noble.20261105.104010 \
        ros-jazzy-rviz-default-plugins=14.1.24-1noble.20261105.110836 \
        ros-jazzy-rviz-ogre-vendor=14.1.24-1noble.20260911.033743 \
        ros-jazzy-rviz-rendering=14.1.24-1noble.20261031.122134 \
        ros-jazzy-rviz2=14.1.24-1noble.20261105.153247 \
    && rm -rf /var/lib/apt/lists/*

# Fetch the pinned ros2_so_arm commit and install only so_arm101_description.
# Meshes stay in the image install space; they are not vendored into the repo.
ARG SO_ARM_SHA=e166df9d51f43b24da9b99047c6c51c306bda74f
RUN <<EOF
set -eux
mkdir -p /tmp/ros2_so_arm /opt/so_arm_ws/src
cd /tmp/ros2_so_arm
git init
git remote add origin https://github.com/ros-physical-ai/ros2_so_arm.git
git fetch --depth 1 origin ${SO_ARM_SHA}
git checkout FETCH_HEAD
test "$(git rev-parse HEAD)" = "${SO_ARM_SHA}"
cp -a so_arm101_description /opt/so_arm_ws/src/
cd /opt/so_arm_ws
set +e
set +u
. /opt/ros/jazzy/setup.sh
set -e
colcon build --packages-select so_arm101_description
test -f /opt/so_arm_ws/install/setup.bash
rm -rf /tmp/ros2_so_arm /opt/so_arm_ws/build /opt/so_arm_ws/log /opt/so_arm_ws/src
EOF

RUN mkdir -m 777 /ws

WORKDIR /ws
