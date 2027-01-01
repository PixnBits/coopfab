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
# ROS debs come from the 2026-11-16 Jazzy snapshot, not packages.ros.org.
# That snapshot key expires 2027-06-01. Snapshots get no security updates
# and are kept for at least six months.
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

COPY docker/ros-snapshots-archive-keyring.asc /tmp/ros-snapshots-archive-keyring.asc

# The snapshot repository is signed by its own key. The build fails unless
# that keyring has exactly one primary fingerprint.
RUN <<'EOF'
set -eux
install -d -m 0755 /etc/apt/keyrings
gpg --dearmor --output /etc/apt/keyrings/ros-snapshots-archive-keyring.gpg /tmp/ros-snapshots-archive-keyring.asc
rm -f /tmp/ros-snapshots-archive-keyring.asc
primaries=$(gpg --show-keys --with-colons /etc/apt/keyrings/ros-snapshots-archive-keyring.gpg | awk -F: '
  $1 == "pub" { want = 1; next }
  $1 == "fpr" && want { print $10; want = 0; n++; next }
  $1 == "sub" { want = 0 }
  END { if (n != 1) exit 1 }
')
test "$primaries" = "4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA"
apt-get remove -y ros2-apt-source
if grep -R -n 'packages.ros.org' /etc/apt/sources.list /etc/apt/sources.list.d; then
  echo "live ROS repo is still configured" >&2
  exit 1
fi
cat >/etc/apt/sources.list.d/ros2-snapshots.sources <<'SRC'
Types: deb
URIs: http://snapshots.ros.org/jazzy/2026-11-16/ubuntu
Suites: noble
Components: main
Signed-By: /etc/apt/keyrings/ros-snapshots-archive-keyring.gpg
SRC
apt-get update
found=0
for rel in /var/lib/apt/lists/*snapshots.ros.org*Release; do
  if [ ! -f "$rel" ]; then
    continue
  fi
  found=1
  if grep -q '^Valid-Until:' "$rel"; then
    until=$(grep '^Valid-Until:' "$rel" | head -1 | sed 's/^Valid-Until: *//')
    until_epoch=$(date -u -d "$until" +%s)
    now=$(date -u +%s)
    if [ "$until_epoch" -lt "$now" ]; then
      echo "snapshot Valid-Until expired: $until" >&2
      exit 1
    fi
  fi
done
test "$found" -eq 1
if find /var/lib/apt/lists -name '*packages.ros.org*' | grep -q .; then
  echo "live ROS package lists were fetched" >&2
  exit 1
fi
apt-get install -y --no-install-recommends \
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
        ros-jazzy-rviz2=14.1.24-1noble.20261105.153247
rm -rf /var/lib/apt/lists/*
EOF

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

# Issue #4: a failed service-reply write must not abort controller_manager.
# Rebuild only librmw_fastrtps_shared_cpp.so from the upstream commit that
# matches the installed 8.4.5 deb. See docker/patches/README.md.
ARG RMW_FASTRTPS_SHA=6bba0a746ba362ead10585bf4f4bbc49d62e0955
COPY docker/patches/rmw-fastrtps-8.4.5-issue4-drop-reply.patch /tmp/issue4-rmw.patch
RUN <<'EOF'
set -eux
ver=$(dpkg-query -W -f '${Version}' ros-jazzy-rmw-fastrtps-shared-cpp)
case "$ver" in
  8.4.5-*) ;;
  *)
    echo "installed rmw_fastrtps_shared_cpp is ${ver}, expected 8.4.5" >&2
    exit 1
    ;;
esac
rm -rf /tmp/rmw_fastrtps /tmp/rmw_ws
mkdir -p /tmp/rmw_fastrtps /tmp/rmw_ws/src
cd /tmp/rmw_fastrtps
git init
git remote add origin https://github.com/ros2/rmw_fastrtps.git
git fetch --depth 1 origin "${RMW_FASTRTPS_SHA}"
git checkout FETCH_HEAD
test "$(git rev-parse HEAD)" = "${RMW_FASTRTPS_SHA}"
grep -q '<version>8.4.5</version>' rmw_fastrtps_shared_cpp/package.xml
git apply /tmp/issue4-rmw.patch
cp -a rmw_fastrtps_shared_cpp /tmp/rmw_ws/src/
cd /tmp/rmw_ws
set +e
set +u
. /opt/ros/jazzy/setup.sh
set -e
colcon build --packages-select rmw_fastrtps_shared_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
lib=/tmp/rmw_ws/install/rmw_fastrtps_shared_cpp/lib/librmw_fastrtps_shared_cpp.so
test -f "$lib"
soname=$(readelf -d "$lib" | awk -F'[][]' '/SONAME/ {print $2}')
test "$soname" = "librmw_fastrtps_shared_cpp.so"
marker='COOPFAB_RMW_ISSUE4_PATCH rmw_fastrtps 8.4.5 6bba0a746ba362ead10585bf4f4bbc49d62e0955'
grep -a -F -q "$marker" "$lib"
cp -a "$lib" /opt/ros/jazzy/lib/librmw_fastrtps_shared_cpp.so
grep -a -F -q "$marker" /opt/ros/jazzy/lib/librmw_fastrtps_shared_cpp.so
rm -rf /tmp/rmw_fastrtps /tmp/rmw_ws /tmp/issue4-rmw.patch
EOF

# Ubuntu noble universe slic3r, pinned by the dpkg version. It is not in
# the ROS snapshot and it is not fetched from an external CDN. The test
# run stays --network none; this package is installed only at image build.
RUN <<'EOF'
set -eux
apt-get update
apt-get install -y --no-install-recommends slic3r=1.3.0+dfsg1-5build6
test "$(dpkg-query -W -f '${Version}' slic3r)" = "1.3.0+dfsg1-5build6"
slic3r --version
rm -rf /var/lib/apt/lists/*
EOF

# Phase 6 slice 1: Nav2 and the ros2_control diff-drive controller.
# Versions are the 2026-11-16 Jazzy snapshot. navigation2 pulls the
# planner, controller, behavior, BT, map, and lifecycle packages.
# nav2-bringup is not installed: it Depends on slam-toolbox and the
# turtlebot3/4 minimal sims, and this slice uses a static map and a
# placeholder base instead. No camera packages.
RUN <<'EOF'
set -eux
apt-get update
apt-get install -y --no-install-recommends \
        ros-jazzy-navigation2=1.3.14-1noble.20261109.092756 \
        ros-jazzy-diff-drive-controller=4.43.1-1noble.20261105.141205
test "$(dpkg-query -W -f '${Version}' ros-jazzy-navigation2)" = "1.3.14-1noble.20261109.092756"
test "$(dpkg-query -W -f '${Version}' ros-jazzy-diff-drive-controller)" = "4.43.1-1noble.20261105.141205"
rm -rf /var/lib/apt/lists/*
EOF

# Phase 6 slice 2: pinned Open-RMF runtime from the same 2026-11-16
# snapshot. This layer is after the slice-1 Nav2 layer. It does not
# install rmf-dev, the rmf_demos family, traffic-editor, or visualization
# packages. The issue #4 shared library must be unchanged.
RUN <<'EOF'
set -eux
if grep -R -n 'packages.ros.org' /etc/apt/sources.list /etc/apt/sources.list.d; then
  echo "live ROS repo is still configured" >&2
  exit 1
fi
apt-get update
found=0
for rel in /var/lib/apt/lists/*snapshots.ros.org*Release; do
  if [ ! -f "$rel" ]; then
    continue
  fi
  found=1
  if grep -q '^Valid-Until:' "$rel"; then
    until=$(grep '^Valid-Until:' "$rel" | head -1 | sed 's/^Valid-Until: *//')
    until_epoch=$(date -u -d "$until" +%s)
    now=$(date -u +%s)
    if [ "$until_epoch" -lt "$now" ]; then
      echo "snapshot Valid-Until expired: $until" >&2
      exit 1
    fi
  fi
done
test "$found" -eq 1
if find /var/lib/apt/lists -name '*packages.ros.org*' | grep -q .; then
  echo "live ROS package lists were fetched" >&2
  exit 1
fi
rmw_lib=/opt/ros/jazzy/lib/librmw_fastrtps_shared_cpp.so
marker='COOPFAB_RMW_ISSUE4_PATCH rmw_fastrtps 8.4.5 6bba0a746ba362ead10585bf4f4bbc49d62e0955'
grep -a -F -q "$marker" "$rmw_lib"
sha_before=$(sha256sum "$rmw_lib" | awk '{print $1}')
dpkg-query -W -f '${Package} ${Version}\n' | sort > /tmp/dpkg-before.txt
sim=$(apt-get install -s --no-install-recommends --no-upgrade \
  python3-pyrsistent=0.20.0-1build2 \
  python3-jsonschema=4.10.3-2ubuntu1 \
  ros-jazzy-nlohmann-json-schema-validator-vendor=0.4.1-1noble.20260225.235755 \
  ros-jazzy-pybind11-json-vendor=0.4.2-1noble.20260226.002736 \
  ros-jazzy-rmf-api-msgs=0.3.1-1noble.20260225.225114 \
  ros-jazzy-rmf-utils=1.6.2-1noble.20260225.141159 \
  ros-jazzy-rmf-traffic=3.3.3-1noble.20260603.151845 \
  ros-jazzy-rmf-battery=0.3.1-1noble.20260604.024943 \
  ros-jazzy-rmf-building-map-msgs=1.4.1-1noble.20261105.060657 \
  ros-jazzy-rmf-dispenser-msgs=3.3.1-1noble.20261105.060700 \
  ros-jazzy-rmf-door-msgs=3.3.1-1noble.20261105.053501 \
  ros-jazzy-rmf-fleet-msgs=3.3.1-1noble.20261105.053508 \
  ros-jazzy-rmf-ingestor-msgs=3.3.1-1noble.20261105.060902 \
  ros-jazzy-rmf-lift-msgs=3.3.1-1noble.20261105.053520 \
  ros-jazzy-rmf-task=2.5.1-1noble.20260604.104302 \
  ros-jazzy-rmf-task-msgs=3.3.1-1noble.20261105.060907 \
  ros-jazzy-rmf-site-map-msgs=3.3.1-1noble.20261105.053526 \
  ros-jazzy-rmf-traffic-msgs=3.3.1-1noble.20261105.060722 \
  ros-jazzy-rmf-traffic-ros2=2.7.2-1noble.20261105.090209 \
  libwebsocketpp-dev=0.8.2-4 \
  ros-jazzy-rmf-websocket=2.7.2-1noble.20261105.102820 \
  ros-jazzy-rmf-task-ros2=2.7.2-1noble.20261105.103413 \
  ros-jazzy-rmf-task-sequence=2.5.1-1noble.20260604.105336 \
  ros-jazzy-rmf-fleet-adapter=2.7.2-1noble.20261105.104417 \
  ros-jazzy-rmf-fleet-adapter-python=2.7.2-1noble.20261105.113456)
printf '%s\n' "$sim"
printf '%s\n' "$sim" | grep -q '^0 upgraded, 25 newly installed, 0 to remove'
apt-get install -y --no-install-recommends --no-upgrade \
  python3-pyrsistent=0.20.0-1build2 \
  python3-jsonschema=4.10.3-2ubuntu1 \
  ros-jazzy-nlohmann-json-schema-validator-vendor=0.4.1-1noble.20260225.235755 \
  ros-jazzy-pybind11-json-vendor=0.4.2-1noble.20260226.002736 \
  ros-jazzy-rmf-api-msgs=0.3.1-1noble.20260225.225114 \
  ros-jazzy-rmf-utils=1.6.2-1noble.20260225.141159 \
  ros-jazzy-rmf-traffic=3.3.3-1noble.20260603.151845 \
  ros-jazzy-rmf-battery=0.3.1-1noble.20260604.024943 \
  ros-jazzy-rmf-building-map-msgs=1.4.1-1noble.20261105.060657 \
  ros-jazzy-rmf-dispenser-msgs=3.3.1-1noble.20261105.060700 \
  ros-jazzy-rmf-door-msgs=3.3.1-1noble.20261105.053501 \
  ros-jazzy-rmf-fleet-msgs=3.3.1-1noble.20261105.053508 \
  ros-jazzy-rmf-ingestor-msgs=3.3.1-1noble.20261105.060902 \
  ros-jazzy-rmf-lift-msgs=3.3.1-1noble.20261105.053520 \
  ros-jazzy-rmf-task=2.5.1-1noble.20260604.104302 \
  ros-jazzy-rmf-task-msgs=3.3.1-1noble.20261105.060907 \
  ros-jazzy-rmf-site-map-msgs=3.3.1-1noble.20261105.053526 \
  ros-jazzy-rmf-traffic-msgs=3.3.1-1noble.20261105.060722 \
  ros-jazzy-rmf-traffic-ros2=2.7.2-1noble.20261105.090209 \
  libwebsocketpp-dev=0.8.2-4 \
  ros-jazzy-rmf-websocket=2.7.2-1noble.20261105.102820 \
  ros-jazzy-rmf-task-ros2=2.7.2-1noble.20261105.103413 \
  ros-jazzy-rmf-task-sequence=2.5.1-1noble.20260604.105336 \
  ros-jazzy-rmf-fleet-adapter=2.7.2-1noble.20261105.104417 \
  ros-jazzy-rmf-fleet-adapter-python=2.7.2-1noble.20261105.113456
for spec in \
  python3-pyrsistent=0.20.0-1build2 \
  python3-jsonschema=4.10.3-2ubuntu1 \
  ros-jazzy-nlohmann-json-schema-validator-vendor=0.4.1-1noble.20260225.235755 \
  ros-jazzy-pybind11-json-vendor=0.4.2-1noble.20260226.002736 \
  ros-jazzy-rmf-api-msgs=0.3.1-1noble.20260225.225114 \
  ros-jazzy-rmf-utils=1.6.2-1noble.20260225.141159 \
  ros-jazzy-rmf-traffic=3.3.3-1noble.20260603.151845 \
  ros-jazzy-rmf-battery=0.3.1-1noble.20260604.024943 \
  ros-jazzy-rmf-building-map-msgs=1.4.1-1noble.20261105.060657 \
  ros-jazzy-rmf-dispenser-msgs=3.3.1-1noble.20261105.060700 \
  ros-jazzy-rmf-door-msgs=3.3.1-1noble.20261105.053501 \
  ros-jazzy-rmf-fleet-msgs=3.3.1-1noble.20261105.053508 \
  ros-jazzy-rmf-ingestor-msgs=3.3.1-1noble.20261105.060902 \
  ros-jazzy-rmf-lift-msgs=3.3.1-1noble.20261105.053520 \
  ros-jazzy-rmf-task=2.5.1-1noble.20260604.104302 \
  ros-jazzy-rmf-task-msgs=3.3.1-1noble.20261105.060907 \
  ros-jazzy-rmf-site-map-msgs=3.3.1-1noble.20261105.053526 \
  ros-jazzy-rmf-traffic-msgs=3.3.1-1noble.20261105.060722 \
  ros-jazzy-rmf-traffic-ros2=2.7.2-1noble.20261105.090209 \
  libwebsocketpp-dev=0.8.2-4 \
  ros-jazzy-rmf-websocket=2.7.2-1noble.20261105.102820 \
  ros-jazzy-rmf-task-ros2=2.7.2-1noble.20261105.103413 \
  ros-jazzy-rmf-task-sequence=2.5.1-1noble.20260604.105336 \
  ros-jazzy-rmf-fleet-adapter=2.7.2-1noble.20261105.104417 \
  ros-jazzy-rmf-fleet-adapter-python=2.7.2-1noble.20261105.113456
do
  pkg=${spec%%=*}
  ver=${spec#*=}
  got=$(dpkg-query -W -f '${Version}' "$pkg")
  test "$got" = "$ver"
done
sha_after=$(sha256sum "$rmw_lib" | awk '{print $1}')
test "$sha_before" = "$sha_after"
grep -a -F -q "$marker" "$rmw_lib"
dpkg-query -W -f '${Package} ${Version}\n' | sort > /tmp/dpkg-after.txt
if comm -23 /tmp/dpkg-before.txt /tmp/dpkg-after.txt | grep -q .; then
  echo "previously installed package changed or was removed" >&2
  comm -23 /tmp/dpkg-before.txt /tmp/dpkg-after.txt >&2
  exit 1
fi
rm -f /tmp/dpkg-before.txt /tmp/dpkg-after.txt
rm -rf /var/lib/apt/lists/*
EOF

RUN mkdir -m 777 /ws

WORKDIR /ws
