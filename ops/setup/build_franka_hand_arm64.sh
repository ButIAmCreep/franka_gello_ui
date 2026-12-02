#!/usr/bin/env bash
# Build the Franka Hand ROS 2 package using the previously installed vendor source.
# This build never starts a robot or gripper node.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${FRANKA_HAND_BUILD_IMAGE:-teleop-left:arm64}"
docker image inspect "$image" >/dev/null
exec docker run --rm --user "$(id -u):$(id -g)" --entrypoint bash \
  --mount "type=bind,src=$repo_root,dst=/work" "$image" -lc '
    set -e
    source /opt/ros/humble/setup.bash
    source /opt/vendor_ws/install/setup.bash
    cd /work
    colcon --log-base /work/log/franka-hand-build build \
      --base-paths /opt/vendor_ws/src/franka_ros2/franka_gripper \
      --build-base /work/build/franka-hand --install-base /work/install/franka-hand \
      --cmake-args -DBUILD_TESTING=OFF
  '
