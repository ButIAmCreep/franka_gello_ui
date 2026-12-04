#!/usr/bin/env bash
# Build the locally patched Franka Hand ROS 2 package.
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
    # This build directory may have been created from the image-provided upstream
    # franka_gripper source. CMake caches the original source path and will
    # silently keep building it when colcon is pointed at our local patch.
    # Remove only this package generated build tree so CMake configures the
    # local source path below from scratch.
    rm -rf /work/build/franka-hand/franka_gripper
    colcon --log-base /work/log/franka-hand-build build \
      --base-paths /work/vendor/franka_gripper_local \
      --build-base /work/build/franka-hand --install-base /work/install/franka-hand \
      --cmake-args -DBUILD_TESTING=OFF
  '
