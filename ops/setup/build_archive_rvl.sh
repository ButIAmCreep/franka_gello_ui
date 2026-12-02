#!/usr/bin/env bash
# Build the fixed ROS RVL codec against the archive image's ABI.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${ARCHIVE_IMAGE:-franka-upper-body-teleop:archive-staging}"
docker image inspect "$image" >/dev/null
docker run --rm --network none --user "$(id -u):$(id -g)" --entrypoint bash \
  --mount "type=bind,src=$repo_root,dst=/work" "$image" -lc '
    set -euo pipefail
    mkdir -p /work/vendor/ros_rvl/build
    g++ -std=c++17 -O2 -fPIC -shared \
      -I/work/vendor/ros_rvl/include \
      /work/vendor/ros_rvl/src/rvl_codec.cpp \
      /work/vendor/ros_rvl/src/archive_rvl.cpp \
      -o /work/vendor/ros_rvl/build/libarchive_rvl.so
  '
printf '%s\n' 'Built vendor/ros_rvl/build/libarchive_rvl.so'
