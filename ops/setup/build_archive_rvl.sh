#!/usr/bin/env bash
# Build the fixed ROS RVL codec against the archive image's ABI.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${ARCHIVE_IMAGE:-franka-upper-body-teleop:archive-staging}"
docker image inspect "$image" >/dev/null
vendor_dir="$repo_root/vendor/ros_rvl"
output="$vendor_dir/build/libarchive_rvl.so"
stamp="$output.build-stamp"
image_id="$(docker image inspect --format '{{.Id}}' "$image")"
source_hash="$(cd "$vendor_dir" && \
  find include src -type f -print0 | LC_ALL=C sort -z | \
  xargs -0 sha256sum | sha256sum | awk '{print $1}')"
build_key="$image_id:$source_hash"

if [[ -s "$output" && -f "$stamp" && "$(<"$stamp")" == "$build_key" ]]; then
  printf 'RVL codec is current for %s.\n' "$image"
  exit 0
fi

docker run --rm --network none --user "$(id -u):$(id -g)" --entrypoint bash \
  --mount "type=bind,src=$repo_root,dst=/work" "$image" -lc '
    set -euo pipefail
    mkdir -p /work/vendor/ros_rvl/build
    temporary=/work/vendor/ros_rvl/build/libarchive_rvl.so.tmp
    rm -f "$temporary"
    trap '\''rm -f "$temporary"'\'' EXIT
    g++ -std=c++17 -O2 -fPIC -shared \
      -I/work/vendor/ros_rvl/include \
      /work/vendor/ros_rvl/src/rvl_codec.cpp \
      /work/vendor/ros_rvl/src/archive_rvl.cpp \
      -o "$temporary"
    mv -f "$temporary" /work/vendor/ros_rvl/build/libarchive_rvl.so
  '
test -s "$output"
stamp_tmp="$stamp.tmp.$$"
trap 'rm -f "$stamp_tmp"' EXIT
printf '%s\n' "$build_key" > "$stamp_tmp"
mv -f "$stamp_tmp" "$stamp"
printf '%s\n' 'Built vendor/ros_rvl/build/libarchive_rvl.so'
