#!/usr/bin/env bash
# Build the offline MCAP timestamp prototype; does not access robot hardware.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${ARCHIVE_IMAGE:-franka-upper-body-teleop:archive-staging}"
build_dir="$repo_root/ops/diagnostics/local_dual/build"
binary="$build_dir/mcap_retime"
image_stamp="$binary.image-id"
source="$repo_root/ops/diagnostics/local_dual/mcap_retime.cpp"
image_id="$(docker image inspect --format '{{.Id}}' "$image")"
if [[ -x "$binary" && -f "$image_stamp" && "$source" -ot "$binary" && \
      "$(<"$image_stamp")" == "$image_id" ]]; then
  echo "MCAP timestamp rewriter is current for $image."
  exit 0
fi
docker run --rm --network none --user "$(id -u):$(id -g)" --entrypoint bash \
  --mount "type=bind,src=$repo_root,dst=/work" "$image" -lc '
    set -euo pipefail
    mkdir -p /work/ops/diagnostics/local_dual/build
    temporary=/work/ops/diagnostics/local_dual/build/mcap_retime.tmp
    rm -f "$temporary"
    g++ -std=c++17 -O2 -I/opt/ros/humble/include/mcap_vendor \
      /work/ops/diagnostics/local_dual/mcap_retime.cpp \
      -L/opt/ros/humble/lib -Wl,-rpath,/opt/ros/humble/lib -lmcap \
      -o "$temporary"
    mv -f "$temporary" /work/ops/diagnostics/local_dual/build/mcap_retime
  '
test -x "$binary"
printf '%s\n' "$image_id" > "$image_stamp.tmp"
mv -f "$image_stamp.tmp" "$image_stamp"
printf '%s\n' 'Built MCAP timestamp rewriter for the runtime image.'
