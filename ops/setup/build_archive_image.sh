#!/usr/bin/env bash
# Build archive dependencies as a separate image; does not start the robot.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
base_image="${ARCHIVE_BASE_IMAGE:-franka-upper-body-teleop:latest}"
archive_image="${ARCHIVE_IMAGE:-franka-upper-body-teleop:archive-staging}"
docker image inspect "$base_image" >/dev/null
docker build --build-arg "ARCHIVE_BASE_IMAGE=$base_image" \
  --file "$repo_root/docker/Dockerfile.archive-arm64" \
  --tag "$archive_image" "$repo_root/docker"
printf 'Archive staging image: %s\n' "$archive_image"
