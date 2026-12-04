#!/usr/bin/env bash
# Build archive dependencies as a separate image; does not start the robot.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
base_image="${ARCHIVE_BASE_IMAGE:-franka-upper-body-teleop:latest}"
archive_image="${ARCHIVE_IMAGE:-franka-upper-body-teleop:archive-staging}"
dockerfile="$repo_root/docker/Dockerfile.archive-arm64"
docker image inspect "$base_image" >/dev/null
base_image_id="$(docker image inspect --format '{{.Id}}' "$base_image")"
dockerfile_hash="$(sha256sum "$dockerfile" | awk '{print $1}')"
base_label='org.franka-teleop.archive-base-image-id'
dockerfile_label='org.franka-teleop.archive-dockerfile-sha256'

if docker image inspect "$archive_image" >/dev/null 2>&1; then
  existing_base_id="$(docker image inspect --format "{{ index .Config.Labels \"$base_label\" }}" "$archive_image")"
  existing_dockerfile_hash="$(docker image inspect --format "{{ index .Config.Labels \"$dockerfile_label\" }}" "$archive_image")"
  if [[ "$existing_base_id" == "$base_image_id" && \
        "$existing_dockerfile_hash" == "$dockerfile_hash" ]]; then
    printf 'Archive staging image is current: %s\n' "$archive_image"
    exit 0
  fi
fi

docker build --build-arg "ARCHIVE_BASE_IMAGE=$base_image" \
  --label "$base_label=$base_image_id" \
  --label "$dockerfile_label=$dockerfile_hash" \
  --file "$dockerfile" \
  --tag "$archive_image" "$repo_root/docker"
printf 'Archive staging image: %s\n' "$archive_image"
