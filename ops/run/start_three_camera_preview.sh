#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
COMPOSE_DIR="$REPO_ROOT/docker"
CAMERA_CONFIG="$REPO_ROOT/data_collection/config/cameras.yaml"
IMAGE="${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:latest}"

usage() {
  echo "Usage: $0 [--camera-config YAML]" >&2
}

while (($#)); do
  case "$1" in
    --camera-config)
      (($# >= 2)) || { usage; exit 2; }
      CAMERA_CONFIG="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage
      exit 2
      ;;
  esac
done

[[ -f "$COMPOSE_DIR/.env" ]] || { echo "Missing $COMPOSE_DIR/.env; run project setup first." >&2; exit 2; }
[[ -f "$CAMERA_CONFIG" ]] || { echo "Camera config not found: $CAMERA_CONFIG" >&2; exit 2; }
command -v docker >/dev/null || { echo "Docker is not installed or not on PATH." >&2; exit 2; }
[[ -n "${DISPLAY:-}" ]] || { echo "DISPLAY is empty; run this from the desktop session." >&2; exit 2; }

XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
if [[ ! -f "$XAUTH_FILE" ]]; then
  echo "Xauthority file not found: $XAUTH_FILE" >&2
  echo "The preview window needs the current desktop's X11 authorization." >&2
  exit 2
fi

LICENSE_ACCEPTED="$(awk -F= '$1 == "ORBBEC_SDK_LICENSE_ACCEPTED" { sub(/^[^=]*=/, ""); gsub(/"/, ""); gsub(/\r/, ""); value=$0 } END { print value }' "$COMPOSE_DIR/.env")"
if [[ "$LICENSE_ACCEPTED" != "YES" ]]; then
  echo "Orbbec SDK runtime is license-gated and has not been accepted in docker/.env." >&2
  echo "Review ros_ws/src/orbbec_camera/SDK/End User License Agreement.txt first." >&2
  exit 2
fi

docker image inspect "$IMAGE" >/dev/null 2>&1 || {
  echo "Docker image not found: $IMAGE" >&2
  exit 2
}

if ! running="$(cd "$COMPOSE_DIR" && docker compose ps --services --status running)"; then
  echo "Could not inspect Docker Compose services; refusing to open cameras without checking for an active session." >&2
  exit 2
fi
if grep -qx orbbec <<<"$running"; then
  echo "Refusing to start while compose service 'orbbec' is running; it may own a camera." >&2
  echo "Stop that camera session before starting the three-camera preview." >&2
  exit 2
fi
PREVIEW_ONLY=false
if grep -qx data-collection <<<"$running"; then
  PREVIEW_ONLY=true
  echo "An existing data-collection session is running; attaching to its camera topics without opening the cameras again."
fi
if pgrep -a OrbbecViewer >/dev/null 2>&1; then
  echo "Refusing to start while OrbbecViewer is running; it may have the cameras open." >&2
  exit 2
fi

CAMERA_CONFIG="$(realpath -- "$CAMERA_CONFIG")"
case "$CAMERA_CONFIG" in
  "$REPO_ROOT"/*) CAMERA_CONFIG_IN_CONTAINER="/workspace/franka_upper_body_teleop/${CAMERA_CONFIG#"$REPO_ROOT"/}" ;;
  *) echo "--camera-config must be inside this repository so the container can read it." >&2; exit 2 ;;
esac

cd "$COMPOSE_DIR"
RUN_ARGS=(--rm --no-deps)
docker compose run "${RUN_ARGS[@]}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTH_FILE:$XAUTH_FILE:ro" \
  -e "DISPLAY=$DISPLAY" \
  -e "XAUTHORITY=$XAUTH_FILE" \
  -e "CAMERA_CONFIG_IN_CONTAINER=$CAMERA_CONFIG_IN_CONTAINER" \
  -e "PREVIEW_ONLY=$PREVIEW_ONLY" \
  -e QT_X11_NO_MITSHM=1 \
  -e ORBBEC_SDK_LICENSE_ACCEPTED=YES \
  camera-preview bash -lc '
    set -euo pipefail
    camera_pid=""
    cleanup() {
      status=$?
      trap - EXIT INT TERM
      if [[ -n "$camera_pid" ]] && kill -0 "$camera_pid" 2>/dev/null; then
        kill -INT "$camera_pid" 2>/dev/null || true
        wait "$camera_pid" 2>/dev/null || true
      fi
      exit "$status"
    }
    trap cleanup EXIT INT TERM
    if [[ "$PREVIEW_ONLY" == false ]]; then
      ros2 launch teleop_camera_bringup triple_camera.launch.py \
        deployment_config:="$CAMERA_CONFIG_IN_CONTAINER" &
      camera_pid=$!
      sleep 3
      if ! kill -0 "$camera_pid" 2>/dev/null; then
        echo "Camera launch exited during startup; check the Orbbec/ROS logs." >&2
        wait "$camera_pid" || true
        exit 1
      fi
    fi
    echo "Previewing /cam0 (head), /cam1 (left wrist), /cam2 (right wrist). Press q or Esc to stop."
    python3 /workspace/franka_upper_body_teleop/ops/run/camera_preview.py
  '
