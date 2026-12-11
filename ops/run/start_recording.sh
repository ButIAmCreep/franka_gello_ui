#!/usr/bin/env bash
# Start only read-only hand telemetry, three cameras, and the ROS bag recorder.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
DATA_ROOT=""
CAMERA_CONFIG="$REPO_ROOT/data_collection/config/cameras.yaml"
RECORD_CONFIG="$REPO_ROOT/data_collection/config/record_gello.yaml"
WORKCELL_CONFIG="$REPO_ROOT/config/workcell/current.yaml"

usage() {
  echo "Usage: $0 --data-root ABSOLUTE_PATH [--camera-config YAML] [--record-config YAML] [--workcell-config YAML]" >&2
}

while (($#)); do
  case "$1" in
    --data-root)
      (($# >= 2)) || { usage; exit 2; }
      DATA_ROOT=$2
      shift 2
      ;;
    --camera-config)
      (($# >= 2)) || { usage; exit 2; }
      CAMERA_CONFIG=$2
      shift 2
      ;;
    --record-config)
      (($# >= 2)) || { usage; exit 2; }
      RECORD_CONFIG=$2
      shift 2
      ;;
    --workcell-config)
      (($# >= 2)) || { usage; exit 2; }
      WORKCELL_CONFIG=$2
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

[[ -n "$DATA_ROOT" ]] || { usage; exit 2; }
[[ "$DATA_ROOT" == /* ]] || {
  echo "--data-root must be an absolute path" >&2
  exit 2
}
[[ -f "$CAMERA_CONFIG" ]] || {
  echo "Camera deployment config not found: $CAMERA_CONFIG" >&2
  exit 2
}
[[ -f "$RECORD_CONFIG" ]] || {
  echo "Recording config not found: $RECORD_CONFIG" >&2
  exit 2
}
[[ -f "$WORKCELL_CONFIG" ]] || {
  echo "Workcell config not found: $WORKCELL_CONFIG" >&2
  exit 2
}

# Persist acceptance in the already-gitignored docker/.env so each recording
# session does not need a shell export. The image and git tree still default
# to not accepted.
if [[ "${ORBBEC_SDK_LICENSE_ACCEPTED:-}" != "YES" && -f "$REPO_ROOT/docker/.env" ]]; then
  ORBBEC_SDK_LICENSE_ACCEPTED="$(
    awk -F= '$1 == "ORBBEC_SDK_LICENSE_ACCEPTED" {
      sub(/^[^=]*=/, ""); gsub(/\r/, ""); print; exit
    }' "$REPO_ROOT/docker/.env"
  )"
fi
if [[ "${ORBBEC_SDK_LICENSE_ACCEPTED:-}" != "YES" ]]; then
  echo "Orbbec runtime is license-gated." >&2
  echo "Review ros_ws/src/orbbec_camera/SDK/End User License Agreement.txt." >&2
  echo "If you accept, set ORBBEC_SDK_LICENSE_ACCEPTED=YES in docker/.env." >&2
  exit 2
fi

DATA_ROOT="$(realpath -m -- "$DATA_ROOT")"
CAMERA_CONFIG="$(realpath -- "$CAMERA_CONFIG")"
RECORD_CONFIG="$(realpath -- "$RECORD_CONFIG")"
WORKCELL_CONFIG="$(realpath -- "$WORKCELL_CONFIG")"
case "$DATA_ROOT/" in
  "$REPO_ROOT/"*)
    echo "Data output must be outside the Git repository: $DATA_ROOT" >&2
    exit 2
    ;;
esac

mapfile -t CAMERA_VALUES < <(python3 - "$CAMERA_CONFIG" <<'PY'
import sys
from pathlib import Path
import yaml

config = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8")) or {}
cameras = config.get("camera_bringup") or {}
for name in ("cam0", "cam1", "cam2"):
    entry = cameras.get(name) or {}
    serial = str(entry.get("serial_number", "")).strip()
    semantic = str(entry.get("semantic", "")).strip()
    if not serial or serial.startswith("REPLACE_"):
        raise SystemExit(f"{name} serial_number is not deployed")
    if not semantic or semantic.startswith("REPLACE_"):
        raise SystemExit(f"{name} semantic is not deployed")
    model = str(entry.get("model", "gemini435_le")).strip()
    if model not in {"gemini435_le", "gemini305"}:
        raise SystemExit(f"{name} model is not supported: {model!r}")
    print(serial)
    print(semantic)
    print(model)
PY
)
[[ ${#CAMERA_VALUES[@]} -eq 9 ]] || exit 2
[[ $(printf '%s\n' "${CAMERA_VALUES[0]}" "${CAMERA_VALUES[3]}" "${CAMERA_VALUES[6]}" | sort -u | wc -l) -eq 3 ]] || {
  echo "Camera serial numbers must be unique" >&2
  exit 2
}

running="$(cd "$REPO_ROOT/docker" && docker compose ps --services --status running 2>/dev/null || true)"
if grep -qx hand-control <<<"$running"; then
  echo "Refusing to start Harvest recording while the O30i/G20 hand-control service is running." >&2
  echo "Stop the default teleop stack first; collection is Wuji-only and read-only." >&2
  exit 2
fi
if grep -qx orbbec <<<"$running"; then
  echo "Refusing to start three-camera recording while compose service 'orbbec' is running." >&2
  echo "The existing single-camera Orbbec service and Harvest cam0/1/2 must not share a device." >&2
  exit 2
fi
if pgrep -a OrbbecViewer >/dev/null 2>&1; then
  echo "Refusing to start three-camera recording while OrbbecViewer is running." >&2
  exit 2
fi
ACTIVE_CAMERA_PREVIEWS="$(docker ps \
  --filter label=com.docker.compose.service=camera-preview \
  --format '{{.Names}}')"
if [[ -n "$ACTIVE_CAMERA_PREVIEWS" ]]; then
  echo "Refusing to start three-camera recording while a camera-preview container is running:" >&2
  while IFS= read -r name; do
    [[ -n "$name" ]] || continue
    printf '  %s\n' "$name" >&2
    printf '  If the preview is no longer needed, stop it with: docker stop --timeout 10 %q\n' "$name" >&2
  done <<< "$ACTIVE_CAMERA_PREVIEWS"
  exit 2
fi

CONTROL_CONFIG_ID="$(python3 - "$RECORD_CONFIG" <<'PY'
import sys
from pathlib import Path
import yaml
config = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8")) or {}
params = (config.get("teleop_data_collector") or {}).get("ros__parameters") or {}
print(str(params.get("control_config_id", "")))
PY
)"
if [[ -z "$CONTROL_CONFIG_ID" ]]; then
  echo "Recording config must define teleop_data_collector.ros__parameters.control_config_id" >&2
  exit 2
fi
if [[ "$CONTROL_CONFIG_ID" == "local-dual-franka-hand-v1" ]]; then
  bash "$REPO_ROOT/ops/diagnostics/local_dual/check_udp_receive_buffers.sh"
  OUTPUT_KIND=local_dual
  START_HAND_TELEMETRY=false
  LOCAL_DUAL_SESSION_DATE="${LOCAL_DUAL_SESSION_DATE:-$(date +%Y%m%d)}"
  LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local-dual-$(date +%H%M%S)-$(id -u)-$$}"
  [[ "$LOCAL_DUAL_SESSION_DATE" =~ ^[0-9]{8}$ ]] || {
    echo "LOCAL_DUAL_SESSION_DATE must use YYYYMMDD" >&2
    exit 2
  }
  [[ "$LOCAL_DUAL_SESSION_ID" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || {
    echo "LOCAL_DUAL_SESSION_ID must be a single safe path component" >&2
    exit 2
  }
  # Keep episode numbering across launches. SESSION_ID remains unique for
  # process ownership and cleanup; it does not select the storage directory.
  COLLECTION_OUTPUT_RELATIVE="$OUTPUT_KIND/continuous"
else
  OUTPUT_KIND=gello
  START_HAND_TELEMETRY=true
  COLLECTION_OUTPUT_RELATIVE="bags/$OUTPUT_KIND"
fi
mkdir -p -- "$DATA_ROOT/$COLLECTION_OUTPUT_RELATIVE" "$DATA_ROOT/datasets"
WORKCELL_HASH="$(sha256sum "$WORKCELL_CONFIG" | awk '{print $1}')"

[[ -f "$REPO_ROOT/docker/.env" ]] || {
  echo "docker/.env is missing; run setup first" >&2
  exit 2
}
docker image inspect "${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:latest}" >/dev/null

RUN_LABEL_ARGS=()
if [[ -n "${LOCAL_DUAL_SESSION_ID:-}" ]]; then
  RUN_LABEL_ARGS+=(--label "local_dual_session=$LOCAL_DUAL_SESSION_ID")
  cleanup_local_dual_collector() {
    local status=$?
    trap - EXIT INT TERM
    local run_containers=()
    mapfile -t run_containers < <(docker ps -q \
      --filter "label=local_dual_session=$LOCAL_DUAL_SESSION_ID" \
      --filter label=com.docker.compose.service=data-collection)
    if ((${#run_containers[@]})); then
      docker stop --timeout 10 "${run_containers[@]}" >/dev/null 2>&1 || true
    fi
    exit "$status"
  }
  trap cleanup_local_dual_collector EXIT INT TERM
fi

ACTIVE_COLLECTORS="$(
  docker ps \
    --filter label=com.docker.compose.service=data-collection \
    --format '{{.Names}}'
)"
if [[ -n "$ACTIVE_COLLECTORS" ]]; then
  echo "Refusing to start a second data-collection instance." >&2
  echo "Already running: $ACTIVE_COLLECTORS" >&2
  exit 2
fi
if [[ "$START_HAND_TELEMETRY" == "true" ]] && \
   ss -H -lun 'sport = :5602' | awk 'NF { found=1 } END { exit !found }'; then
  echo "Refusing to start: UDP 127.0.0.1:5602 is already in use." >&2
  echo "Stop the existing hand telemetry receiver or recording session first." >&2
  exit 2
fi
if ss -H -ltn 'sport = :5592' | awk 'NF { found=1 } END { exit !found }'; then
  echo "Refusing to start: collector UI control TCP port 127.0.0.1:5592 is already in use." >&2
  echo "Stop the existing recording session first." >&2
  exit 2
fi

case "$RECORD_CONFIG" in
  "$REPO_ROOT"/*) RECORD_CONFIG_IN_CONTAINER="/workspace/franka_upper_body_teleop/${RECORD_CONFIG#"$REPO_ROOT"/}" ;;
  *)
    echo "--record-config must be inside this repository so the collector container can read it." >&2
    exit 2
    ;;
esac

ARCHIVE_VIDEO_PROFILE_IN_CONTAINER=""
if [[ -n "${LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE:-}" ]]; then
  ARCHIVE_VIDEO_PROFILE="$(realpath -- "$LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE")"
  case "$ARCHIVE_VIDEO_PROFILE" in
    "$REPO_ROOT"/*) ARCHIVE_VIDEO_PROFILE_IN_CONTAINER="/workspace/franka_upper_body_teleop/${ARCHIVE_VIDEO_PROFILE#"$REPO_ROOT"/}" ;;
    *) echo "Archive video profile must be inside the repository." >&2; exit 2 ;;
  esac
  # Check before launching cameras or robot-facing processes. The base runtime
  # image may not include these optional archive-only dependencies.
  archive_image="${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:latest}"
  archive_image_id="$(docker image inspect --format '{{.Id}}' "$archive_image")"
  cache_root="${XDG_CACHE_HOME:-$HOME/.cache}/franka-teleop/startup"
  repo_key="$(printf '%s' "$REPO_ROOT" | sha256sum | cut -c1-16)"
  if ! python3 "$REPO_ROOT/ops/diagnostics/local_dual/startup_cache.py" \
      --stamp "$cache_root/archive-profile-$repo_key.stamp" \
      --key "$archive_image_id" \
      --file "$REPO_ROOT/ops/run/start_recording.sh" \
      --file "$ARCHIVE_VIDEO_PROFILE" --file "$CAMERA_CONFIG" \
      --tree "$REPO_ROOT/ros_ws/src/teleop_data_collector/teleop_data_collector" \
      --tree "$REPO_ROOT/ros_ws/src/teleop_camera_bringup/config" \
      -- docker run --rm --network none --entrypoint bash \
      --mount "type=bind,src=$REPO_ROOT,dst=/workspace/franka_upper_body_teleop,readonly" \
      --mount "type=bind,src=$CAMERA_CONFIG,dst=/tmp/camera_deployment.yaml,readonly" \
      "${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:latest}" -lc \
      'source /opt/ros/humble/setup.bash; export PYTHONPATH=/workspace/franka_upper_body_teleop/ros_ws/src/teleop_data_collector${PYTHONPATH:+:$PYTHONPATH}; python3 -m teleop_data_collector.archive_video_node --check-profile --profile "$1" --camera-deployment /tmp/camera_deployment.yaml --camera-config-dir /workspace/franka_upper_body_teleop/ros_ws/src/teleop_camera_bringup/config' \
      bash "$ARCHIVE_VIDEO_PROFILE_IN_CONTAINER"; then
    echo "Archive video profile or image failed validation; check the error above and ops/setup/build_archive_image.sh." >&2
    exit 2
  fi
fi

(
  cd "$REPO_ROOT/docker"
  docker compose config --quiet
  docker compose run --rm --no-TTY --interactive=false "${RUN_LABEL_ARGS[@]}" \
    -e ORBBEC_SDK_LICENSE_ACCEPTED=YES \
    -e COLLECTION_OUTPUT_DIR="/collection_data/$COLLECTION_OUTPUT_RELATIVE" \
    -e COLLECTION_CAMERA_CONFIG=/collection_camera_config.yaml \
    -e COLLECTION_RECORD_CONFIG="$RECORD_CONFIG_IN_CONTAINER" \
    -e COLLECTION_ARCHIVE_VIDEO_PROFILE="$ARCHIVE_VIDEO_PROFILE_IN_CONTAINER" \
    -e COLLECTION_START_HAND_TELEMETRY="$START_HAND_TELEMETRY" \
    -e LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local_dual}" \
    -e LOCAL_DUAL_DATA_ROOT=/collection_data \
    -e LOCAL_DUAL_HOST_DATA_ROOT="$(realpath -- "$DATA_ROOT")" \
    -e COLLECTION_CAMERA_CONFIG_DIR=/workspace/franka_upper_body_teleop/ros_ws/src/teleop_camera_bringup/config \
    -e COLLECTION_WORKCELL_HASH="$WORKCELL_HASH" \
    -e COLLECTION_CAM0_SERIAL="${CAMERA_VALUES[0]}" \
    -e COLLECTION_CAM0_SEMANTIC="${CAMERA_VALUES[1]}" \
    -e COLLECTION_CAM1_SERIAL="${CAMERA_VALUES[3]}" \
    -e COLLECTION_CAM1_SEMANTIC="${CAMERA_VALUES[4]}" \
    -e COLLECTION_CAM2_SERIAL="${CAMERA_VALUES[6]}" \
    -e COLLECTION_CAM2_SEMANTIC="${CAMERA_VALUES[7]}" \
    -v /dev:/dev \
    -v "$DATA_ROOT:/collection_data" \
    -v "/home:/host/home:rw" \
    -v "/mnt:/host/mnt:rw" \
    -v "/media:/host/media:rw" \
    -v "/tmp:/host/tmp:rw" \
    -v "/data:/host/data:rw" \
    -v "$CAMERA_CONFIG:/collection_camera_config.yaml:ro" \
    data-collection
)
