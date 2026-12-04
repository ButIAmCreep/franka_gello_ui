#!/usr/bin/env bash
# Start the three-camera, dual-arm and Franka Hand collection stack.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local-dual-$(date +%H%M%S)-$(id -u)-$$}"
export LOCAL_DUAL_SESSION_ID
DATA_ROOT=""

usage() {
  echo "Usage: $0 --data-root ABSOLUTE_PATH" >&2
  echo "Starts cameras and the validated collector; it does not start robot controllers." >&2
}

while (($#)); do
  case "$1" in
    --data-root)
      (($# >= 2)) || { usage; exit 2; }
      DATA_ROOT="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE="${LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE:-$REPO_ROOT/config/local_dual/archive_video.yaml}"
if [[ ! -f "$LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE" ]]; then
  echo "[FAIL] 拒绝开始本地双臂数据采集：未配置规范要求的三路 H.264 归档。" >&2
  echo "先依据相机/驱动的可核实颜色信息，复制 config/local_dual/archive_video.yaml.example 为 config/local_dual/archive_video.yaml 并填写色彩参数。" >&2
  echo "REPLACE 字段不能猜测或直接填写默认值。" >&2
  exit 2
fi
export LOCAL_DUAL_ARCHIVE_VIDEO_PROFILE
# The video image extends the same teleoperation base with PyAV/Foxglove.
export TELEOP_RUNTIME_IMAGE="${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:archive-staging}"

[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual recording is restricted to branch fr3_sharpa." >&2
  exit 2
}
[[ "$DATA_ROOT" == /* ]] || {
  echo "--data-root must be an absolute path." >&2
  exit 2
}
ACTIVE_CAMERA_PREVIEWS="$(docker ps \
  --filter label=com.docker.compose.service=camera-preview \
  --format '{{.Names}}')"
if [[ -n "$ACTIVE_CAMERA_PREVIEWS" ]]; then
  echo "Refusing to start collection while a standalone camera-preview container may own the cameras:" >&2
  while IFS= read -r name; do
    [[ -n "$name" ]] || continue
    printf '  %s\n' "$name" >&2
    printf '  If the preview is no longer needed, stop it with: docker stop --timeout 10 %q\n' "$name" >&2
  done <<< "$ACTIVE_CAMERA_PREVIEWS"
  exit 2
fi
[[ -f "$REPO_ROOT/config/local_dual/devices.yaml" ]] || {
  echo "Run ops/setup/prepare_local_dual.sh first." >&2
  exit 2
}
for path in \
  "$REPO_ROOT/config/local_dual/franka-hand.yaml" \
  "$REPO_ROOT/config/local_dual/left-baseline/SHA256SUMS"; do
  [[ -f "$path" ]] || {
    echo "Required local setup file is missing: $path; run ops/setup/prepare_local_dual.sh." >&2
    exit 2
  }
done
(
  cd "$REPO_ROOT"
  sha256sum --check config/local_dual/left-baseline/SHA256SUMS
)

# The host-side preflight uses PyYAML. Prefer the current Python environment,
# then fall back to the installed Miniforge base environment used on Thor.
if ! python3 -c 'import yaml' >/dev/null 2>&1; then
  conda_profile="${MINIFORGE_ROOT:-${HOME:-/home/litchi}/miniforge3}/etc/profile.d/conda.sh"
  if [[ -r "$conda_profile" ]]; then
    # shellcheck disable=SC1090
    source "$conda_profile"
    conda activate base >/dev/null 2>&1 || true
  fi
fi
if ! python3 -c 'import yaml' >/dev/null 2>&1; then
  echo "[FAIL] 当前 Python 缺少 PyYAML，运行时配置预检无法继续。" >&2
  echo "请在主机 Python 环境安装 PyYAML，或设置 MINIFORGE_ROOT 指向已安装 PyYAML 的 Miniforge。" >&2
  exit 2
fi

PYTHONPATH="$REPO_ROOT:$REPO_ROOT/adapters/pico/src" \
  python3 "$REPO_ROOT/ops/diagnostics/local_dual/prepare_runtime_config.py"

mapfile -t CHECKS < <(python3 - "$REPO_ROOT" <<'PY'
from pathlib import Path
import sys
import yaml

root = Path(sys.argv[1])
devices = yaml.safe_load((root / "config/local_dual/devices.yaml").read_text())
runtime = yaml.safe_load((root / "config/local_dual/gello-runtime.yaml").read_text())
proposal = yaml.safe_load((root / "config/local_dual/right-proposed.yaml").read_text())
hand = yaml.safe_load((root / "config/local_dual/franka-hand.yaml").read_text())
if not isinstance(hand, dict):
    raise SystemExit("Franka Hand config must be a YAML mapping")
gello = devices.get("gello", {})
right = gello.get("right", {})
endpoints = right.get("gripper_endpoints", {})
hand_gello = hand.get("gello", {}).get("right", {})
if right.get("direction_and_zero_verified") is not True:
    raise SystemExit("Right GELLO seven-joint direction/zero have not been verified")
if endpoints.get("verified_for_motion") is not True:
    raise SystemExit("Right GELLO motor-8 open/closed endpoints have not been verified")
if runtime.get("right", {}).get("motion_verified") is not True:
    raise SystemExit("Generated right GELLO mapping is not authorized")
if proposal.get("motion_authorized") is not True or proposal.get("right_direction_verified") is not True or proposal.get("right_home_verified") is not True:
    raise SystemExit("Right GELLO mapping, direction/zero and Home are not all verified in right-proposed.yaml")
if proposal.get("right_hand_input_verified") is not True:
    raise SystemExit("Right GELLO motor-8 input has not been repeatedly verified")
for field in ("direction_and_zero_verified", "gripper_endpoints"):
    if hand_gello.get(field) != right.get(field):
        raise SystemExit(f"Franka Hand config gello.right.{field} differs from devices.yaml")
right_hand = hand.get("right_gripper", {})
if right_hand.get("control_verified") is not True or right_hand.get("telemetry_verified") is not True:
    raise SystemExit("Franka Hand control and measured-state validation are not complete")
from teleop_runtime.local_dual.bridge_config import parse_bridge_config
parse_bridge_config(hand)
print("verified")
PY
)
[[ "${CHECKS[*]}" == verified ]] || exit 2

CAMERA_CONFIG="$REPO_ROOT/data_collection/config/cameras.yaml"
mapfile -t CAMERA_MODELS < <(python3 - "$CAMERA_CONFIG" <<'PY'
from pathlib import Path
import sys
import yaml
config = yaml.safe_load(Path(sys.argv[1]).read_text()) or {}
for name in ("cam0", "cam1", "cam2"):
    entry = (config.get("camera_bringup") or {}).get(name) or {}
    print(str(entry.get("model", "gemini435_le")).strip())
PY
)
[[ ${#CAMERA_MODELS[@]} -eq 3 ]] || exit 2
for model in "${CAMERA_MODELS[@]}"; do
  case "$model" in
    gemini435_le)
      [[ -f "$REPO_ROOT/ros_ws/src/orbbec_camera/launch/gemini435_le.launch.py" ]] || {
        echo "The checked-in Orbbec driver source is missing gemini435_le.launch.py." >&2
        exit 2
      }
      ;;
    gemini305)
      [[ -f "$REPO_ROOT/ros_ws/src/orbbec_camera/launch/gemini305.launch.py" ]] || {
        echo "A camera is configured as Gemini 305, but this repository's Orbbec ROS source has no gemini305.launch.py." >&2
        echo "Update the Orbbec ROS driver to a release supporting Gemini 305, review its SDK license, rebuild, then retry." >&2
        exit 2
      }
      ;;
    *) echo "Unsupported Orbbec camera model: $model" >&2; exit 2 ;;
  esac
done

ARCHIVE_IMAGE="$TELEOP_RUNTIME_IMAGE" "$REPO_ROOT/ops/setup/build_archive_image.sh"
ARCHIVE_IMAGE="$TELEOP_RUNTIME_IMAGE" "$REPO_ROOT/ops/setup/build_archive_rvl.sh"
ARCHIVE_IMAGE="$TELEOP_RUNTIME_IMAGE" "$REPO_ROOT/ops/setup/build_mcap_retime.sh"
exec "$REPO_ROOT/ops/run/start_recording.sh" \
  --data-root "$DATA_ROOT" \
  --camera-config "$CAMERA_CONFIG" \
  --record-config "$REPO_ROOT/data_collection/config/record_local_dual_franka_hand.yaml" \
  --workcell-config "$REPO_ROOT/config/local_dual/workcell-dual.yaml"
