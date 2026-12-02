#!/usr/bin/env bash
# Start the validated collector first, then the dual-FR3 GELLO operator UI.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local-dual-$(id -u)-$$}"
export LOCAL_DUAL_SESSION_ID
SUPERVISED=false
DATA_ROOT=""

usage() {
  echo "Usage: $0 --supervised --data-root ABSOLUTE_PATH" >&2
  echo "Starts the cameras/collector and the dual-arm teleop UI. Ctrl-C stops both." >&2
}

while (($#)); do
  case "$1" in
    --supervised) SUPERVISED=true; shift ;;
    --data-root)
      (($# >= 2)) || { usage; exit 2; }
      DATA_ROOT="$2"
      shift 2
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

[[ "$SUPERVISED" == true ]] || {
  echo "Refusing to start real controllers without --supervised." >&2
  exit 2
}
[[ "$DATA_ROOT" == /* ]] || {
  echo "--data-root must be an absolute path." >&2
  exit 2
}
ACTIVE_CAMERA_PREVIEWS="$(docker ps \
  --filter label=com.docker.compose.service=camera-preview \
  --format '{{.Names}}')"
ACTIVE_LOCAL_DUAL_HAND_CONTAINERS="$(docker ps \
  --filter label=com.docker.compose.service=tools \
  --filter label=local_dual_session \
  --format '{{.Names}}')"
if [[ -n "$ACTIVE_CAMERA_PREVIEWS" || -n "$ACTIVE_LOCAL_DUAL_HAND_CONTAINERS" ]]; then
  if [[ -n "$ACTIVE_CAMERA_PREVIEWS" ]]; then
    echo "Refusing to start: a camera-preview container may still own the cameras." >&2
    while IFS= read -r name; do
      [[ -n "$name" ]] || continue
      printf '  %s\n' "$name" >&2
      printf '  If the preview is no longer needed, stop it with: docker stop --timeout 10 %q\n' "$name" >&2
    done <<< "$ACTIVE_CAMERA_PREVIEWS"
  fi
  if [[ -n "$ACTIVE_LOCAL_DUAL_HAND_CONTAINERS" ]]; then
    echo "Refusing to start: an earlier dual-session Franka Hand bridge is still running." >&2
    while IFS= read -r name; do
      [[ -n "$name" ]] || continue
      printf '  %s\n' "$name" >&2
      printf '  If that session is no longer controlling the hand, stop it with: docker stop --timeout 10 %q\n' "$name" >&2
    done <<< "$ACTIVE_LOCAL_DUAL_HAND_CONTAINERS"
  fi
  exit 2
fi
FOOT_SWITCH_DEVICE=/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd
if [[ ! -e "$FOOT_SWITCH_DEVICE" ]]; then
  echo "[FAIL] 脚踏开关键盘事件节点不存在：$FOOT_SWITCH_DEVICE" >&2
  shopt -s nullglob
  foot_switch_nodes=(/dev/input/by-id/*FootSwitch*)
  shopt -u nullglob
  if ((${#foot_switch_nodes[@]})); then
    echo "检测到脚踏开关的其他输入节点：" >&2
    printf '  %s\n' "${foot_switch_nodes[@]}" >&2
  else
    echo "未检测到 FootSwitch 输入节点；请检查 USB 连接后重试。" >&2
  fi
  exit 2
fi
if [[ ! -r "$FOOT_SWITCH_DEVICE" ]]; then
  echo "[FAIL] 脚踏开关节点存在，但当前用户 $(id -un) 没有读取权限：$FOOT_SWITCH_DEVICE" >&2
  printf '临时修复命令：sudo setfacl -m u:%s:r %q\n' "$(id -un)" "$FOOT_SWITCH_DEVICE" >&2
  echo "此 ACL 在设备节点重建后会丢失；如需持久权限，请配置仅匹配该脚踏开关的 udev 规则。" >&2
  exit 2
fi
[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual collection is restricted to branch fr3_sharpa." >&2
  exit 2
}

recording_pid=""
teleop_pid=""
pedal_pid=""
process_alive() {
  [[ -n "$1" ]] && ps -o stat= -p "$1" 2>/dev/null | awk '$1 !~ /^Z/ { alive=1 } END { exit !alive }'
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  for pid in "$pedal_pid" "$teleop_pid" "$recording_pid"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
  done
  for pid in "$pedal_pid" "$teleop_pid" "$recording_pid"; do
    [[ -z "$pid" ]] || wait "$pid" 2>/dev/null || true
  done
  local run_containers=()
  mapfile -t run_containers < <(docker ps -q --filter "label=local_dual_session=$LOCAL_DUAL_SESSION_ID")
  if ((${#run_containers[@]})); then
    docker stop --timeout 10 "${run_containers[@]}" >/dev/null 2>&1 || true
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

setsid "$REPO_ROOT/ops/run/start_local_dual_recording.sh" \
  --data-root "$DATA_ROOT" &
recording_pid=$!

collector_ready=false
for _ in $(seq 1 60); do
  if ! process_alive "$recording_pid"; then
    echo "Local dual collector exited before opening its UI control port." >&2
    exit 1
  fi
  if ss -H -ltn 'sport = :5592' | awk 'NF { found=1 } END { exit !found }'; then
    collector_ready=true
    break
  fi
  sleep 1
done
if [[ "$collector_ready" != true ]]; then
  echo "Timed out waiting for the local dual collector on TCP 5592." >&2
  exit 1
fi

setsid "$REPO_ROOT/ops/run/start_local_dual_teleop.sh" --supervised &
teleop_pid=$!
setsid env PYTHONPATH="$REPO_ROOT${PYTHONPATH:+:$PYTHONPATH}" python3 -m teleop_runtime.local_dual.foot_pedals &
pedal_pid=$!
echo "采集器和遥操作正在启动：左踏板开始录制，中踏板返回 Ready，右踏板结束录制；Ctrl-C 退出。"

set +e
wait -n "$teleop_pid" "$recording_pid" "$pedal_pid"
status=$?
set -e
exit "$status"
