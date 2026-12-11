#!/usr/bin/env bash
# Start the validated collector first, then the dual-FR3 GELLO operator UI.
set -euo pipefail
startup_started=$SECONDS

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local-dual-$(id -u)-$$}"
export LOCAL_DUAL_SESSION_ID
SUPERVISED=false
DATA_ROOT=""

usage() {
  echo "Usage: $0 --supervised [--data-root ABSOLUTE_PATH]" >&2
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
if ! python3 -c 'from evdev import InputDevice, ecodes' >/dev/null 2>&1; then
  echo "[FAIL] 当前 Python 环境缺少脚踏板依赖 evdev；未启动相机或机械臂。" >&2
  echo "请在 gello-upper-body-teleop 环境执行：python3 -m pip install evdev" >&2
  exit 2
fi
if [[ -z "$DATA_ROOT" ]]; then
  SAVED_DATA_ROOT="${XDG_CONFIG_HOME:-$HOME/.config}/gello-dual-teleop/data-root"
  DATA_ROOT="/home/litchi/franka_teleop_data"
  [[ ! -s "$SAVED_DATA_ROOT" ]] || DATA_ROOT="$(<"$SAVED_DATA_ROOT")"
  mkdir -p -- "$DATA_ROOT"
  [[ -d "$DATA_ROOT" && -w "$DATA_ROOT" ]] || {
    echo "默认采集目录不可写：$DATA_ROOT" >&2
    exit 2
  }
  mkdir -p -- "$(dirname -- "$SAVED_DATA_ROOT")"
  printf '%s\n' "$DATA_ROOT" > "$SAVED_DATA_ROOT"
fi
[[ "$DATA_ROOT" == /* ]] || { echo "--data-root must be an absolute path." >&2; exit 2; }
# Serialize combined launches before either branch starts. This also prevents
# two simultaneous clicks from mistaking the other session's port for readiness.
startup_lock_root="${XDG_CACHE_HOME:-$HOME/.cache}/franka-teleop/startup"
mkdir -p -- "$startup_lock_root"
exec {startup_lock_fd}>"$startup_lock_root/collection.lock"
if ! flock -n "$startup_lock_fd"; then
  echo "另一个采集会话正在启动或运行，请先关闭该会话。" >&2
  exit 2
fi
export LOCAL_DUAL_DATA_ROOT_SETTINGS="${XDG_CONFIG_HOME:-$HOME/.config}/gello-dual-teleop/data-root"
mkdir -p -- "$(dirname -- "$LOCAL_DUAL_DATA_ROOT_SETTINGS")"
printf '%s\n' "$DATA_ROOT" > "$LOCAL_DUAL_DATA_ROOT_SETTINGS"
active_collectors="$(docker ps --filter label=com.docker.compose.service=data-collection --format '{{.Names}}')"
if [[ -n "$active_collectors" ]]; then
  echo "Refusing to start a second data-collection instance: $active_collectors" >&2
  exit 2
fi
if ss -H -ltn 'sport = :5592' | awk 'NF { found=1 } END { exit !found }'; then
  echo "Collector control port 5592 is already in use; stop the existing session first." >&2
  exit 2
fi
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
OLD_FOOT_SWITCH_DEVICE=/dev/input/by-path/platform-a80aa10000.usb-usb-0:4.2:1.0-event-kbd
NEW_FOOT_SWITCH_DEVICE=/dev/input/by-path/platform-a80aa10000.usb-usb-0:4.1.3:1.0-event-kbd
for entry in "原踏板:$OLD_FOOT_SWITCH_DEVICE" "新踏板:$NEW_FOOT_SWITCH_DEVICE"; do
  label="${entry%%:*}"
  device="${entry#*:}"
  if [[ ! -e "$device" ]]; then
    echo "[FAIL] $label 键盘事件节点不存在：$device" >&2
    echo "两块 PCsensor 型号相同，请保持原踏板 USB 路径 1-4.2、新踏板路径 1-4.1.3。" >&2
    exit 2
  fi
  if [[ ! -r "$device" ]]; then
    echo "[FAIL] $label 节点存在，但当前用户 $(id -un) 没有读取权限：$device" >&2
    printf '修复命令：sudo setfacl -m u:%s:rw %q\n' "$(id -un)" "$device" >&2
    exit 2
  fi
done

# Fail before starting cameras if a previous teleop stack still owns the
# controller services. The teleop launcher performs the same guard later, but
# waiting for the collector first would unnecessarily power up the cameras.
if ! running_services="$(cd "$REPO_ROOT/docker" && docker compose ps --services --status running)"; then
  echo "[FAIL] 无法检查 Docker Compose 服务状态；未启动相机或采集器。" >&2
  exit 2
fi
conflicting_services="$(grep -E '^(franka-control|fake-franka-control|teleop-control|moveit-fake|moveit-real|moveit-ik|preset-ik|arm-ui|hand-control|gello-bridge|pico-bridge|vive-bridge)$' <<<"$running_services" || true)"
if [[ -n "$conflicting_services" ]]; then
  echo "Refusing to start collection while teleop services are already running:" >&2
  echo "$conflicting_services" >&2
  echo "If this is an old, unused session, stop only after confirming the arms are safe:" >&2
  printf '  (cd %q && docker compose stop --timeout 15 %s)\n' \
    "$REPO_ROOT/docker" "$(tr '\n' ' ' <<<"$conflicting_services" | sed 's/[[:space:]]*$//')" >&2
  exit 2
fi

[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual collection is restricted to branch fr3_sharpa." >&2
  exit 2
}
bash "$REPO_ROOT/ops/diagnostics/local_dual/check_udp_receive_buffers.sh"

recording_pid=""
teleop_pid=""
pedal_pid=""
startup_dir="$(mktemp -d "${TMPDIR:-/tmp}/franka-startup.XXXXXXXX")"
export LOCAL_DUAL_STARTUP_DIR="$startup_dir"
process_alive() {
  [[ -n "$1" ]] && ps -o stat= -p "$1" 2>/dev/null | awk '$1 !~ /^Z/ { alive=1 } END { exit !alive }'
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM HUP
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
  # The teleop launcher normally stops these itself. If it exits while its
  # child processes are shutting down, ensure this session's services do not
  # survive and block the next launch. Startup preflight requires them stopped.
  if [[ -n "$teleop_pid" ]]; then
    (cd "$REPO_ROOT/docker" && docker compose stop --timeout 15 \
      franka-control teleop-control moveit-ik gello-bridge) || true
  fi
  rm -rf -- "$startup_dir"
  exit "$status"
}
trap cleanup EXIT INT TERM HUP

setsid "$REPO_ROOT/ops/run/start_local_dual_recording.sh" \
  --data-root "$DATA_ROOT" &
recording_pid=$!
echo "[启动计时] 已启动采集准备：$((SECONDS - startup_started)) 秒"

# Run the read-only teleop checks while cameras initialize. The teleop launcher
# waits for this collector before it starts any controller or hand driver.
setsid env LOCAL_DUAL_COLLECTOR_PID="$recording_pid" \
  "$REPO_ROOT/ops/run/start_local_dual_teleop.sh" --supervised &
teleop_pid=$!
echo "[启动计时] 遥操作预检与相机准备并行：$((SECONDS - startup_started)) 秒"

collector_ready=false
for _ in $(seq 1 60); do
  if ! process_alive "$recording_pid"; then
    echo "Local dual collector exited before opening its UI control port." >&2
    exit 1
  fi
  if ! process_alive "$teleop_pid"; then
    echo "Local dual teleop exited during preflight; stopping collection startup." >&2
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
echo "[启动计时] 采集器控制端口就绪：$((SECONDS - startup_started)) 秒"

setsid env PYTHONPATH="$REPO_ROOT${PYTHONPATH:+:$PYTHONPATH}" python3 -m teleop_runtime.local_dual.foot_pedals &
pedal_pid=$!
echo "采集器和遥操作正在启动：左踏板开始录制，中踏板返回 Ready，右踏板结束录制；Ctrl-C 退出。"
echo "[启动计时] 已启动遥操作进程：$((SECONDS - startup_started)) 秒；请等待界面 READY。"

set +e
wait -n "$teleop_pid" "$recording_pid" "$pedal_pid"
status=$?
set -e
exit "$status"
