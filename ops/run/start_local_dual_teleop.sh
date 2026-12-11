#!/usr/bin/env bash
# Start the local dual-FR3 GELLO teleop and verified right Franka Hand bridge.
set -euo pipefail
startup_started=$SECONDS

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
LOCAL_DUAL_SESSION_ID="${LOCAL_DUAL_SESSION_ID:-local-dual-$(id -u)-$$}"
export LOCAL_DUAL_SESSION_ID
SUPERVISED=false
while (($#)); do
  case "$1" in
    --supervised) SUPERVISED=true ;;
    -h|--help)
      echo "Usage: $0 --supervised" >&2
      echo "Requires completed right GELLO direction/zero and Franka Hand validation." >&2
      exit 0
      ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done
[[ "$SUPERVISED" == true ]] || {
  echo "Refusing to start real robot controllers without --supervised." >&2
  echo "Run this only beside the workcell with the operator ready to use STOP." >&2
  exit 2
}
bash "$REPO_ROOT/ops/diagnostics/local_dual/check_udp_receive_buffers.sh"

[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual teleop is restricted to branch fr3_sharpa." >&2
  exit 2
}
for path in \
  "$REPO_ROOT/config/local_dual/devices.yaml" \
  "$REPO_ROOT/config/local_dual/gello-runtime.yaml" \
  "$REPO_ROOT/config/local_dual/workcell-dual.yaml" \
  "$REPO_ROOT/config/local_dual/franka-hand.yaml" \
  "$REPO_ROOT/config/local_dual/hand.secret" \
  "$REPO_ROOT/install/franka-hand/setup.bash"; do
  [[ -f "$path" ]] || { echo "Required local setup file is missing: $path" >&2; exit 2; }
done
[[ -f "$REPO_ROOT/docker/.env" ]] || {
  echo "docker/.env is missing; complete the repository's local Docker setup first." >&2
  exit 2
}

(
  cd "$REPO_ROOT"
  sha256sum --check config/local_dual/left-baseline/SHA256SUMS
)
PYTHONPATH="$REPO_ROOT:$REPO_ROOT/adapters/pico/src" \
  bash "$REPO_ROOT/ops/run/prepare_local_dual_runtime.sh"

mapfile -t DEPLOYMENT < <(PYTHONPATH="$REPO_ROOT:$REPO_ROOT/adapters/pico/src" python3 - "$REPO_ROOT" <<'PY'
from pathlib import Path
import sys
import yaml
root = Path(sys.argv[1])
devices = yaml.safe_load((root / "config/local_dual/devices.yaml").read_text())
runtime = yaml.safe_load((root / "config/local_dual/gello-runtime.yaml").read_text())
workcell = yaml.safe_load((root / "config/local_dual/workcell-dual.yaml").read_text())
proposal = yaml.safe_load((root / "config/local_dual/right-proposed.yaml").read_text())
hand = yaml.safe_load((root / "config/local_dual/franka-hand.yaml").read_text())
right = devices["gello"]["right"]
endpoints = right["gripper_endpoints"]
if right.get("direction_and_zero_verified") is not True:
    raise SystemExit("Right GELLO seven-joint direction and zero are not verified")
if endpoints.get("verified_for_motion") is not True:
    raise SystemExit("Right GELLO motor 8 endpoints are not verified")
if runtime["right"].get("motion_verified") is not True:
    raise SystemExit("Generated right GELLO mapping is not authorized")
if proposal.get("motion_authorized") is not True or proposal.get("right_direction_verified") is not True or proposal.get("right_home_verified") is not True:
    raise SystemExit("Right GELLO mapping, direction/zero and Home are not all verified in right-proposed.yaml")
if proposal.get("right_hand_input_verified") is not True:
    raise SystemExit("Right GELLO motor-8 input has not been repeatedly verified")
if runtime["right"].get("expected_serial") != right.get("serial"):
    raise SystemExit("Generated GELLO mapping does not match device identity")
if workcell["LEFT"].get("robot_ip") != devices["franka"]["left"]["ip"] or \
   workcell["RIGHT"].get("robot_ip") != devices["franka"]["right"]["ip"]:
    raise SystemExit("Generated workcell IPs do not match the local device map")
if hand.get("gello", {}).get("right", {}).get("gripper_endpoints") != endpoints:
    raise SystemExit("Franka Hand config motor-8 endpoints differ from devices.yaml")
if hand.get("gello", {}).get("right", {}).get("direction_and_zero_verified") != right.get("direction_and_zero_verified"):
    raise SystemExit("Franka Hand config GELLO verification differs from devices.yaml")
if hand["right_gripper"].get("control_verified") is not True or hand["right_gripper"].get("telemetry_verified") is not True:
    raise SystemExit("Franka Hand control and telemetry are not verified")
from teleop_runtime.local_dual.bridge_config import parse_bridge_config
parse_bridge_config(hand)
print(devices["franka"]["left"]["ip"])
print(devices["franka"]["right"]["ip"])
print(devices["gello"]["right"]["serial"])
PY
)
[[ ${#DEPLOYMENT[@]} -eq 3 ]] || exit 2
LEFT_FRANKA_IP="${DEPLOYMENT[0]}"
RIGHT_FRANKA_IP="${DEPLOYMENT[1]}"
RIGHT_GELLO_SERIAL="${DEPLOYMENT[2]}"

if [[ ! -e "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_${RIGHT_GELLO_SERIAL}-if00" ]]; then
  echo "Configured right GELLO USB identity is not connected." >&2
  exit 2
fi
PYTHONPATH="$REPO_ROOT:$REPO_ROOT/adapters/pico/src" python3 "$REPO_ROOT/ops/diagnostics/local_dual/preflight.py" \
  --config "$REPO_ROOT/config/local_dual/devices.yaml"
"$REPO_ROOT/ops/run/preflight.sh" --arms-only --skip-gello
echo "[启动计时] 遥操作配置和只读预检：$((SECONDS - startup_started)) 秒"

runtime_image="${TELEOP_RUNTIME_IMAGE:-franka-upper-body-teleop:latest}"
if ! docker image inspect "$runtime_image" >/dev/null 2>&1; then
  echo "Missing runtime image: $runtime_image" >&2
  exit 2
fi
ACTIVE_LOCAL_DUAL_HAND_CONTAINERS="$(docker ps \
  --filter label=com.docker.compose.service=tools \
  --filter label=local_dual_session \
  --format '{{.Names}}')"
if [[ -n "$ACTIVE_LOCAL_DUAL_HAND_CONTAINERS" ]]; then
  echo "Refusing to start a second local Franka Hand bridge; an earlier dual-session tools container is still running:" >&2
  while IFS= read -r name; do
    [[ -n "$name" ]] || continue
    printf '  %s\n' "$name" >&2
    printf '  If that session is no longer controlling the hand, stop it with: docker stop --timeout 10 %q\n' "$name" >&2
  done <<< "$ACTIVE_LOCAL_DUAL_HAND_CONTAINERS"
  exit 2
fi
if ss -H -lun 'sport = :5603' | awk 'NF { found=1 } END { exit !found }'; then
  echo "Refusing to start: local Franka Hand UDP port 5603 is already in use." >&2
  echo "Find its owner with: sudo ss -lunp | grep ':5603'" >&2
  exit 2
fi

SERVICES=(franka-control teleop-control moveit-ik gello-bridge)
stack_started=false
hand_pid=""
operator_pid=""
process_alive() {
  [[ -n "$1" ]] && ps -o stat= -p "$1" 2>/dev/null | awk '$1 !~ /^Z/ { alive=1 } END { exit !alive }'
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  for pid in "$hand_pid" "$operator_pid"; do
    [[ -z "$pid" ]] || kill -INT -- "-$pid" 2>/dev/null || true
  done
  for pid in "$hand_pid" "$operator_pid"; do
    [[ -z "$pid" ]] || wait "$pid" 2>/dev/null || true
  done
  local hand_containers=()
  mapfile -t hand_containers < <(docker ps -q \
    --filter "label=local_dual_session=$LOCAL_DUAL_SESSION_ID" \
    --filter label=com.docker.compose.service=tools)
  if ((${#hand_containers[@]})); then
    docker stop --timeout 10 "${hand_containers[@]}" >/dev/null 2>&1 || true
  fi
  if [[ "$stack_started" == true ]]; then
    (cd "$REPO_ROOT/docker" && docker compose stop --timeout 15 "${SERVICES[@]}") || true
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

# The combined launcher starts us early for read-only preflight. Standalone
# teleop keeps its existing behavior. No hardware service starts before here.
if [[ -n "${LOCAL_DUAL_COLLECTOR_PID:-}" ]]; then
  bash "$REPO_ROOT/ops/run/wait_local_dual_collector.sh" "$LOCAL_DUAL_COLLECTOR_PID"
fi

export FRANKA_ROBOT_CONFIG=/workspace/franka_upper_body_teleop/config/local_dual/workcell-dual.yaml
export MOVEIT_LEFT_ROBOT_IP="$LEFT_FRANKA_IP"
export MOVEIT_RIGHT_ROBOT_IP="$RIGHT_FRANKA_IP"
export LOCAL_DUAL_RIGHT_FRANKA_HAND=1
(
  cd "$REPO_ROOT/docker"
  docker compose config --quiet
  running="$(docker compose ps --services --status running)"
  conflicting="$(grep -E '^(franka-control|fake-franka-control|teleop-control|moveit-fake|moveit-real|moveit-ik|preset-ik|arm-ui|hand-control|gello-bridge|pico-bridge|vive-bridge)$' <<<"$running" || true)"
  if [[ -n "$conflicting" ]]; then
    echo "Refusing to start while another controller, bridge, MoveIt or hand-control service is running:" >&2
    echo "$conflicting" >&2
    exit 2
  fi
)
stack_started=true
(
  cd "$REPO_ROOT/docker"
  docker compose up -d "${SERVICES[@]}"
)

setsid env \
  LOCAL_DUAL_RIGHT_FRANKA_IP="$RIGHT_FRANKA_IP" \
  LOCAL_DUAL_HAND_CONFIG=/workspace/franka_upper_body_teleop/config/local_dual/franka-hand.yaml \
  LOCAL_DUAL_HAND_SECRET=/workspace/franka_upper_body_teleop/config/local_dual/hand.secret \
  docker compose --env-file "$REPO_ROOT/docker/.env" -f "$REPO_ROOT/docker/compose.yaml" run --rm --label "local_dual_session=$LOCAL_DUAL_SESSION_ID" --no-TTY --interactive=false --user "$(id -u):$(id -g)" -e ROS_HOME=/tmp/franka-hand-ros \
    -e LOCAL_DUAL_RIGHT_FRANKA_IP="$RIGHT_FRANKA_IP" \
    -e LOCAL_DUAL_HAND_CONFIG=/workspace/franka_upper_body_teleop/config/local_dual/franka-hand.yaml \
    -e LOCAL_DUAL_HAND_SECRET=/workspace/franka_upper_body_teleop/config/local_dual/hand.secret \
    tools /workspace/franka_upper_body_teleop/ops/run/run_local_franka_hand_container.sh &
hand_pid=$!
echo "[启动计时] 控制器已启动，正在等待夹爪反馈：$((SECONDS - startup_started)) 秒"

hand_ready=false
for _ in $(seq 1 40); do
  if ! process_alive "$hand_pid"; then
    echo "Right Franka Hand bridge exited during startup." >&2
    exit 1
  fi
  if ss -H -lun 'sport = :5603' | awk 'NF { found=1 } END { exit !found }'; then
    hand_ready=true
    break
  fi
  sleep 1
done
if [[ "$hand_ready" != true ]]; then
  echo "Timed out waiting for the right Franka Hand telemetry bridge." >&2
  exit 1
fi

setsid "$REPO_ROOT/ops/run/run_operator.sh" \
  --arm-source gello \
  --gello-config "$REPO_ROOT/config/local_dual/gello-runtime.yaml" \
  --local-right-gripper-read-only \
  --local-right-gripper-telemetry \
  --local-right-gripper-secret "$REPO_ROOT/config/local_dual/hand.secret" \
  --hand-source none &
operator_pid=$!
echo "[启动计时] 夹爪桥就绪，已启动操作界面：$((SECONDS - startup_started)) 秒"

echo "Dual FR3 teleop is live. Press Ctrl-C here to stop the teleop, hand bridge and controllers."
set +e
wait -n "$hand_pid" "$operator_pid"
status=$?
set -e
exit "$status"
