#!/usr/bin/env bash
# Start the right Franka Hand action server and gated GELLO-to-hand bridge.
set -eo pipefail

REPO_ROOT=/workspace/franka_upper_body_teleop
: "${LOCAL_DUAL_RIGHT_FRANKA_IP:?}"
: "${LOCAL_DUAL_HAND_CONFIG:?}"
: "${LOCAL_DUAL_HAND_SECRET:?}"

source /opt/ros/humble/setup.bash
source /opt/vendor_ws/install/setup.bash
source "$REPO_ROOT/ros_ws/install/setup.bash"
source "$REPO_ROOT/install/franka-hand/setup.bash"
set -u
expected_hand_prefix="$REPO_ROOT/install/franka-hand/franka_gripper"
if ! resolved_hand_prefix="$(ros2 pkg prefix franka_gripper 2>/dev/null)"; then
  echo "Could not resolve the Franka Hand ROS package after loading the local overlay." >&2
  exit 2
fi
if [[ "$(realpath -- "$resolved_hand_prefix")" != "$(realpath -- "$expected_hand_prefix")" ]]; then
  echo "Refusing to start the wrong Franka Hand driver package." >&2
  echo "  Expected local patch: $expected_hand_prefix" >&2
  echo "  ROS resolved:         $resolved_hand_prefix" >&2
  exit 2
fi
echo "Using locally patched Franka Hand driver: $resolved_hand_prefix"
export PYTHONPATH="$REPO_ROOT${PYTHONPATH:+:$PYTHONPATH}"
cd "$REPO_ROOT"

driver_pid=""
cleanup() {
  local status=$?
  local attempt
  trap - EXIT INT TERM
  if [[ -n "$driver_pid" ]] && kill -0 "$driver_pid" 2>/dev/null; then
    # setsid below gives the ROS launch and all of its children a dedicated
    # process group.  Background children can inherit SIGINT as ignored from
    # a non-interactive shell, so use TERM and a bounded KILL fallback.
    kill -TERM -- "-$driver_pid" 2>/dev/null || true
    for attempt in $(seq 1 30); do
      kill -0 "$driver_pid" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL -- "-$driver_pid" 2>/dev/null || true
    wait "$driver_pid" 2>/dev/null || true
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

command -v setsid >/dev/null || {
  echo "setsid is required to stop the Franka Hand driver cleanly." >&2
  exit 1
}

setsid ros2 launch franka_gripper gripper.launch.py \
  "robot_ip:=$LOCAL_DUAL_RIGHT_FRANKA_IP" namespace:=right arm_id:=fr3 &
driver_pid=$!

ready=false
for _ in $(seq 1 30); do
  if ! kill -0 "$driver_pid" 2>/dev/null; then
    echo "Right Franka Hand driver exited during startup." >&2
    exit 1
  fi
  if ros2 action list | grep -Fxq /right/franka_gripper/move && \
     timeout 6s ros2 topic echo --no-daemon /right/franka_gripper/joint_states sensor_msgs/msg/JointState --once >/dev/null 2>&1; then
    ready=true
    break
  fi
  sleep 1
done
if [[ "$ready" != true ]]; then
  echo "Timed out waiting for Franka Hand action server and fresh measured state." >&2
  exit 1
fi

python3 -m teleop_runtime.local_dual.ros_hand_node \
  --config "$LOCAL_DUAL_HAND_CONFIG" \
  --secret "$LOCAL_DUAL_HAND_SECRET" \
  --port 5603 \
  --enable-motion
