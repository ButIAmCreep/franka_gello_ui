#!/usr/bin/env bash
# Container-side supervisor for the read-only collection processes.
set -euo pipefail

REPO_ROOT=/workspace/franka_upper_body_teleop
export LOCAL_DUAL_REPO_ROOT="$REPO_ROOT"
# Run the collector modules from the mounted checkout so operational fixes do
# not silently use a stale copy from ros_ws/install.
export PYTHONPATH="$REPO_ROOT/ros_ws/src/teleop_data_collector${PYTHONPATH:+:$PYTHONPATH}"
receiver_pid=""
camera_pid=""
archive_relay_pid=""
archive_video_pid=""
collector_pid=""

pid_alive() {
  [[ -n "$1" ]] && kill -0 -- "$1" 2>/dev/null
}

cleanup() {
  local status=$?
  trap - EXIT INT TERM
  # Let the collector close any active bag before stopping its video source.
  if pid_alive "$collector_pid"; then
    kill -TERM -- "-$collector_pid" 2>/dev/null || true
    wait "$collector_pid" 2>/dev/null || true
  fi
  # A background Python process can inherit SIGINT as ignored from the shell.
  # SIGTERM lets rclpy stop the read-only relay without blocking cleanup.
  for pid in "$archive_video_pid" "$archive_relay_pid"; do
    if pid_alive "$pid"; then kill -TERM -- "$pid" 2>/dev/null || true; fi
  done
  for pid in "$camera_pid" "$receiver_pid"; do
    if pid_alive "$pid"; then
      kill -INT -- "$pid" 2>/dev/null || true
    fi
  done
  for pid in "$archive_video_pid" "$archive_relay_pid" "$camera_pid" "$receiver_pid"; do
    [[ -z "$pid" ]] || wait "$pid" 2>/dev/null || true
  done
  exit "$status"
}
trap cleanup EXIT INT TERM

: "${COLLECTION_OUTPUT_DIR:?}"
: "${COLLECTION_CAMERA_CONFIG:?}"
: "${COLLECTION_WORKCELL_HASH:?}"
: "${COLLECTION_CAM0_SERIAL:?}"
: "${COLLECTION_CAM0_SEMANTIC:?}"
: "${COLLECTION_CAM1_SERIAL:?}"
: "${COLLECTION_CAM1_SEMANTIC:?}"
: "${COLLECTION_CAM2_SERIAL:?}"
: "${COLLECTION_CAM2_SEMANTIC:?}"
: "${ORBBEC_SDK_LICENSE_ACCEPTED:?}"
: "${COLLECTION_RECORD_CONFIG:?}"
COLLECTION_START_HAND_TELEMETRY="${COLLECTION_START_HAND_TELEMETRY:-true}"
if [[ "$COLLECTION_RECORD_CONFIG" == *record_local_dual_franka_hand.yaml ]]; then
  retimer="$LOCAL_DUAL_REPO_ROOT/ops/diagnostics/local_dual/build/mcap_retime"
  [[ -x "$retimer" ]] || {
    echo "MCAP timestamp rewriter is missing; start through ops/run/start_local_dual_recording.sh." >&2
    exit 2
  }
fi

if [[ "$COLLECTION_START_HAND_TELEMETRY" == "true" ]]; then
  ros2 run teleop_hand_telemetry hand_telemetry_receiver --ros-args \
    -p bind_host:=127.0.0.1 -p bind_port:=5602 -p max_staleness_ms:=150.0 &
  receiver_pid=$!
elif [[ "$COLLECTION_START_HAND_TELEMETRY" != "false" ]]; then
  echo "COLLECTION_START_HAND_TELEMETRY must be true or false" >&2
  exit 2
fi

if [[ "$COLLECTION_START_HAND_TELEMETRY" == "false" ]]; then
  python3 -m teleop_data_collector.archive_relays &
  archive_relay_pid=$!
fi

if [[ -n "${COLLECTION_ARCHIVE_VIDEO_PROFILE:-}" ]]; then
  [[ -f "$COLLECTION_ARCHIVE_VIDEO_PROFILE" ]] || { echo "Archive video profile not found" >&2; exit 2; }
  python3 -m teleop_data_collector.archive_video_node --profile "$COLLECTION_ARCHIVE_VIDEO_PROFILE" &
  archive_video_pid=$!
fi

ros2 launch teleop_camera_bringup triple_camera.launch.py \
  deployment_config:="$COLLECTION_CAMERA_CONFIG" &
camera_pid=$!

sleep 1
if [[ -n "$receiver_pid" ]] && ! pid_alive "$receiver_pid"; then
  echo "Hand telemetry receiver exited during startup" >&2
  exit 1
fi
if [[ -n "$archive_relay_pid" ]] && ! pid_alive "$archive_relay_pid"; then
  echo "Archive standard-message relay exited during startup" >&2
  exit 1
fi
if [[ -n "$archive_video_pid" ]] && ! pid_alive "$archive_video_pid"; then
  echo "Archive video encoder exited during startup" >&2
  exit 1
fi
pid_alive "$camera_pid" || {
  echo "Camera bringup exited during startup" >&2
  exit 1
}

# Do not expose the collector UI until every configured camera stream has
# produced a frame. This keeps the first operator-triggered episode from
# starting while one or more cameras are still initializing.
camera_ready_timeout="${COLLECTION_CAMERA_READY_TIMEOUT_SEC:-90}"
[[ "$camera_ready_timeout" =~ ^[1-9][0-9]*$ ]] || {
  echo "COLLECTION_CAMERA_READY_TIMEOUT_SEC must be a positive integer" >&2
  exit 2
}
camera_ready_topics=(
  "/cam0/color/image_raw|sensor_msgs/msg/Image"
  "/cam0/depth/image_raw|sensor_msgs/msg/Image"
  "/cam0/color/camera_info|sensor_msgs/msg/CameraInfo"
  "/cam0/depth/camera_info|sensor_msgs/msg/CameraInfo"
  "/cam1/color/image_raw|sensor_msgs/msg/Image"
  "/cam1/color/camera_info|sensor_msgs/msg/CameraInfo"
  "/cam2/color/image_raw|sensor_msgs/msg/Image"
  "/cam2/color/camera_info|sensor_msgs/msg/CameraInfo"
  "/devices/orbbec_head/cameras/head/color/camera_info|sensor_msgs/msg/CameraInfo"
  "/devices/orbbec_head/cameras/head/depth/camera_info|sensor_msgs/msg/CameraInfo"
  "/devices/orbbec_left/cameras/wrist_left/color/camera_info|sensor_msgs/msg/CameraInfo"
  "/devices/orbbec_right/cameras/wrist_right/color/camera_info|sensor_msgs/msg/CameraInfo"
)
if [[ "$COLLECTION_START_HAND_TELEMETRY" == "false" ]]; then
  camera_ready_topics+=(
    "/devices/orbbec_head/cameras/head/depth/image_raw/compressedDepth|sensor_msgs/msg/CompressedImage"
  )
fi
camera_ready_deadline=$((SECONDS + camera_ready_timeout))
for entry in "${camera_ready_topics[@]}"; do
  topic="${entry%%|*}"
  type="${entry#*|}"
  remaining=$((camera_ready_deadline - SECONDS))
  if ((remaining <= 0)) || ! timeout --foreground "${remaining}s" \
      ros2 topic echo --no-daemon "$topic" "$type" --once \
      --qos-reliability best_effort >/dev/null 2>&1; then
    echo "Required camera stream did not produce a frame before timeout: $topic" >&2
    exit 1
  fi
  echo "[PASS] camera stream ready: $topic"
done

setsid ros2 run teleop_data_collector rosbag_data_collector --ros-args \
  --params-file "$COLLECTION_RECORD_CONFIG" \
  -p output_dir:="$COLLECTION_OUTPUT_DIR" \
  -p quality_dir:="/collection_data/数据分类" \
  -p workcell_config_hash:="$COLLECTION_WORKCELL_HASH" \
  -p device_identities.cam0_serial:="$COLLECTION_CAM0_SERIAL" \
  -p device_identities.cam0_semantic:="$COLLECTION_CAM0_SEMANTIC" \
  -p device_identities.cam1_serial:="$COLLECTION_CAM1_SERIAL" \
  -p device_identities.cam1_semantic:="$COLLECTION_CAM1_SEMANTIC" \
  -p device_identities.cam2_serial:="$COLLECTION_CAM2_SERIAL" \
  -p device_identities.cam2_semantic:="$COLLECTION_CAM2_SEMANTIC" &
collector_pid=$!

# If a required child exits, stop the collector while its collaborators are
# still alive so the current episode is finalized as interrupted.
watched=("$collector_pid" "$camera_pid")
for pid in "$receiver_pid" "$archive_relay_pid" "$archive_video_pid"; do
  [[ -z "$pid" ]] || watched+=("$pid")
done
set +e
wait -n -p exited_pid "${watched[@]}"
status=$?
set -e
if [[ "${exited_pid:-}" != "$collector_pid" ]]; then
  echo "A required collection process exited (PID ${exited_pid:-unknown}); interrupting the collector." >&2
  exit 1
fi
collector_pid=""
exit "$status"
