#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /opt/vendor_ws/install/setup.bash
if [[ -f /opt/orbbec_ws/install/.orbbec-arm64-sdk-2.8.6 && \
      -f /opt/orbbec_ws/install/local_setup.bash ]]; then
  source /opt/orbbec_ws/install/local_setup.bash
fi
if [[ -f /workspace/franka_upper_body_teleop/ros_ws/install/setup.bash ]]; then
  source /workspace/franka_upper_body_teleop/ros_ws/install/setup.bash
fi

exec "$@"
