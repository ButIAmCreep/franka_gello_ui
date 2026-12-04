#!/usr/bin/env bash
set -euo pipefail

MIN_RMEM_MAX=16777216
MIN_RMEM_DEFAULT=8388608
RMEM_MAX="$(cat /proc/sys/net/core/rmem_max)"
RMEM_DEFAULT="$(cat /proc/sys/net/core/rmem_default)"

if ((RMEM_MAX < MIN_RMEM_MAX || RMEM_DEFAULT < MIN_RMEM_DEFAULT)); then
  echo "[FAIL] ROS 2 UDP receive buffers are below the tested minimum." >&2
  echo "  net.core.rmem_max:     $RMEM_MAX (need >= $MIN_RMEM_MAX)" >&2
  echo "  net.core.rmem_default: $RMEM_DEFAULT (need >= $MIN_RMEM_DEFAULT)" >&2
  echo "Temporary fix for this boot:" >&2
  echo "  sudo sysctl -w net.core.rmem_max=$MIN_RMEM_MAX net.core.rmem_default=$MIN_RMEM_DEFAULT" >&2
  echo "Persistent fix:" >&2
  echo "  sudo tee /etc/sysctl.d/99-local-dual-teleop.conf >/dev/null <<'EOF'" >&2
  echo "  net.core.rmem_max=$MIN_RMEM_MAX" >&2
  echo "  net.core.rmem_default=$MIN_RMEM_DEFAULT" >&2
  echo "  EOF" >&2
  echo "  sudo sysctl --system" >&2
  exit 2
fi

echo "[PASS] ROS 2 UDP buffers: rmem_max=$RMEM_MAX rmem_default=$RMEM_DEFAULT"
