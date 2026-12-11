#!/usr/bin/env bash
# Reuse generated config only within this launch, and only while all content matches.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
generator="$repo_root/ops/diagnostics/local_dual/prepare_runtime_config.py"
if [[ -z "${LOCAL_DUAL_STARTUP_DIR:-}" ]]; then
  exec python3 "$generator"
fi
exec python3 "$repo_root/ops/diagnostics/local_dual/startup_cache.py" \
  --stamp "$LOCAL_DUAL_STARTUP_DIR/runtime-config.stamp" \
  --file "$generator" \
  --file "$repo_root/config/local_dual/devices.yaml" \
  --file "$repo_root/config/local_dual/right-proposed.yaml" \
  --file "$repo_root/config/local_dual/left-baseline/gello-left.yaml" \
  --file "$repo_root/config/workcell/current.yaml" \
  --file "$repo_root/config/local_dual/franka-hand.yaml.example" \
  --file "$repo_root/data_collection/config/cameras.yaml.example" \
  --output "$repo_root/config/local_dual/gello-runtime.yaml" \
  --output "$repo_root/config/local_dual/workcell-dual.yaml" \
  --output "$repo_root/config/local_dual/franka-hand.yaml" \
  --output "$repo_root/data_collection/config/cameras.yaml" \
  -- python3 "$generator"
