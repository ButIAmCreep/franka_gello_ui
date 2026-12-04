#!/usr/bin/env bash
# Prepare ignored local configs from the preserved left baseline and device map.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual setup is restricted to branch fr3_sharpa." >&2
  exit 2
}

for path in \
  "$REPO_ROOT/config/local_dual/devices.yaml" \
  "$REPO_ROOT/config/local_dual/right-proposed.yaml" \
  "$REPO_ROOT/config/local_dual/left-baseline/SHA256SUMS"; do
  [[ -f "$path" ]] || {
    echo "Required local setup file is missing: $path" >&2
    exit 2
  }
done

(
  cd "$REPO_ROOT"
  sha256sum --check config/local_dual/left-baseline/SHA256SUMS
)

if [[ ! -e "$REPO_ROOT/config/local_dual/franka-hand.yaml" ]]; then
  cp \
    "$REPO_ROOT/config/local_dual/franka-hand.yaml.example" \
    "$REPO_ROOT/config/local_dual/franka-hand.yaml"
fi

PYTHONPATH="$REPO_ROOT:$REPO_ROOT/adapters/pico/src" \
  python3 "$REPO_ROOT/ops/diagnostics/local_dual/prepare_runtime_config.py"
"$REPO_ROOT/ops/setup/create_local_dual_secret.sh"

echo "Local dual config is prepared. Check the generated right GELLO motion gate and the separate Franka Hand input gate before supervised use."
