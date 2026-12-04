#!/usr/bin/env bash
# Thor128 installer entry point; it refuses to run before PREEMPT_RT is active.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "$repo_root/ops/setup/install_franka_rt_tuning.sh" "$@"
