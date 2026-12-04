#!/usr/bin/env bash
# Desktop entry: keep startup errors visible in its terminal window.
set -uo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
conda_setup=/home/litchi/miniforge3/etc/profile.d/conda.sh
if [[ ! -r "$conda_setup" ]]; then
  echo "无法找到 Conda：$conda_setup"
  read -r -p '按回车关闭窗口...'
  exit 1
fi
source "$conda_setup"
if ! conda activate gello-upper-body-teleop; then
  echo '无法启用 gello-upper-body-teleop 环境。'
  read -r -p '按回车关闭窗口...'
  exit 1
fi
cd "$repo_root" || exit 1
"$repo_root/ops/run/start_local_dual_collection.sh" --supervised --data-root /home/litchi/franka_teleop_data
status=$?
if (( status != 0 && status != 130 )); then
  printf '\n采集程序已退出（状态 %s）。请查看上方信息。\n' "$status"
  read -r -p '按回车关闭窗口...' || true
fi
exit "$status"
