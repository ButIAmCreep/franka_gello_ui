#!/usr/bin/env bash
# Readiness only: no container or robot command is issued here.
set -euo pipefail
collector_pid="${1:?collector PID required}"
deadline=$((SECONDS + 60))
while ((SECONDS < deadline)); do
  if ! ps -o stat= -p "$collector_pid" 2>/dev/null | awk '$1 !~ /^Z/ { alive=1 } END { exit !alive }'; then
    echo "Collector exited; refusing to start controllers." >&2
    exit 1
  fi
  if ss -H -ltn 'sport = :5592' | awk 'NF { found=1 } END { exit !found }'; then
    exit 0
  fi
  sleep 0.2
done
echo "Collector control port is not ready; refusing to start controllers." >&2
exit 1
