#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run this rollback as root." >&2
  exit 1
fi

STATE_ROOT=/var/lib/franka-rt-tuning
STATE_FILE="$STATE_ROOT/install-state"
if [[ ! -r "$STATE_FILE" ]]; then
  echo "No installed Thor Franka RT tuning state was found." >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$STATE_FILE"
if [[ -z "${BOOT_CONFIG:-}" || ! -r "$BACKUP_DIR/extlinux.conf" ]]; then
  echo "The saved state is not a Thor extlinux installation; no files were changed." >&2
  exit 1
fi

systemctl disable --now franka-rt-tuning.service 2>/dev/null || true
cp -a "$BACKUP_DIR/extlinux.conf" "$BOOT_CONFIG"

if [[ "${HAD_SERVICE:-0}" == 1 ]]; then
  cp -a "$BACKUP_DIR/service" /etc/systemd/system/franka-rt-tuning.service
else
  rm -f /etc/systemd/system/franka-rt-tuning.service
fi
if [[ "${HAD_RUNTIME:-0}" == 1 ]]; then
  cp -a "$BACKUP_DIR/runtime" /usr/local/sbin/franka-rt-tuning
else
  rm -f /usr/local/sbin/franka-rt-tuning
fi
if [[ "${HAD_ROLLBACK:-0}" == 1 ]]; then
  cp -a "$BACKUP_DIR/rollback" /usr/local/sbin/rollback-franka-rt-tuning
else
  rm -f /usr/local/sbin/rollback-franka-rt-tuning
fi

systemctl daemon-reload
if [[ "${SERVICE_WAS_ENABLED:-0}" == 1 ]]; then
  systemctl enable franka-rt-tuning.service >/dev/null
else
  systemctl disable franka-rt-tuning.service >/dev/null 2>&1 || true
fi
rm -f "$STATE_FILE"
echo "Thor Franka RT tuning was rolled back. Reboot to restore the saved boot arguments."
