#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run this installer as root." >&2
  exit 1
fi
if [[ "$(uname -m)" != aarch64 || ! -e /etc/nv_tegra_release ]]; then
  echo "This installer is specifically for Thor128 / Jetson Linux." >&2
  exit 1
fi
if [[ ! -e /boot/Image.real-time ]] || \
   ! find /lib/modules -mindepth 1 -maxdepth 1 -type d -name '*-rt-tegra' -print -quit | grep -q .; then
  echo "Install NVIDIA's Thor PREEMPT_RT packages first; no files were changed." >&2
  exit 1
fi

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
BOOT_CONFIG=/boot/extlinux/extlinux.conf
STATE_ROOT=/var/lib/franka-rt-tuning
STATE_FILE="$STATE_ROOT/install-state"
BACKUP_ROOT=/var/backups/franka-rt-tuning
STAMP="$(date +%Y%m%d_%H%M%S)"
BACKUP_DIR="$BACKUP_ROOT/$STAMP"
SYSTEMD_OFFLINE=${FRANKA_RT_INSTALL_OFFLINE:-0}

[[ -w "$BOOT_CONFIG" ]] || {
  echo "Cannot write $BOOT_CONFIG; no files were changed." >&2
  exit 1
}
[[ ! -e "$STATE_FILE" ]] || {
  echo "Thor Franka RT tuning is already installed; roll it back before reinstalling." >&2
  exit 1
}

install -d -m 0755 "$STATE_ROOT" "$BACKUP_DIR"
cp -a "$BOOT_CONFIG" "$BACKUP_DIR/extlinux.conf"

had_service=0
had_runtime=0
had_rollback=0
service_was_enabled=0
if [[ -e /etc/systemd/system/multi-user.target.wants/franka-rt-tuning.service || \
      -e /etc/systemd/system/graphical.target.wants/franka-rt-tuning.service ]]; then
  service_was_enabled=1
elif [[ "$SYSTEMD_OFFLINE" != 1 && -r /proc/1/comm && "$(</proc/1/comm)" == systemd ]]; then
  systemctl is-enabled --quiet franka-rt-tuning.service 2>/dev/null && service_was_enabled=1 || true
fi
if [[ -e /etc/systemd/system/franka-rt-tuning.service ]]; then
  cp -a /etc/systemd/system/franka-rt-tuning.service "$BACKUP_DIR/service"
  had_service=1
fi
if [[ -e /usr/local/sbin/franka-rt-tuning ]]; then
  cp -a /usr/local/sbin/franka-rt-tuning "$BACKUP_DIR/runtime"
  had_runtime=1
fi
if [[ -e /usr/local/sbin/rollback-franka-rt-tuning ]]; then
  cp -a /usr/local/sbin/rollback-franka-rt-tuning "$BACKUP_DIR/rollback"
  had_rollback=1
fi

printf 'BACKUP_DIR=%q\n' "$BACKUP_DIR" >"$STATE_FILE"
printf 'BOOT_CONFIG=%q\n' "$BOOT_CONFIG" >>"$STATE_FILE"
printf 'HAD_SERVICE=%s\n' "$had_service" >>"$STATE_FILE"
printf 'HAD_RUNTIME=%s\n' "$had_runtime" >>"$STATE_FILE"
printf 'HAD_ROLLBACK=%s\n' "$had_rollback" >>"$STATE_FILE"
printf 'SERVICE_WAS_ENABLED=%s\n' "$service_was_enabled" >>"$STATE_FILE"
chmod 0600 "$STATE_FILE"

restore_install_failure() {
  local status=$?
  trap - ERR
  cp -a "$BACKUP_DIR/extlinux.conf" "$BOOT_CONFIG"
  rm -f /etc/systemd/system/multi-user.target.wants/franka-rt-tuning.service \
        /etc/systemd/system/graphical.target.wants/franka-rt-tuning.service
  if ((had_service)); then
    cp -a "$BACKUP_DIR/service" /etc/systemd/system/franka-rt-tuning.service
  else
    rm -f /etc/systemd/system/franka-rt-tuning.service
  fi
  if ((had_runtime)); then
    cp -a "$BACKUP_DIR/runtime" /usr/local/sbin/franka-rt-tuning
  else
    rm -f /usr/local/sbin/franka-rt-tuning
  fi
  if ((had_rollback)); then
    cp -a "$BACKUP_DIR/rollback" /usr/local/sbin/rollback-franka-rt-tuning
  else
    rm -f /usr/local/sbin/rollback-franka-rt-tuning
  fi
  if ((service_was_enabled)); then
    install -d -m 0755 /etc/systemd/system/multi-user.target.wants
    ln -sfn ../franka-rt-tuning.service \
      /etc/systemd/system/multi-user.target.wants/franka-rt-tuning.service
  fi
  if [[ "$SYSTEMD_OFFLINE" != 1 && -r /proc/1/comm && "$(</proc/1/comm)" == systemd ]]; then
    systemctl daemon-reload >/dev/null 2>&1 || true
  fi
  rm -f "$STATE_FILE"
  exit "$status"
}
trap restore_install_failure ERR

python3 - "$BOOT_CONFIG" <<'PY'
from pathlib import Path
import re
import sys

path = Path(sys.argv[1])
lines = path.read_text().splitlines()
default = None
for line in lines:
    match = re.match(r"\s*DEFAULT\s+(\S+)", line)
    if match:
        default = match.group(1)
        break
if not default:
    raise SystemExit("No DEFAULT label found in extlinux.conf")
default = "real-time"

required = {
    "rcu_nocb_poll": "rcu_nocb_poll",
    "nohz": "nohz=on",
    "isolcpus": "isolcpus=domain,8-13",
    "nohz_full": "nohz_full=8-9,12-13",
    "rcu_nocbs": "rcu_nocbs=8-9,12-13",
    "kthread_cpus": "kthread_cpus=0-7",
    "irqaffinity": "irqaffinity=0-7",
}
in_default = False
found_label = False
found_append = False
output = []
for line in lines:
    if re.match(r"\s*DEFAULT\s+\S+", line):
        output.append("DEFAULT real-time")
        continue
    label = re.match(r"\s*LABEL\s+(\S+)", line)
    if label:
        in_default = label.group(1) == default
        found_label = found_label or in_default
    append = re.match(r"(\s*APPEND\s+)(.*)$", line)
    if in_default and append:
        prefix, value = append.groups()
        words = value.split()
        words = [
            word for word in words
            if word.split("=", 1)[0] not in required and word != "efi=runtime"
        ]
        words.extend(required.values())
        output.append(prefix + " ".join(words))
        found_append = True
    else:
        output.append(line)
if not found_label or not found_append:
    raise SystemExit(f"Default boot label {default!r} has no APPEND line")
path.write_text("\n".join(output) + "\n")
PY

install -m 0755 \
  "$REPO_ROOT/ops/setup/franka_rt_tuning.sh" \
  /usr/local/sbin/franka-rt-tuning
install -m 0755 \
  "$REPO_ROOT/ops/setup/rollback_franka_rt_tuning.sh" \
  /usr/local/sbin/rollback-franka-rt-tuning
install -m 0644 \
  "$REPO_ROOT/ops/setup/franka-rt-tuning.service" \
  /etc/systemd/system/franka-rt-tuning.service

if [[ "$SYSTEMD_OFFLINE" != 1 && -r /proc/1/comm && "$(</proc/1/comm)" == systemd ]]; then
  systemctl daemon-reload
  systemctl enable franka-rt-tuning.service
else
  # Also supports installing into the host root from a root maintenance
  # container whose PID namespace cannot reach the host systemd bus.
  install -d -m 0755 /etc/systemd/system/multi-user.target.wants
  ln -sfn ../franka-rt-tuning.service \
    /etc/systemd/system/multi-user.target.wants/franka-rt-tuning.service
fi
trap - ERR

echo "Thor128 Franka RT tuning installed; extlinux DEFAULT is real-time"
echo "Reboot to activate the CPU isolation arguments and start the IRQ/CPU tuning service."
echo "Rollback command: sudo rollback-franka-rt-tuning"
