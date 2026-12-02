#!/usr/bin/env bash
set -euo pipefail

# Thor128 workcell layout. Both FR3 controllers and the Ethernet head camera
# use the same NIC, so its MSI-X queues are shared and spread over CPUs 10-11.
STATE_DIR=/run/franka-rt-tuning
CHRT=/usr/bin/chrt
FCI_NETWORK_DEVICE=enP2p1s0
FCI_IRQ_CPUS="10,11"
FCI_IRQS=()
CONTROL_CPUS=(8 9 12 13)
TUNED_CPUS=(8 9 10 11 12 13)
FCI_IRQ_PRIORITY=80
NON_FCI_IRQ_PRIORITY=20
MAX_CSTATE_LATENCY_US=10

require_root() {
  if [[ $EUID -ne 0 ]]; then
    echo "franka_rt_tuning.sh must run as root" >&2
    exit 1
  fi
}

require_realtime_kernel() {
  if [[ ! -r /sys/kernel/realtime || "$(</sys/kernel/realtime)" != 1 ]]; then
    echo "Refusing RT tuning: PREEMPT_RT is not active (kernel $(uname -r))." >&2
    return 1
  fi
}

device_irqs() {
  awk -F: -v prefix="${FCI_NETWORK_DEVICE}-" \
    'index($0, prefix) {gsub(/[[:space:]]/, "", $1); print $1}' \
    /proc/interrupts
}

wait_for_device_irqs() {
  local attempt
  for ((attempt = 0; attempt < 300; attempt++)); do
    if [[ -e "/sys/class/net/$FCI_NETWORK_DEVICE" ]] && \
       device_irqs | read -r; then
      return 0
    fi
    sleep 0.1
  done
  echo "No IRQs found for $FCI_NETWORK_DEVICE after 30 seconds" >&2
  return 1
}

is_fci_irq() {
  local candidate=$1 irq
  for irq in "${FCI_IRQS[@]:-}"; do
    [[ "$candidate" == "$irq" ]] && return 0
  done
  return 1
}

irq_affinity_uses_control_cpu() {
  local affinity=$1 item first last cpu
  local -a items
  IFS=, read -r -a items <<<"$affinity"
  for item in "${items[@]}"; do
    if [[ "$item" == *-* ]]; then
      first=${item%-*}
      last=${item#*-}
      for cpu in "${CONTROL_CPUS[@]}"; do
        ((cpu >= first && cpu <= last)) && return 0
      done
    else
      for cpu in "${CONTROL_CPUS[@]}"; do
        [[ "$item" == "$cpu" ]] && return 0
      done
    fi
  done
  return 1
}

irq_thread_ids() {
  local irq=$1
  ps -e -o tid= -o comm= | awk -v prefix="irq/$irq-" '$2 ~ ("^" prefix) {print $1}'
}

irq_thread_priority() {
  local tid=$1
  LC_ALL=C "$CHRT" -p "$tid" | awk '/priority:/ {print $NF; exit}'
}

set_irq_thread_priority() {
  local irq=$1 target=$2 state_file=$3 tid old
  while read -r tid; do
    [[ -n "$tid" ]] || continue
    old=$(irq_thread_priority "$tid")
    [[ -n "$old" ]] || {
      echo "Could not read FIFO priority for IRQ thread $tid (IRQ $irq)" >&2
      return 1
    }
    printf '%s %s %s\n' "$irq" "$tid" "$old" >>"$state_file"
    "$CHRT" -f -p "$target" "$tid"
  done < <(irq_thread_ids "$irq")
}

cstate_disable_paths() {
  local cpu=$1 state latency
  for state in "/sys/devices/system/cpu/cpu$cpu/cpuidle"/state*; do
    [[ -r "$state/latency" ]] || continue
    latency=$(<"$state/latency")
    if ((latency > MAX_CSTATE_LATENCY_US)); then
      printf '%s\n' "$state/disable"
    fi
  done
}

effective_irq_affinity_file() {
  local irq=$1
  if [[ -r "/proc/irq/$irq/effective_affinity_list" ]]; then
    printf '/proc/irq/%s/effective_affinity_list\n' "$irq"
  else
    printf '/proc/irq/%s/smp_affinity_list\n' "$irq"
  fi
}

restore_state() {
  local irq old tid cpu path
  trap - ERR
  if [[ -f "$STATE_DIR/irq-affinity.before" ]]; then
    while read -r irq old; do
      [[ -n "$irq" && -n "$old" ]] || continue
      path="/proc/irq/$irq/smp_affinity_list"
      [[ -w "$path" ]] && printf '%s\n' "$old" >"$path" || true
    done <"$STATE_DIR/irq-affinity.before"
  fi
  for path in "$STATE_DIR/fci-irq-thread-priority.before" \
              "$STATE_DIR/non-fci-irq-thread-priority.before"; do
    [[ -f "$path" ]] || continue
    while read -r irq tid old; do
      [[ -n "$irq" && -n "$tid" && -n "$old" ]] || continue
      [[ -d "/proc/$tid" ]] && "$CHRT" -f -p "$old" "$tid" || true
    done <"$path"
  done
  if [[ -f "$STATE_DIR/min-frequency.before" ]]; then
    while read -r cpu old; do
      [[ -n "$cpu" && -n "$old" ]] || continue
      path="/sys/devices/system/cpu/cpu$cpu/cpufreq/scaling_min_freq"
      [[ -w "$path" ]] && printf '%s\n' "$old" >"$path" || true
    done <"$STATE_DIR/min-frequency.before"
  fi
  if [[ -f "$STATE_DIR/cpuidle-disable.before" ]]; then
    while read -r path old; do
      [[ -n "$path" && -n "$old" ]] || continue
      [[ -w "$path" ]] && printf '%s\n' "$old" >"$path" || true
    done <"$STATE_DIR/cpuidle-disable.before"
  fi
}

start_tuning() {
  local irq path old cpu min_path max_path maximum target index actual tid
  local -a irqs
  require_root
  require_realtime_kernel
  [[ ! -e "$STATE_DIR/started-at" ]] || {
    echo "Franka RT tuning is already active; run '$0 stop' before restarting." >&2
    return 1
  }

  rm -rf "$STATE_DIR"
  install -d -m 0755 "$STATE_DIR"
  : >"$STATE_DIR/irq-affinity.before"
  : >"$STATE_DIR/fci-irq-thread-priority.before"
  : >"$STATE_DIR/non-fci-irq-thread-priority.before"
  : >"$STATE_DIR/min-frequency.before"
  : >"$STATE_DIR/cpuidle-disable.before"
  trap 'restore_state; rm -rf "$STATE_DIR"' ERR

  wait_for_device_irqs
  mapfile -t irqs < <(device_irqs)
  ((${#irqs[@]} > 0)) || {
    echo "No interrupt queues detected for $FCI_NETWORK_DEVICE" >&2
    return 1
  }
  FCI_IRQS=("${irqs[@]}")

  index=0
  for irq in "${irqs[@]}"; do
    path="/proc/irq/$irq/smp_affinity_list"
    [[ -r "$path" && -w "$path" ]] || {
      echo "Cannot set affinity for $FCI_NETWORK_DEVICE IRQ $irq" >&2
      return 1
    }
    old=$(<"$path")
    printf '%s %s\n' "$irq" "$old" >>"$STATE_DIR/irq-affinity.before"
    if ((index % 2 == 0)); then target=10; else target=11; fi
    printf '%s\n' "$target" >"$path"
    actual=$(<"$(effective_irq_affinity_file "$irq")")
    [[ "$actual" == "$target" ]] || {
      echo "IRQ $irq requested CPU $target but effective affinity is $actual" >&2
      return 1
    }
    ((index += 1))
  done

  for irq in "${FCI_IRQS[@]}"; do
    set_irq_thread_priority "$irq" "$FCI_IRQ_PRIORITY" \
      "$STATE_DIR/fci-irq-thread-priority.before"
  done
  for path in /proc/irq/[0-9]*/smp_affinity_list; do
    [[ -r "$path" ]] || continue
    irq=${path#/proc/irq/}
    irq=${irq%/smp_affinity_list}
    is_fci_irq "$irq" && continue
    old=$(<"$path")
    irq_affinity_uses_control_cpu "$old" || continue
    set_irq_thread_priority "$irq" "$NON_FCI_IRQ_PRIORITY" \
      "$STATE_DIR/non-fci-irq-thread-priority.before"
  done

  for cpu in "${TUNED_CPUS[@]}"; do
    min_path="/sys/devices/system/cpu/cpu$cpu/cpufreq/scaling_min_freq"
    max_path="/sys/devices/system/cpu/cpu$cpu/cpufreq/scaling_max_freq"
    [[ -w "$min_path" && -r "$max_path" ]] || {
      echo "CPU frequency controls unavailable for CPU $cpu" >&2
      return 1
    }
    old=$(<"$min_path")
    maximum=$(<"$max_path")
    printf '%s %s\n' "$cpu" "$old" >>"$STATE_DIR/min-frequency.before"
    printf '%s\n' "$maximum" >"$min_path"
  done

  for cpu in "${TUNED_CPUS[@]}"; do
    while read -r path; do
      [[ -w "$path" ]] || {
        echo "cpuidle control unavailable: $path" >&2
        return 1
      }
      old=$(<"$path")
      printf '%s %s\n' "$path" "$old" >>"$STATE_DIR/cpuidle-disable.before"
      printf '1\n' >"$path"
    done < <(cstate_disable_paths "$cpu")
  done

  date --iso-8601=seconds >"$STATE_DIR/started-at"
  trap - ERR
  echo "Thor128 Franka RT tuning active; NIC queue IRQs are distributed across CPUs 10-11."
}

stop_tuning() {
  require_root
  [[ -d "$STATE_DIR" ]] || {
    echo "No saved Franka RT tuning state found." >&2
    return 1
  }
  restore_state
  rm -rf "$STATE_DIR"
  echo "Thor128 Franka RT tuning restored to the saved host state."
}

show_status() {
  local irq cpu affinity tid
  if [[ -r /sys/kernel/realtime ]]; then
    printf 'PREEMPT_RT=%s kernel=%s\n' "$(</sys/kernel/realtime)" "$(uname -r)"
  else
    printf 'PREEMPT_RT=missing kernel=%s\n' "$(uname -r)"
  fi
  printf 'FCI_NETWORK_DEVICE=%s requested_IRQ_CPUS=%s\n' "$FCI_NETWORK_DEVICE" "$FCI_IRQ_CPUS"
  while read -r irq; do
    [[ -n "$irq" ]] || continue
    affinity=$(<"$(effective_irq_affinity_file "$irq")")
    printf '%s IRQ=%s effective_affinity=%s' "$FCI_NETWORK_DEVICE" "$irq" "$affinity"
    while read -r tid; do
      [[ -n "$tid" ]] || continue
      printf ' thread=%s fifo_priority=%s' "$tid" "$(irq_thread_priority "$tid")"
    done < <(irq_thread_ids "$irq")
    printf '\n'
  done < <(device_irqs)
  for cpu in "${TUNED_CPUS[@]}"; do
    path="/sys/devices/system/cpu/cpu$cpu/cpufreq/scaling_min_freq"
    if [[ -r "$path" ]]; then
      printf 'cpu%s min_frequency=%s\n' "$cpu" "$(<"$path")"
    fi
  done
  if [[ -f "$STATE_DIR/started-at" ]]; then
    printf 'tuning_started=%s\n' "$(<"$STATE_DIR/started-at")"
  else
    echo "tuning_started=inactive"
  fi
}

case "${1:-}" in
  start) start_tuning ;;
  stop) stop_tuning ;;
  status) show_status ;;
  *)
    echo "usage: $0 {start|stop|status}" >&2
    exit 2
    ;;
esac
