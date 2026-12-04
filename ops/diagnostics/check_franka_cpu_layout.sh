#!/usr/bin/env bash
# Read-only guard for the host-specific dual-FCI CPU/SMT layout.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ENV_FILE="$REPO_ROOT/docker/.env"
WORKCELL_FILE="$REPO_ROOT/config/workcell/current.yaml"
TUNER_FILE="$REPO_ROOT/ops/setup/franka_rt_tuning.sh"
failures=0

pass() { printf '[PASS] %s\n' "$*"; }
fail() { printf '[FAIL] %s\n' "$*" >&2; failures=$((failures + 1)); }

if [[ -r /sys/kernel/realtime && "$(</sys/kernel/realtime)" == "1" ]]; then
  pass "PREEMPT_RT kernel is active"
else
  fail "Franka FCI requires PREEMPT_RT; /sys/kernel/realtime is missing or not 1 (kernel $(uname -r))"
fi

read_env_value() {
  local key=$1
  awk -F= -v key="$key" \
    '$1 == key {sub(/^[^=]*=/, ""); print; exit}' "$ENV_FILE"
}

expand_cpuset() {
  local cpuset=$1
  local item first last cpu
  local -a items
  IFS=',' read -r -a items <<<"$cpuset"
  for item in "${items[@]}"; do
    if [[ "$item" == *-* ]]; then
      first=${item%-*}
      last=${item#*-}
      for ((cpu = first; cpu <= last; cpu++)); do
        printf '%s\n' "$cpu"
      done
    else
      printf '%s\n' "$item"
    fi
  done
}

sorted_cpuset() {
  expand_cpuset "$1" | LC_ALL=C sort -u
}

cpuset_intersection() {
  comm -12 <(sorted_cpuset "$1") <(sorted_cpuset "$2") | paste -sd, -
}

cpuset_difference() {
  comm -23 <(sorted_cpuset "$1") <(sorted_cpuset "$2") | paste -sd, -
}

if [[ ! -f "$ENV_FILE" || ! -f "$WORKCELL_FILE" || ! -f "$TUNER_FILE" ]]; then
  echo "Required CPU-layout input is missing (docker/.env, workcell config, or IRQ tuning file)." >&2
  exit 1
fi

declare -A cpu_sets=()
for variable in FRANKA_CPUSET FRANKA_TELEOP_CPUSET HOUSEKEEPING_CPUSET; do
  value="$(read_env_value "$variable")"
  cpu_sets[$variable]="$value"
  if [[ -z "$value" ]] || ! taskset -c "$value" true >/dev/null 2>&1; then
    fail "$variable is invalid: ${value:-unset}"
    continue
  fi
  if [[ -n "${!variable:-}" && "${!variable}" != "$value" ]]; then
    fail "exported $variable=${!variable} conflicts with docker/.env=$value"
  else
    pass "$variable=$value"
  fi
done

teleop_set=${cpu_sets[FRANKA_TELEOP_CPUSET]}
housekeeping_set=${cpu_sets[HOUSEKEEPING_CPUSET]}
if [[ -n "$teleop_set" && -n "$housekeeping_set" ]]; then
  overlap="$(cpuset_intersection "$teleop_set" "$housekeeping_set")"
  if [[ -z "$overlap" ]]; then
    pass "teleop and housekeeping CPU sets are disjoint"
  else
    fail "teleop and housekeeping CPU sets overlap on: $overlap"
  fi
fi

franka_set=${cpu_sets[FRANKA_CPUSET]}
if [[ -n "$franka_set" && -n "$housekeeping_set" ]]; then
  overlap="$(cpuset_intersection "$franka_set" "$housekeeping_set")"
  if [[ -z "$overlap" ]]; then
    pass "Franka controller and housekeeping CPU sets are disjoint"
  else
    fail "Franka controller and housekeeping CPU sets overlap on: $overlap"
  fi
fi

mapfile -t controller_sets < <(
  awk -F'"' '/^[[:space:]]+controller_cpus:/ {print $2}' "$WORKCELL_FILE"
)
if ((${#controller_sets[@]} != 2)); then
  fail "expected exactly two controller_cpus entries in $WORKCELL_FILE"
else
  controller_union="${controller_sets[0]},${controller_sets[1]}"
  outside="$(cpuset_difference "$controller_union" "$teleop_set")"
  extra="$(cpuset_difference "$teleop_set" "$controller_union")"
  if [[ -z "$outside" && -z "$extra" ]]; then
    pass "franka-control cpuset exactly matches both controller CPU sets"
  else
    fail "controller/container mismatch: controller-only=${outside:-none}, container-only=${extra:-none}"
  fi

  irq_cpus_csv="$(awk -F= '$1 == "FCI_IRQ_CPUS" {gsub(/[" ]/, "", $2); print $2; exit}' "$TUNER_FILE")"
  network_device="$(awk -F= '$1 == "FCI_NETWORK_DEVICE" {gsub(/[" ]/, "", $2); print $2; exit}' "$TUNER_FILE")"
  if [[ -z "$irq_cpus_csv" || -z "$network_device" ]]; then
    fail "Thor FCI IRQ CPU or network interface is missing from $TUNER_FILE"
  else
    irq_cpus=${irq_cpus_csv//,/ }
    for irq_cpu in $irq_cpus; do
      sibling_file="/sys/devices/system/cpu/cpu${irq_cpu}/topology/thread_siblings_list"
      if [[ ! -r "$sibling_file" ]]; then
        fail "cannot read FCI IRQ CPU $irq_cpu topology"
        continue
      fi
      irq_siblings="$(<"$sibling_file")"
      controller_overlap="$(cpuset_intersection "$controller_union" "$irq_siblings")"
      housekeeping_overlap="$(cpuset_intersection "$housekeeping_set" "$irq_siblings")"
      if [[ -z "$controller_overlap" && -z "$housekeeping_overlap" ]]; then
        pass "FCI IRQ CPU $irq_cpu core ($irq_siblings) is reserved"
      else
        fail "FCI IRQ core $irq_siblings is used by controller=${controller_overlap:-none}, housekeeping=${housekeeping_overlap:-none}"
      fi
    done

    mapfile -t nic_irqs < <(
      awk -F: -v prefix="${network_device}-" \
        'index($0, prefix) {gsub(/[[:space:]]/, "", $1); print $1}' \
        /proc/interrupts
    )
    if ((${#nic_irqs[@]} == 0)); then
      fail "no live IRQ queues found for $network_device"
    else
      for irq in "${nic_irqs[@]}"; do
        affinity_file="/proc/irq/$irq/effective_affinity_list"
        [[ -r "$affinity_file" ]] || affinity_file="/proc/irq/$irq/smp_affinity_list"
        if [[ ! -r "$affinity_file" ]]; then
          fail "cannot read effective CPU affinity for $network_device IRQ $irq"
          continue
        fi
        actual_affinity="$(<"$affinity_file")"
        affinity_ok=false
        for irq_cpu in $irq_cpus; do
          [[ "$actual_affinity" == "$irq_cpu" ]] && affinity_ok=true
        done
        if [[ "$affinity_ok" != true ]]; then
          fail "$network_device IRQ $irq is assigned to CPU(s) $actual_affinity; expected one of $irq_cpus_csv"
          continue
        fi
        if [[ -n "$(cpuset_intersection "$actual_affinity" "$controller_union")" || \
              -n "$(cpuset_intersection "$actual_affinity" "$housekeeping_set")" ]]; then
          fail "$network_device IRQ $irq overlaps a controller or housekeeping CPU: $actual_affinity"
        fi
      done
      pass "$network_device has ${#nic_irqs[@]} live queues; checking their effective affinities"
    fi
  fi
fi

if ((failures != 0)); then
  echo "CPU layout check failed with $failures error(s)." >&2
  exit 1
fi
echo "CPU layout check passed. No process or hardware was started."
