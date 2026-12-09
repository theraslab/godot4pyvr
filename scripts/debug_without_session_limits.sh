#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
limits_file="$project_root/session_limits.json"
backup_file=""
runner_pid=""
duration=""
log_file=""

usage() {
  cat >&2 <<'EOF'
Usage: bash scripts/debug_without_session_limits.sh [--duration SECONDS] [--log-file PATH]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      duration="$2"
      shift 2
      ;;
    --log-file)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      log_file="$2"
      shift 2
      ;;
    *) usage; exit 2 ;;
  esac
done

if [[ -n "$duration" ]] && [[ ! "$duration" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "Invalid --duration: $duration" >&2
  exit 2
fi

restore_limits() {
  if [[ -n "$backup_file" && -f "$backup_file" ]]; then
    mv "$backup_file" "$limits_file"
  fi
}
trap restore_limits EXIT

if ! command -v python >/dev/null 2>&1; then
  echo "Python was not found. Activate the pyvr environment, then rerun this script." >&2
  exit 1
fi

log_file="${log_file:-$project_root/input_debug_default_sensitivity_$(date +%Y%m%d_%H%M%S).log}"

handle_interrupt() {
  printf '\n===== INTERRUPTED: stopping default-sensitivity runner =====\n' | tee -a "$log_file"
  if [[ -n "$runner_pid" ]]; then
    kill -INT "$runner_pid" 2>/dev/null || true
    wait "$runner_pid" || true
  fi
  restore_limits
  trap - EXIT
  exit 130
}
trap handle_interrupt INT TERM

if [[ -f "$limits_file" ]]; then
  backup_file="$(mktemp "$project_root/.session_limits.XXXXXX")"
  mv "$limits_file" "$backup_file"
fi

printf 'Geometry debug run: default sensitivity (session_limits.json temporarily absent)\nStarted: %s\nPython: %s\n' \
  "$(date --iso-8601=seconds)" "$(command -v python)" >"$log_file"
python - <<'PY' >>"$log_file"
import json
from robot_control.stras.input.mapping_and_limits.input_calibration import InputCalibration
calibration = InputCalibration.defaults()
print("Resolved InputCalibration:")
print(json.dumps({
    "arm_bend_full_scale_m": dict(calibration.arm_bend_full_scale_m),
    "arm_insertion_full_scale_m": dict(calibration.arm_insertion_full_scale_m),
    "camera_full_scale_rad": dict(calibration.camera_full_scale_rad),
}, indent=2, sort_keys=True))
PY

(trap - INT TERM; exec env STRAS_INPUT_COMPARISON_DEBUG=1 python -m robot_control.stras_vr_simulator \
  --stats-interval 1) >>"$log_file" 2>&1 &
runner_pid=$!

echo "Runner output is being written to: $log_file"
if [[ -n "$duration" ]]; then
  printf 'Running default-sensitivity debug for %s seconds...\n' "$duration"
  if [[ "$duration" == "0" ]]; then
    read -r -p "Exercise the controllers, then press Enter to stop... " _ || true
  else
    python - "$duration" <<'PY'
import sys
import time
time.sleep(float(sys.argv[1]))
PY
  fi
else
  read -r -p "Exercise the controllers, then press Enter to stop... " _ || true
fi
kill -INT "$runner_pid" 2>/dev/null || true
wait "$runner_pid" || true
runner_pid=""
restore_limits
trap - EXIT INT TERM

printf 'Run complete: default sensitivity. Session limits restored. Log: %s\n' "$log_file"
