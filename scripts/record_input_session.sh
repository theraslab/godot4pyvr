#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

if ! command -v python >/dev/null 2>&1; then
  echo "Python was not found. Activate the pyvr environment, then rerun this script." >&2
  exit 1
fi

output="${1:-$project_root/input_recording_$(date +%Y%m%d_%H%M%S).jsonl}"
duration="${2:-0}"

python -m robot_control.stras.input.input_recording record \
  --output "$output" --duration "$duration"
