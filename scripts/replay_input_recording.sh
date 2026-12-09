#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

if [[ $# -lt 1 ]]; then
  echo "Usage: bash scripts/replay_input_recording.sh RECORDING.jsonl [SESSION_LIMITS.json] [OUTPUT_DIR]" >&2
  exit 2
fi

recording="$1"
session_limits="${2:-$project_root/session_limits.json}"
output_dir="${3:-$project_root/replay_results_$(date +%Y%m%d_%H%M%S)}"

if [[ ! -f "$recording" ]]; then
  echo "Recording not found: $recording" >&2
  exit 1
fi
mkdir -p "$output_dir"

name="$(basename "$recording")"
name="${name%.*}"

python -m robot_control.stras.input.input_recording replay \
  --recording "$recording" \
  --session-limits "$session_limits" \
  --json-output "$output_dir/${name}_comparison.json" \
  --text-output "$output_dir/${name}_comparison.txt" \
  --csv-output "$output_dir/${name}_comparison.csv"
