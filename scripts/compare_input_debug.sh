#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

duration="30"
reference_log=""
output_dir="$project_root"
large_difference="0.05"

usage() {
  cat >&2 <<'EOF'
Usage: bash scripts/compare_input_debug.sh [--duration SECONDS] [--reference-log PATH] [--output-dir DIR] [--large-difference VALUE]

Runs both geometry sensitivity modes with identical timing, then writes JSON and text comparison reports.
Use --duration 0 to stop each run manually.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      duration="$2"
      shift 2
      ;;
    --reference-log)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      reference_log="$2"
      shift 2
      ;;
    --output-dir)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      output_dir="$2"
      shift 2
      ;;
    --large-difference)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      large_difference="$2"
      shift 2
      ;;
    *) usage; exit 2 ;;
  esac
done

if [[ ! "$duration" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "Invalid --duration: $duration" >&2
  exit 2
fi
if [[ -n "$reference_log" && ! -f "$reference_log" ]]; then
  echo "Reference log not found: $reference_log" >&2
  exit 1
fi
if [[ ! "$large_difference" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "Invalid --large-difference: $large_difference" >&2
  exit 2
fi
mkdir -p "$output_dir"

run_id="$(date +%Y%m%d_%H%M%S)"
calibrated_log="$output_dir/input_debug_calibrated_sensitivity_${run_id}.log"
default_log="$output_dir/input_debug_default_sensitivity_${run_id}.log"
json_report="$output_dir/geometry_input_comparison_${run_id}.json"
text_report="$output_dir/geometry_input_comparison_${run_id}.txt"

printf '== Geometry input comparison ==\nCalibrated run log: %s\nDefault run log: %s\nDuration: %s seconds (0 means manual stop)\n\n' \
  "$calibrated_log" "$default_log" "$duration"

bash "$project_root/scripts/debug_with_session_limits.sh" \
  --duration "$duration" --log-file "$calibrated_log"

bash "$project_root/scripts/debug_without_session_limits.sh" \
  --duration "$duration" --log-file "$default_log"

python - "$calibrated_log" "$default_log" "$reference_log" "$json_report" "$text_report" "$large_difference" <<'PY'
import json
import math
import re
import sys
from pathlib import Path

calibrated_path = Path(sys.argv[1])
default_path = Path(sys.argv[2])
reference_path = Path(sys.argv[3]) if sys.argv[3] else None
json_path = Path(sys.argv[4])
text_path = Path(sys.argv[5])
large_difference_threshold = float(sys.argv[6])

frame_re = re.compile(r"frame=(\d+)")
joint_re = re.compile(
    r"^\s*([A-Za-z]+)\s+([\-0-9.eE]+|-)\s+([\-0-9.eE]+)\s+"
    r"([\-0-9.eE]+)\s+([\-0-9.eE]+)\s+(yes|no)\s*$"
)


def parse_log(path):
    text = path.read_text(encoding="utf-8", errors="replace")
    frames = {}
    clipped = []
    stats = {"processed": 0, "sent": 0, "received": 0, "accepted": 0,
             "malformed": 0, "stale": 0}

    current_seq = None
    for line in text.splitlines():
        frame_match = frame_re.search(line)
        if frame_match:
            current_seq = int(frame_match.group(1))
            frames[current_seq] = {}
            continue

        match = joint_re.match(line)
        if current_seq is not None and match:
            joint, input_norm, mapped_q, q_range_norm, sent_q, clipped_flag = match.groups()
            parsed = {
                "input_norm": None if input_norm == "-" else float(input_norm),
                "mapped_q": float(mapped_q),
                "q_range_norm": float(q_range_norm),
                "sent_q": float(sent_q),
                "clipped": clipped_flag == "yes",
            }
            frames[current_seq][joint] = parsed
            if parsed["clipped"]:
                clipped.append({"frame": current_seq, "joint": joint, "sent_q": parsed["sent_q"]})

        udp_match = re.search(
            r"Input UDP: received=(\d+) accepted=(\d+) malformed=(\d+) stale=(\d+).*?"
            r"FK processed=(\d+) geometry_sent=(\d+)", line
        )
        if udp_match:
            stats.update({
                "received": int(udp_match.group(1)),
                "accepted": int(udp_match.group(2)),
                "malformed": int(udp_match.group(3)),
                "stale": int(udp_match.group(4)),
                "processed": int(udp_match.group(5)),
                "sent": int(udp_match.group(6)),
            })

    marker = "Resolved InputCalibration:\n"
    calibration = None
    if marker in text:
        remainder = text.split(marker, 1)[1].lstrip()
        decoder = json.JSONDecoder()
        try:
            calibration, _ = decoder.raw_decode(remainder)
        except json.JSONDecodeError:
            calibration = None

    return {"text": text, "frames": frames, "clipped": clipped, "stats": stats,
            "calibration": calibration}


def compare_frame_maps(left, right, large_difference_threshold):
    differences = []
    common_frames = sorted(set(left) & set(right))
    for seq in common_frames:
        for joint in sorted(set(left[seq]) & set(right[seq])):
            a = left[seq][joint]["sent_q"]
            b = right[seq][joint]["sent_q"]
            diff = abs(a - b)
            differences.append({
                "frame": seq,
                "joint": joint,
                "left_sent_q": a,
                "right_sent_q": b,
                "absolute_difference": diff,
                "large_difference_violation": diff > large_difference_threshold,
            })
    if not differences:
        return [], 0.0, 0.0
    abs_diffs = [item["absolute_difference"] for item in differences]
    rms = math.sqrt(sum(value * value for value in abs_diffs) / len(abs_diffs))
    return differences, max(abs_diffs), rms

calibrated = parse_log(calibrated_path)
default = parse_log(default_path)
calibration_identical = (
    calibrated["calibration"] is not None
    and calibrated["calibration"] == default["calibration"]
)

diffs, max_diff, rms_diff = compare_frame_maps(calibrated["frames"], default["frames"], float(sys.argv[6]))

report = {
    "calibrated_log": str(calibrated_path),
    "default_log": str(default_path),
    "reference_log": str(reference_path) if reference_path else None,
    "large_difference_threshold": large_difference_threshold,
    "calibrated_sensitivity": calibrated["calibration"],
    "default_sensitivity": default["calibration"],
    "calibration_values_identical": calibration_identical,
    "calibrated_stats": calibrated["stats"],
    "default_stats": default["stats"],
    "common_frame_count": len(set(calibrated["frames"] ) & set(default["frames"])),
    "maximum_sent_q_difference": max_diff,
    "rms_sent_q_difference": rms_diff,
    "large_difference_events": [item for item in diffs if item["large_difference_violation"]],
    "calibrated_unexpected_clipping": calibrated["clipped"],
    "default_unexpected_clipping": default["clipped"],
}

reference_results = None
if reference_path:
    reference = parse_log(reference_path)
    cal_ref_diffs, cal_ref_max, cal_ref_rms = compare_frame_maps(
        calibrated["frames"], reference["frames"], large_difference_threshold)
    def_ref_diffs, def_ref_max, def_ref_rms = compare_frame_maps(
        default["frames"], reference["frames"], large_difference_threshold)
    reference_results = {
        "calibrated_vs_reference": {
            "common_frame_count": len(set(calibrated["frames"]) & set(reference["frames"])),
            "maximum_sent_q_difference": cal_ref_max,
            "rms_sent_q_difference": cal_ref_rms,
            "large_difference_events": [item for item in cal_ref_diffs if item["large_difference_violation"]],
        },
        "default_vs_reference": {
            "common_frame_count": len(set(default["frames"]) & set(reference["frames"])),
            "maximum_sent_q_difference": def_ref_max,
            "rms_sent_q_difference": def_ref_rms,
            "large_difference_events": [item for item in def_ref_diffs if item["large_difference_violation"]],
        },
        "reference_clipping": reference["clipped"],
    }
    report["reference_comparison"] = reference_results

json_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")

lines = [
    "Geometry input comparison report",
    f"Calibrated log: {calibrated_path}",
    f"Default log: {default_log}",
    f"Resolved calibration values identical: {calibration_identical}",
    f"Common frame count: {report['common_frame_count']}",
    f"Maximum sent_q difference: {max_diff:.9g}",
    f"RMS sent_q difference: {rms_diff:.9g}",
    f"Calibrated clipping events: {len(calibrated['clipped'])}",
    f"Default clipping events: {len(default['clipped'])}",
    f"Large-difference threshold: {large_difference_threshold:.9g}",
    f"Calibrated/default large-difference events: {len(report['large_difference_events'])}",
]
if reference_results:
    lines.extend([
        f"Reference log: {reference_path}",
        "Calibrated vs reference: "
        f"max={reference_results['calibrated_vs_reference']['maximum_sent_q_difference']:.9g}, "
        f"rms={reference_results['calibrated_vs_reference']['rms_sent_q_difference']:.9g}",
        "Default vs reference: "
        f"max={reference_results['default_vs_reference']['maximum_sent_q_difference']:.9g}, "
        f"rms={reference_results['default_vs_reference']['rms_sent_q_difference']:.9g}",
    ])
if calibrated["clipped"]:
    lines.append("Calibrated clipping:")
    lines.extend(f"  frame={item['frame']} joint={item['joint']} sent_q={item['sent_q']}" for item in calibrated["clipped"][:20])
if default["clipped"]:
    lines.append("Default clipping:")
    lines.extend(f"  frame={item['frame']} joint={item['joint']} sent_q={item['sent_q']}" for item in default["clipped"][:20])

text_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
print("Comparison complete")
print(f"Text report: {text_path}")
print(f"JSON report: {json_path}")
PY

printf '\nComparison report: %s\n' "$text_report"
cat "$text_report"
