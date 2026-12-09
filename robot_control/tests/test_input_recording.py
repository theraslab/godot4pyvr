import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from robot_control.stras.input.input_recording import replay_recording


def controller(position, connected=True):
    return {
        "connected": connected,
        "position": {"x": position[0], "y": position[1], "z": position[2]},
        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    }


def payload(left=(0.0, 0.0, 0.0), right=(0.0, 0.0, 0.0), pitch=0.0, yaw=0.0):
    return {
        "left": controller(left),
        "right": controller(right),
        "camera": {
            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
            "pitch": pitch,
            "yaw": yaw,
            "roll": 0.0,
        },
    }


def test_replay_recording_compares_calibrated_and_default(tmp_path):
    recording = tmp_path / "session.jsonl"
    recording.write_text(
        json.dumps({"type": "recording", "format_version": 1}) + "\n"
        + json.dumps({"type": "frame", "seq": 1, "received_offset_s": 0.0,
                      "payload": payload()}) + "\n"
        + json.dumps({"type": "frame", "seq": 2, "received_offset_s": 0.1,
                      "payload": payload(right=(0.1, 0.05, 0.1), yaw=0.2)}) + "\n",
        encoding="utf-8",
    )

    limits = tmp_path / "limits.json"
    limits.write_text(json.dumps({
        "input_ranges": {
            "BR": {"max_distance_m": 0.1},
            "BL": {"max_distance_m": 0.1},
        }
    }), encoding="utf-8")

    json_output = tmp_path / "comparison.json"
    text_output = tmp_path / "comparison.txt"
    csv_output = tmp_path / "comparison.csv"

    report = replay_recording(recording, limits, json_output, text_output, csv_output)

    assert report["frame_count"] == 2
    assert report["maximum_sent_q_difference"] >= 0.0
    assert json_output.is_file()
    assert text_output.is_file()
    assert csv_output.is_file()
    assert len(report["calibrated_frames"]) == 2


def test_replay_accepts_normalized_joint_frames(tmp_path):
    from robot_control.stras.simulation.constants import QP_ORDER

    recording = tmp_path / "normalized.jsonl"
    values = {joint: 0.5 for joint in QP_ORDER}
    recording.write_text(
        json.dumps({"type": "recording", "format_version": 1}) + "\n"
        + json.dumps({"type": "frame", "seq": 7, "payload": {"joints": values}}) + "\n",
        encoding="utf-8",
    )

    report = replay_recording(recording, tmp_path / "missing.json")

    assert report["frame_count"] == 1
    assert report["maximum_sent_q_difference"] == 0.0
