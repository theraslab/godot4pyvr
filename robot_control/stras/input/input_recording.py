"""Record UDP VR input sessions and replay them against calibration modes.

This module has no Godot or kinematics dependency.  It is intended for
inspecting the exact values produced by the controller-to-joint mapper.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import socket
import sys
import time
from pathlib import Path
from typing import Iterable, Iterator, Mapping

import numpy as np

from robot_control.network_constants import INPUT_PORT, LOOPBACK_HOST, MAX_UDP_PACKET_BYTES
from robot_control.stras.input.mapping_and_limits.input_calibration import InputCalibration
from robot_control.stras.input.mapping_and_limits.input_mapping import ControllerToConfiguration
from robot_control.stras.input.mapping_and_limits.joint_mapping import normalized_joints_to_q
from robot_control.stras.input.mapping_and_limits.limits import RobotLimits
from robot_control.stras.input.transport_and_validation.input_protocol import (
    PROTOCOL_VERSION,
    PacketError,
    decode_packet,
)

FORMAT_VERSION = 1


def _now_iso() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat()


def record_session(output: str | Path, host: str = LOOPBACK_HOST,
                   port: int = INPUT_PORT, duration: float = 0.0) -> dict:
    """Listen for input datagrams and append accepted payloads to JSONL."""
    if port < 1 or port > 65535:
        raise ValueError("port must be between 1 and 65535")
    if not math.isfinite(duration) or duration < 0:
        raise ValueError("duration must be a finite number greater than or equal to zero")

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.settimeout(0.1)

    started_monotonic = time.monotonic()
    received = 0
    malformed = 0
    accepted = 0
    last_seq: int | None = None

    with output.open("w", encoding="utf-8") as handle:
        handle.write(json.dumps({
            "type": "recording",
            "format_version": FORMAT_VERSION,
            "protocol_version": PROTOCOL_VERSION,
            "started_at": _now_iso(),
            "host": host,
            "port": port,
        }, sort_keys=True) + "\n")
        print(f"Recording UDP input on {host}:{port}", flush=True)
        print(f"Writing frames to {output}", flush=True)
        if duration:
            print(f"Recording for {duration:g} seconds; press Ctrl-C to stop early.", flush=True)
        else:
            print("Recording until Ctrl-C.", flush=True)

        try:
            while True:
                elapsed = time.monotonic() - started_monotonic
                if duration and elapsed >= duration:
                    break
                try:
                    data, _ = sock.recvfrom(MAX_UDP_PACKET_BYTES)
                except socket.timeout:
                    continue
                received += 1
                try:
                    message = decode_packet(data, time.monotonic())
                except PacketError:
                    malformed += 1
                    continue

                # Record every accepted packet, including restored or wrapped
                # sequences, but avoid repeating an identical sequence in place.
                if message.seq == last_seq:
                    continue
                last_seq = message.seq
                accepted += 1
                handle.write(json.dumps({
                    "type": "frame",
                    "seq": message.seq,
                    "received_offset_s": elapsed,
                    "payload": message.payload,
                }, sort_keys=True, separators=(",", ":")) + "\n")
                handle.flush()
        except KeyboardInterrupt:
            print("\nRecording interrupted.", flush=True)
        finally:
            sock.close()

        stats = {
            "type": "recording_end",
            "ended_at": _now_iso(),
            "duration_s": time.monotonic() - started_monotonic,
            "datagrams_received": received,
            "frames_recorded": accepted,
            "malformed": malformed,
        }
        handle.write(json.dumps(stats, sort_keys=True) + "\n")
    print(f"Recorded {accepted} frames ({malformed} malformed datagrams).", flush=True)
    return stats


def read_recording(path: str | Path) -> Iterator[tuple[int, Mapping[str, object], float | None]]:
    """Yield (seq, payload, received_offset_s) from a recording JSONL file."""
    path = Path(path)
    with path.open("r", encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"invalid JSON at {path}:{line_number}: {exc}") from exc
            if record.get("type") == "recording":
                if record.get("format_version") != FORMAT_VERSION:
                    raise ValueError(
                        f"unsupported recording format: {record.get('format_version')!r}")
                continue
            if record.get("type") != "frame":
                continue
            seq = record.get("seq")
            payload = record.get("payload")
            if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
                raise ValueError(f"invalid frame sequence at {path}:{line_number}")
            if not isinstance(payload, Mapping):
                raise ValueError(f"invalid frame payload at {path}:{line_number}")
            offset = record.get("received_offset_s")
            yield seq, payload, float(offset) if isinstance(offset, (int, float)) else None


def _serialize_calibration(calibration: InputCalibration) -> dict:
    return {
        "arm_bend_full_scale_m": dict(calibration.arm_bend_full_scale_m),
        "arm_insertion_full_scale_m": dict(calibration.arm_insertion_full_scale_m),
        "camera_full_scale_rad": dict(calibration.camera_full_scale_rad),
    }


def replay_recording(recording: str | Path,
                     session_limits: str | Path = "session_limits.json",
                     json_output: str | Path | None = None,
                     text_output: str | Path | None = None,
                     csv_output: str | Path | None = None) -> dict:
    """Replay one recording in calibrated and default modes without Godot."""
    limits = RobotLimits.default().virtual_cs
    calibrated = InputCalibration.from_session_file(session_limits)
    default = InputCalibration.defaults()
    calibrated_mapper = ControllerToConfiguration(limits, calibrated)
    default_mapper = ControllerToConfiguration(limits, default)

    calibrated_frames: list[dict] = []
    default_frames: list[dict] = []
    csv_rows: list[dict] = []
    frame_count = 0

    for seq, payload, offset in read_recording(recording):
        frame_count += 1
        if "joints" in payload:
            calibrated_mapped, calibrated_sent = _normalized_result(payload, limits)
            default_mapped, default_sent = calibrated_mapped.copy(), calibrated_sent.copy()
            calibrated_diagnostics = _normalized_diagnostics(payload, limits, calibrated_sent)
            default_diagnostics = calibrated_diagnostics
        else:
            calibrated_mapped, calibrated_sent = calibrated_mapper.update_with_diagnostics(payload)
            calibrated_diagnostics = calibrated_mapper.last_diagnostics
            default_mapped, default_sent = default_mapper.update_with_diagnostics(payload)
            default_diagnostics = default_mapper.last_diagnostics

        for joint_index, joint in enumerate(limits.labels):
            cm = float(calibrated_mapped[joint_index])
            cs = float(calibrated_sent[joint_index])
            dm = float(default_mapped[joint_index])
            ds = float(default_sent[joint_index])
            difference = abs(cs - ds)
            csv_rows.append({
                "frame": seq,
                "received_offset_s": "" if offset is None else f"{offset:.9f}",
                "joint": joint,
                "calibrated_mapped_q": f"{cm:.12g}",
                "calibrated_sent_q": f"{cs:.12g}",
                "default_mapped_q": f"{dm:.12g}",
                "default_sent_q": f"{ds:.12g}",
                "sent_q_absolute_difference": f"{difference:.12g}",
                "calibrated_clipped": bool(calibrated_diagnostics.get(joint, {}).get("final_limit_clipped", False)),
                "default_clipped": bool(default_diagnostics.get(joint, {}).get("final_limit_clipped", False)),
            })

        calibrated_frames.append({
            "seq": seq,
            "mapped_q": {joint: float(calibrated_mapped[i]) for i, joint in enumerate(limits.labels)},
            "sent_q": {joint: float(calibrated_sent[i]) for i, joint in enumerate(limits.labels)},
            "diagnostics": calibrated_diagnostics,
        })
        default_frames.append({
            "seq": seq,
            "mapped_q": {joint: float(default_mapped[i]) for i, joint in enumerate(limits.labels)},
            "sent_q": {joint: float(default_sent[i]) for i, joint in enumerate(limits.labels)},
            "diagnostics": default_diagnostics,
        })

    differences = [float(row["sent_q_absolute_difference"])
                   for row in csv_rows]
    report = {
        "recording": str(Path(recording).resolve()),
        "session_limits": str(Path(session_limits).resolve()),
        "format_version": FORMAT_VERSION,
        "frame_count": frame_count,
        "calibrated_sensitivity": _serialize_calibration(calibrated),
        "default_sensitivity": _serialize_calibration(default),
        "maximum_sent_q_difference": max(differences, default=0.0),
        "rms_sent_q_difference": math.sqrt(
            sum(value * value for value in differences) / len(differences)
        ) if differences else 0.0,
        "calibrated_frames": calibrated_frames,
        "default_frames": default_frames,
    }

    if json_output:
        json_path = Path(json_output)
        json_path.parent.mkdir(parents=True, exist_ok=True)
        json_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if csv_output:
        csv_path = Path(csv_output)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = [
            "frame", "received_offset_s", "joint", "calibrated_mapped_q",
            "calibrated_sent_q", "default_mapped_q", "default_sent_q",
            "sent_q_absolute_difference", "calibrated_clipped", "default_clipped",
        ]
        with csv_path.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(csv_rows)

    text_lines = [
        "Input recording comparison",
        f"Recording: {report['recording']}",
        f"Session limits: {report['session_limits']}",
        f"Frames: {frame_count}",
        f"Maximum sent_q difference: {report['maximum_sent_q_difference']:.12g}",
        f"RMS sent_q difference: {report['rms_sent_q_difference']:.12g}",
    ]
    if text_output:
        text_path = Path(text_output)
        text_path.parent.mkdir(parents=True, exist_ok=True)
        text_path.write_text("\n".join(text_lines) + "\n", encoding="utf-8")
    print("\n".join(text_lines), flush=True)
    return report


def _normalized_result(payload: Mapping[str, object], limits) -> tuple[np.ndarray, np.ndarray]:
    q = normalized_joints_to_q(payload["joints"], limits=RobotLimits.default())
    sent = np.clip(q, limits.lower, limits.upper)
    return q, sent


def _normalized_diagnostics(payload: Mapping[str, object], limits, sent_q: np.ndarray) -> dict:
    mapped_q = normalized_joints_to_q(payload["joints"], limits=RobotLimits.default())
    return {
        joint: {
            "driver": "normalized-joints-input",
            "mapped_q": float(mapped_q[index]),
            "sent_q": float(sent_q[index]),
            "final_limit_clipped": bool(not math.isclose(float(mapped_q[index]), float(sent_q[index]), abs_tol=1e-12)),
        }
        for index, joint in enumerate(limits.labels)
    }


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Record and replay STRAS VR input values without Godot.")
    subparsers = parser.add_subparsers(dest="command", required=True)

    record = subparsers.add_parser("record", help="record a live UDP input session")
    record.add_argument("--output", required=True)
    record.add_argument("--host", default=LOOPBACK_HOST)
    record.add_argument("--port", type=int, default=INPUT_PORT)
    record.add_argument("--duration", type=float, default=0.0,
                        help="seconds; 0 records until Ctrl-C")

    replay = subparsers.add_parser("replay", help="compare one recording in both calibration modes")
    replay.add_argument("--recording", required=True)
    replay.add_argument("--session-limits", default="session_limits.json")
    replay.add_argument("--json-output")
    replay.add_argument("--text-output")
    replay.add_argument("--csv-output")

    return parser


def main(argv: Iterable[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    try:
        if args.command == "record":
            record_session(args.output, args.host, args.port, args.duration)
        else:
            replay_recording(
                args.recording,
                args.session_limits,
                args.json_output,
                args.text_output,
                args.csv_output,
            )
        return 0
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
