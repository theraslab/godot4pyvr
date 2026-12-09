"""Record raw input excursions during calibration.

Raw input ranges calibrate controller sensitivity; they never replace the
model's fixed joint bounds.
"""
from __future__ import annotations

import json
from pathlib import Path
from statistics import median
from typing import Mapping, Sequence

import numpy as np

from ...simulation.constants import QP_ORDER

__all__ = ["SessionLimitRecorder"]


class SessionLimitRecorder:
    """Track maximum raw input excursions for VR-to-STRAS sensitivity calibration.

    Example:
        recorder = SessionLimitRecorder()
        recorder.update(q_vector)
        recorder.update({"BR": 0.10, "RR": 0.20, ...})
        recorder.save("session_limits.json")
    """

    def __init__(
        self,
        labels: Sequence[str] = QP_ORDER,
        output_path: str | Path = "session_limits.json",
    ) -> None:
        self.labels = tuple(labels)
        self.output_path = Path(output_path)
        self._input_ranges: dict[str, dict[str, float]] = {}

    def _as_array(self, q: Mapping[str, float] | Sequence[float] | np.ndarray) -> np.ndarray:
        if isinstance(q, Mapping):
            values = [float(q.get(label, 0.0)) for label in self.labels]
            return np.asarray(values, dtype=np.float64)

        arr = np.asarray(q, dtype=np.float64)
        if arr.shape != (len(self.labels),):
            raise ValueError(
                f"expected q shape {(len(self.labels),)}, got {arr.shape}"
            )
        return arr

    def update(
        self,
        q: Mapping[str, float] | Sequence[float] | np.ndarray,
        diagnostics: Mapping[str, Mapping[str, object]] | None = None,
    ) -> dict[str, dict[str, float]]:
        """Update optional raw input calibration ranges."""
        self._as_array(q)
        self._update_input_ranges(diagnostics)
        return self.snapshot()

    def _update_input_ranges(
        self, diagnostics: Mapping[str, Mapping[str, object]] | None,
    ) -> None:
        if not isinstance(diagnostics, Mapping):
            return

        fields = {
            "BR": ("distance_m", "max_distance_m", True),
            "BL": ("distance_m", "max_distance_m", True),
            "TR": ("offset_m", "max_abs_offset_m", False),
            "TL": ("offset_m", "max_abs_offset_m", False),
            "EBH": ("delta_rad", "max_abs_delta_rad", False),
            "EBV": ("delta_rad", "max_abs_delta_rad", False),
            "ER": ("delta_rad", "max_abs_delta_rad", False),
        }
        for joint, (source_field, target_field, nonnegative) in fields.items():
            details = diagnostics.get(joint)
            if not isinstance(details, Mapping):
                continue
            value = details.get(source_field)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                continue
            magnitude = float(value) if nonnegative else abs(float(value))
            if not np.isfinite(magnitude) or magnitude <= 0.0:
                continue
            current = self._input_ranges.setdefault(joint, {}).get(target_field, 0.0)
            self._input_ranges[joint][target_field] = max(current, magnitude)

    def snapshot(self) -> dict[str, dict[str, float]]:
        """Return the raw input ranges used for sensitivity calibration."""
        if self._input_ranges:
            return {
                "input_ranges": {
                    joint: values.copy() for joint, values in self._input_ranges.items()
                }
            }
        return {}

    def save(self, path: str | Path | None = None) -> Path:
        """Write the current input ranges to JSON."""
        target = Path(path) if path is not None else self.output_path
        target.parent.mkdir(parents=True, exist_ok=True)

        payload = self.snapshot()
        with target.open("w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, sort_keys=True)

        return target

    def append_to_history(self, history_path: str | Path) -> Path:
        """Append the current input ranges to a JSONL history file."""
        if not self._input_ranges:
            return Path(history_path)

        target = Path(history_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(self.snapshot(), sort_keys=True) + "\n")
        return target

    @staticmethod
    def load_session_history(path: str | Path) -> list[dict[str, dict[str, float]]]:
        """Load all saved session snapshots from a JSONL history file."""
        target = Path(path)
        if not target.exists():
            return []

        sessions: list[dict[str, dict[str, float]]] = []
        with target.open("r", encoding="utf-8") as handle:
            for line in handle:
                payload = line.strip()
                if not payload:
                    continue
                sessions.append(json.loads(payload))
        return sessions

    @staticmethod
    def aggregate_sessions(
        sessions: Sequence[Mapping[str, Mapping[str, float]]],
        method: str = "median",
    ) -> dict[str, dict[str, float]]:
        """Aggregate recorded input-range observations across sessions."""
        if not sessions:
            return {}

        joints = sorted({
            joint
            for session in sessions
            if isinstance(session.get("input_ranges", {}), Mapping)
            for joint in session.get("input_ranges", {})
        })
        input_ranges: dict[str, dict[str, float]] = {}
        for joint in joints:
            joint_sessions = [
                session.get("input_ranges", {}).get(joint, {})
                for session in sessions
                if isinstance(session.get("input_ranges", {}), Mapping)
            ]
            fields = sorted({
                field
                for values in joint_sessions
                if isinstance(values, Mapping)
                for field in values
            })
            aggregated_fields: dict[str, float] = {}
            for field in fields:
                values = [
                    float(item[field])
                    for item in joint_sessions
                    if isinstance(item, Mapping)
                    and isinstance(item.get(field), (int, float))
                    and not isinstance(item.get(field), bool)
                ]
                if not values:
                    continue
                if method == "median":
                    aggregated_fields[field] = float(median(values))
                elif method == "mean":
                    aggregated_fields[field] = float(np.mean(values))
                else:
                    raise ValueError(f"Unsupported aggregation method: {method!r}")
            if aggregated_fields:
                input_ranges[joint] = aggregated_fields

        if input_ranges:
            return {"input_ranges": input_ranges}
        return {}

    def save_aggregated_history(
        self,
        history_path: str | Path,
        output_path: str | Path | None = None,
        method: str = "median",
    ) -> dict[str, dict[str, float]]:
        """Build final input ranges from all sessions in a JSONL history file."""
        sessions = self.load_session_history(history_path)
        if not sessions:
            return self.snapshot()

        aggregated = self.aggregate_sessions(sessions, method=method)
        target = Path(output_path) if output_path is not None else self.output_path
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("w", encoding="utf-8") as handle:
            json.dump(aggregated, handle, indent=2, sort_keys=True)
        return aggregated

    def reset(self) -> None:
        """Clear all recorded input ranges."""
        self._input_ranges = {}


def record_session_limits(
    q_stream,
    output_path: str | Path = "session_limits.json",
    labels: Sequence[str] = QP_ORDER,
    history_path: str | Path | None = None,
    method: str = "median",
) -> dict[str, dict[str, float]]:
    """Record input ranges from a stream of q samples.

    Parameters
    ----------
    q_stream:
        Iterable of q values or dictionaries, one sample per update.
    output_path:
        File path used for the JSON export.
    labels:
        Joint order used to interpret the q vectors.
    history_path:
        Optional JSONL file used to accumulate multiple sessions.
    method:
        Aggregation strategy for multiple sessions: "median" or "mean".
    """
    recorder = SessionLimitRecorder(labels=labels, output_path=output_path)
    for sample in q_stream:
        recorder.update(sample)

    if history_path is not None:
        recorder.append_to_history(history_path)
        return recorder.save_aggregated_history(history_path, output_path=output_path, method=method)

    recorder.save()
    return recorder.snapshot()
