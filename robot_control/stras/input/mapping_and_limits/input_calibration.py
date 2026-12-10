"""Session-derived input sensitivity calibration for VR-to-STRAS mapping."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from .mapping_math import (
    ARM_BEND_FULL_SCALE_M,
    ARM_INSERTION_FULL_SCALE_M,
    HEAD_BEND_FULL_SCALE_RAD,
    YAW_FULL_SCALE_RAD,
)

_MIN_SCALE_RATIO = 1.0 / 3.0
_MAX_SCALE_RATIO = 3.0
_CALIBRATION_FIELDS = {
    "BR": ("max_distance_m", "arm_bend_full_scale_m", ARM_BEND_FULL_SCALE_M),
    "BL": ("max_distance_m", "arm_bend_full_scale_m", ARM_BEND_FULL_SCALE_M),
    "TR": ("max_abs_offset_m", "arm_insertion_full_scale_m", ARM_INSERTION_FULL_SCALE_M),
    "TL": ("max_abs_offset_m", "arm_insertion_full_scale_m", ARM_INSERTION_FULL_SCALE_M),
    "EBH": ("max_abs_delta_rad", "camera_full_scale_rad", HEAD_BEND_FULL_SCALE_RAD),
    "EBV": ("max_abs_delta_rad", "camera_full_scale_rad", HEAD_BEND_FULL_SCALE_RAD),
    "ER": ("max_abs_delta_rad", "camera_full_scale_rad", YAW_FULL_SCALE_RAD),
}


@dataclass(frozen=True)
class InputCalibration:
    """Full-scale input excursions; joint bounds remain defined by the model.

    Session values in ``input_ranges`` are used to replace these defaults only
    within a bounded 1/3x-to-3x interval. They control sensitivity and never
    change the virtual joint limits supplied to the mapper.
    """

    arm_bend_full_scale_m: Mapping[str, float]
    arm_insertion_full_scale_m: Mapping[str, float]
    camera_full_scale_rad: Mapping[str, float]

    @classmethod
    def defaults(cls) -> InputCalibration:
        return cls(
            arm_bend_full_scale_m={"BR": ARM_BEND_FULL_SCALE_M, "BL": ARM_BEND_FULL_SCALE_M},
            arm_insertion_full_scale_m={
                "TR": ARM_INSERTION_FULL_SCALE_M,
                "TL": ARM_INSERTION_FULL_SCALE_M,
            },
            camera_full_scale_rad={
                "EBH": HEAD_BEND_FULL_SCALE_RAD,
                "EBV": HEAD_BEND_FULL_SCALE_RAD,
                "ER": YAW_FULL_SCALE_RAD,
            },
        )

    @classmethod
    def from_session_file(cls, path: str | Path) -> InputCalibration:
        """Load input ranges from a calibration file; legacy files use defaults."""
        target = Path(path)
        if not target.is_absolute():
            target = (Path.cwd() / target).resolve()
        if not target.is_file():
            return cls.defaults()

        with target.open("r", encoding="utf-8") as handle:
            payload = json.load(handle)
        if not isinstance(payload, Mapping):
            raise ValueError(f"session calibration file must contain a JSON object: {target}")

        ranges = payload.get("input_ranges", {})
        if not isinstance(ranges, Mapping):
            raise ValueError(f"'input_ranges' must be an object in {target}")

        defaults = cls.defaults()
        calibrated = {
            "arm_bend_full_scale_m": dict(defaults.arm_bend_full_scale_m),
            "arm_insertion_full_scale_m": dict(defaults.arm_insertion_full_scale_m),
            "camera_full_scale_rad": dict(defaults.camera_full_scale_rad),
        }
        for joint, (field, scale_group, default_scale) in _CALIBRATION_FIELDS.items():
            joint_ranges = ranges.get(joint)
            if not isinstance(joint_ranges, Mapping):
                continue
            observed = joint_ranges.get(field)
            if isinstance(observed, bool) or not isinstance(observed, (int, float)):
                continue
            observed = float(observed)
            if not math.isfinite(observed) or observed <= 0.0:
                continue
            calibrated_scale = min(
                default_scale * _MAX_SCALE_RATIO,
                max(default_scale * _MIN_SCALE_RATIO, observed),
            )
            calibrated[scale_group][joint] = calibrated_scale

        return cls(**calibrated)
