"""Map head orientation to endoscope bending without mapping head translation."""
from __future__ import annotations

import math
from typing import Mapping

from ...simulation.constants import QP_ORDER
from .input_calibration import InputCalibration
from .limits import JointLimits
from .mapping_math import (
    read_vector,
    scaled_offset,
)


class CameraInputMapper:
    """Map head look direction to fixed endoscope limits with calibrated sensitivity.

    Session calibration changes the angular full-scale values, not EBH/EBV/ER
    joint bounds. Endoscope insertion remains fixed.
    """

    def __init__(self, limits: JointLimits, calibration: InputCalibration | None = None):
        self._limits = limits
        self._calibration = calibration or InputCalibration.defaults()
        self._neutral_angles: tuple[float, float, float] | None = None
        self._diagnostics: dict[str, dict[str, float | bool | str]] = {}

    @property
    def diagnostics(self) -> dict[str, dict[str, float | bool | str]]:
        return {joint: details.copy() for joint, details in self._diagnostics.items()}

    @property
    def neutral_yaw(self) -> float:
        if self._neutral_angles is None:
            raise RuntimeError("camera neutral pose has not been captured")
        return self._neutral_angles[1]

    @staticmethod
    def _read_pose(camera: Mapping) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        if not isinstance(camera, Mapping):
            raise ValueError("camera must be an object")
        if "position" not in camera:
            raise ValueError("camera.position is required")
        if "yaw" not in camera:
            raise ValueError("camera.yaw is required")
        position = read_vector(camera["position"], ("x", "y", "z"),
                               "camera.position")
        angles = []
        for axis in ("pitch", "yaw", "roll"):
            angle = camera.get(axis, 0.0)
            if isinstance(angle, bool) or not isinstance(angle, (int, float)):
                raise ValueError(f"camera.{axis} must be a finite number")
            angle = float(angle)
            if not math.isfinite(angle):
                raise ValueError(f"camera.{axis} must be a finite number")
            angles.append(angle)
        return position, (angles[0], angles[1], angles[2])

    def reset(self) -> None:
        """Clear the captured neutral pose; the next update captures a new one."""
        self._neutral_angles = None

    def recenter(self, camera: Mapping) -> None:
        """Capture the current head orientation as neutral; ignore its position."""
        _, self._neutral_angles = self._read_pose(camera)

    def update(self, camera: Mapping) -> dict[str, float]:
        _, angles = self._read_pose(camera)
        if self._neutral_angles is None:
            self._neutral_angles = angles

        pitch_delta, yaw_delta, roll_delta = (
            (current - neutral + math.pi) % (2.0 * math.pi) - math.pi
            for current, neutral in zip(angles, self._neutral_angles)
        )
        values: dict[str, float] = {"EBH": 0.0, "EBV": 0.0, "ER": 0.0, "ET": 0.0}
        diagnostics: dict[str, dict[str, float | bool | str]] = {
            "ET": {"driver": "fixed-endoscope-insertion", "mapped_q": 0.0},
        }
        for joint, delta in (
            # Godot's positive yaw turns the view left, while positive EBH
            # bends the model right; invert yaw to keep movement intuitive.
            ("EBH", -yaw_delta),
            ("EBV", pitch_delta),
            ("ER", roll_delta),
        ):
            index = QP_ORDER.index(joint)
            lower = float(self._limits.lower[index])
            upper = float(self._limits.upper[index])
            calibrated_full_scale = self._calibration.camera_full_scale_rad[joint]
            ratio_raw = delta / calibrated_full_scale
            ratio_used = max(-1.0, min(1.0, ratio_raw))
            values[joint] = scaled_offset(
                delta, calibrated_full_scale,
                lower,
                upper)
            diagnostics[joint] = {
                "driver": f"head-{joint.lower()}-angle-delta-rad",
                "delta_rad": delta,
                "full_scale_rad": calibrated_full_scale,
                "scale_ratio_raw": ratio_raw,
                "scale_ratio_used": ratio_used,
                "saturated": abs(ratio_raw) > 1.0,
                "configured_lower": lower,
                "configured_upper": upper,
                "mapped_q_before_combined_cap": values[joint],
            }

        # EBH and EBV bend in perpendicular planes. Limit their combined
        # curvature to one joint's maximum so diagonal head poses cannot exceed
        # a 90-degree endoscope bend and point the camera back out of the tube.
        bend_norm = math.hypot(values["EBH"], values["EBV"])
        bend_limit = min(
            abs(float(self._limits.lower[QP_ORDER.index("EBH")])),
            float(self._limits.upper[QP_ORDER.index("EBH")]),
            abs(float(self._limits.lower[QP_ORDER.index("EBV")])),
            float(self._limits.upper[QP_ORDER.index("EBV")]),
        )
        if bend_norm > bend_limit:
            scale = bend_limit / bend_norm
            values["EBH"] *= scale
            values["EBV"] *= scale
            diagnostics["EBH"]["combined_bend_cap"] = True
            diagnostics["EBV"]["combined_bend_cap"] = True
            diagnostics["EBH"]["combined_cap_scale"] = scale
            diagnostics["EBV"]["combined_cap_scale"] = scale
        else:
            diagnostics["EBH"]["combined_bend_cap"] = False
            diagnostics["EBV"]["combined_bend_cap"] = False
            diagnostics["EBH"]["combined_cap_scale"] = 1.0
            diagnostics["EBV"]["combined_cap_scale"] = 1.0
        for joint in ("EBH", "EBV", "ER", "ET"):
            diagnostics[joint]["mapped_q"] = values[joint]
        self._diagnostics = diagnostics
        return values