"""Compose camera and hand mapping into a clamped STRAS configuration."""
from __future__ import annotations

from typing import Mapping

import numpy as np

from ...simulation.constants import QP_ORDER
from .input_calibration import InputCalibration
from .limits import JointLimits
from .arm_input_mapping import ArmInputMapper
from .camera_input_mapping import CameraInputMapper
from .mapping_math import (
    ARM_BEND_FULL_SCALE_M,
    ARM_INSERTION_FULL_SCALE_M,
    ARM_INSERTION_HOME_MM,
    ARM_INSERTION_TRAVEL_MM,
    CAMERA_POSITION_FULL_SCALE_M,
    DEADZONE_M,
    HEAD_BEND_FULL_SCALE_RAD,
    YAW_FULL_SCALE_RAD,
)

__all__ = [
    "ARM_BEND_FULL_SCALE_M",
    "ARM_INSERTION_FULL_SCALE_M",
    "ARM_INSERTION_HOME_MM",
    "ARM_INSERTION_TRAVEL_MM",
    "CAMERA_POSITION_FULL_SCALE_M",
    "ControllerToConfiguration",
    "DEADZONE_M",
    "HEAD_BEND_FULL_SCALE_RAD",
    "YAW_FULL_SCALE_RAD",
]


class ControllerToConfiguration:
    """Convert global pose deltas from a captured neutral frame into q.

    The mapping is absolute, not velocity-integrated: each connected hand and
    the camera capture a neutral pose on their first frame. The hands' lateral
    and vertical offsets jointly determine bend magnitude and direction. The
    5 mm radial deadzone and 15 cm default bend full scale are rescaled by
    session calibration before live input is mapped to fixed joint bounds.
    Arm insertion starts at a 50 mm visible home pose with 20 mm of symmetric
    travel on a 25 cm default hand-motion full scale, which may likewise be
    bounded by session calibration. Head translation is ignored; looking
    left/right and up/down bends the endoscope, while head roll controls roll.
    Combined bend is capped at
    90 degrees so the endoscope stays forward-facing; insertion stays fixed.
    """

    def __init__(
        self, limits: JointLimits, calibration: InputCalibration | None = None,
    ):
        if tuple(limits.labels) != QP_ORDER:
            raise ValueError(f"limits must use QP order {QP_ORDER}")
        self._limits = limits
        self._calibration = calibration or InputCalibration.defaults()
        self._arm_mapper = ArmInputMapper(limits, self._calibration)
        self._camera_mapper = CameraInputMapper(limits, self._calibration)
        self._menu_button_pressed = False
        self._recenter_count = 0
        self._last_diagnostics: dict[str, dict[str, float | bool | str]] = {}

    @property
    def recenter_count(self) -> int:
        return self._recenter_count

    @property
    def last_diagnostics(self) -> dict[str, dict[str, float | bool | str]]:
        return {joint: details.copy() for joint, details in self._last_diagnostics.items()}

    @property
    def hud_ranges(self) -> dict[str, tuple[float, float, float]]:
        """Reachable arm q ranges and neutral points used by the teleop HUD."""
        return self._arm_mapper.hud_ranges

    def recenter(self, payload: Mapping) -> None:
        """Set both controllers and the head to their current poses as neutral."""
        if not isinstance(payload, Mapping):
            raise ValueError("input payload must be an object")
        self._arm_mapper.recenter(payload)
        camera = payload.get("camera", {})
        self._camera_mapper.recenter(camera)

    def reset(self) -> None:
        """Clear all captured neutral poses."""
        self._arm_mapper.reset()
        self._camera_mapper.reset()

    def update(self, payload: Mapping) -> np.ndarray:
        """Return a fresh, finite q vector in the project's QP order."""
        return self.update_with_diagnostics(payload)[1]

    def update_with_diagnostics(
        self, payload: Mapping,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return the mapped q before and after the final joint-limit clip."""
        if not isinstance(payload, Mapping):
            raise ValueError("input payload must be an object")

        menu_pressed = False
        for hand in ("left", "right"):
            state = payload.get(hand)
            if isinstance(state, Mapping):
                buttons = state.get("buttons")
                if isinstance(buttons, Mapping):
                    menu_pressed = menu_pressed or bool(buttons.get("menu_button", False))
        if menu_pressed and not self._menu_button_pressed:
            self.recenter(payload)
            self._recenter_count += 1
        self._menu_button_pressed = menu_pressed

        camera_values = self._camera_mapper.update(payload.get("camera", {}))
        arm_values = self._arm_mapper.update(
            payload, camera_yaw=self._camera_mapper.neutral_yaw)
        values = {label: 0.0 for label in QP_ORDER}
        values.update(arm_values)
        values.update(camera_values)
        mapped_q = np.array([values[joint] for joint in QP_ORDER], dtype=np.float64)
        sent_q = np.clip(mapped_q, self._limits.lower, self._limits.upper)
        diagnostics = self._arm_mapper.diagnostics
        diagnostics.update(self._camera_mapper.diagnostics)
        for index, joint in enumerate(QP_ORDER):
            details = diagnostics.setdefault(joint, {"driver": "no-active-mapper"})
            details.update({
                "mapped_q": float(mapped_q[index]),
                "configured_lower": float(self._limits.lower[index]),
                "configured_upper": float(self._limits.upper[index]),
                "sent_q": float(sent_q[index]),
                "final_limit_clipped": bool(mapped_q[index] != sent_q[index]),
            })
        self._last_diagnostics = diagnostics
        return mapped_q, sent_q