"""Map controller hand poses to the six arm joints."""
from __future__ import annotations

import math
from typing import Mapping

from ...simulation.constants import QP_ORDER
from .input_calibration import InputCalibration
from .limits import JointLimits
from .mapping_math import (
    ARM_INSERTION_HOME_MM,
    ARM_INSERTION_TRAVEL_MM,
    DEADZONE_M,
    WRIST_DEADZONE_RAD,
    map_bend,
    read_vector,
    read_quaternion,
    signed_twist_angle,
    wrap_angle,
)

HAND_ROLL_AXIS = (0.0, 0.0, -1.0)  # OpenXR controller-local forward axis.
HAND_ROLL_GAIN = 1.0  # Equal radians of wrist twist produce equal RR/RL change.


class ArmInputMapper:
    """Track neutral hand poses and map calibrated offsets to arm joint values.

    Session calibration changes the bend and insertion full-scale values.
    These scales control sensitivity only; output is always represented within
    the fixed JointLimits passed to this mapper.
    """

    def __init__(self, limits: JointLimits, calibration: InputCalibration | None = None):
        self._limits = limits
        self._calibration = calibration or InputCalibration.defaults()
        self._hand_neutral: dict[str, tuple[float, float, float] | None] = {
            "left": None,
            "right": None,
        }
        self._hand_neutral_orientation: dict[
            str, tuple[float, float, float, float] | None
        ] = {"left": None, "right": None}
        self._bend_branch: dict[str, int | None] = {"left": None, "right": None}
        self._diagnostics: dict[str, dict[str, float | bool | str]] = {}

    @property
    def diagnostics(self) -> dict[str, dict[str, float | bool | str]]:
        return {joint: details.copy() for joint, details in self._diagnostics.items()}

    @property
    def hud_ranges(self) -> dict[str, tuple[float, float, float]]:
        """Return reachable q ranges and neutral q for the arm HUD joints."""
        ranges: dict[str, tuple[float, float, float]] = {}
        for joint in ("BL", "RL", "BR", "RR"):
            index = QP_ORDER.index(joint)
            ranges[joint] = (
                float(self._limits.lower[index]),
                float(self._limits.upper[index]),
                0.0,
            )
        for joint in ("TL", "TR"):
            index = QP_ORDER.index(joint)
            home, travel = self._insertion_home_and_travel(index)
            ranges[joint] = (home - travel, home + travel, home)
        return ranges

    def _insertion_home_and_travel(self, index: int) -> tuple[float, float]:
        insertion_min = max(0.0, float(self._limits.lower[index]))
        insertion_max = float(self._limits.upper[index])
        insertion_home = min(max(ARM_INSERTION_HOME_MM, insertion_min), insertion_max)
        insertion_travel = min(
            ARM_INSERTION_TRAVEL_MM,
            insertion_home - insertion_min,
            insertion_max - insertion_home,
        )
        return insertion_home, insertion_travel

    def update(self, payload: Mapping, camera_yaw: float) -> dict[str, float]:
        if (isinstance(camera_yaw, bool)
                or not isinstance(camera_yaw, (int, float))):
            raise ValueError("camera_yaw must be a finite number")
        try:
            camera_yaw = float(camera_yaw)
        except OverflowError as error:
            raise ValueError("camera_yaw must be a finite number") from error
        if not math.isfinite(camera_yaw):
            raise ValueError("camera_yaw must be a finite number")
        if not isinstance(payload, Mapping):
            raise ValueError("input payload must be an object")

        values: dict[str, float] = {}
        diagnostics: dict[str, dict[str, float | bool | str]] = {}
        pending_neutral = self._hand_neutral.copy()
        pending_neutral_orientation = self._hand_neutral_orientation.copy()
        pending_branch = self._bend_branch.copy()
        hand_joints = {
            "right": ("BR", "RR", "TR"),
            "left": ("BL", "RL", "TL"),
        }
        right_x = math.cos(camera_yaw)
        right_z = -math.sin(camera_yaw)
        forward_x = -math.sin(camera_yaw)
        forward_z = -math.cos(camera_yaw)
        for hand, joints in hand_joints.items():
            state = payload.get(hand)
            if not isinstance(state, Mapping):
                raise ValueError(f"missing or invalid '{hand}' controller")
            if not state.get("connected", False):
                pending_neutral[hand] = None
                pending_neutral_orientation[hand] = None
                pending_branch[hand] = None
                for joint in joints:
                    diagnostics[joint] = {"driver": "controller-disconnected"}
                continue
            position = read_vector(state.get("position"), ("x", "y", "z"),
                                   f"{hand}.position")
            orientation = None
            if "orientation" in state:
                orientation = read_quaternion(
                    state.get("orientation"), f"{hand}.orientation")
            neutral = pending_neutral[hand]
            if neutral is None:
                pending_neutral[hand] = position
                neutral = position
            neutral_orientation = pending_neutral_orientation[hand]
            if orientation is not None and neutral_orientation is None:
                pending_neutral_orientation[hand] = orientation
                neutral_orientation = orientation

            # Godot's +Y is up, while the calibrated OpenCV view's +Y is down.
            dx = position[0] - neutral[0]
            dz = position[2] - neutral[2]
            horizontal = dx * right_x + dz * right_z
            vertical = neutral[1] - position[1]
            bend_index = QP_ORDER.index(joints[0])
            bend_full_scale = self._calibration.arm_bend_full_scale_m[joints[0]]
            bend_distance = math.hypot(horizontal, vertical)
            bend_ratio_raw = ((bend_distance - DEADZONE_M)
                              / (bend_full_scale - DEADZONE_M))
            bend_ratio = min(1.0, max(0.0, bend_ratio_raw))
            roll = 0.0
            if bend_distance < DEADZONE_M:
                bend = 0.0
                rotation = 0.0
                pending_branch[hand] = None
            else:
                bend, rotation = map_bend(
                    horizontal, vertical, bend_full_scale,
                    float(self._limits.lower[bend_index]),
                    float(self._limits.upper[bend_index]),
                    previous_branch=pending_branch[hand])
            if bend != 0.0:
                pending_branch[hand] = 1 if bend > 0.0 else -1
            if orientation is not None and neutral_orientation is not None:
                roll = HAND_ROLL_GAIN * signed_twist_angle(
                    neutral_orientation, orientation, HAND_ROLL_AXIS)
                if abs(roll) < WRIST_DEADZONE_RAD:
                    roll = 0.0
            values[joints[0]] = bend
            mapped_rotation = wrap_angle(rotation + roll)
            values[joints[1]] = mapped_rotation
            diagnostics[joints[0]] = {
                "driver": "hand-bend-offset-m",
                "horizontal_m": horizontal,
                "vertical_m": vertical,
                "distance_m": bend_distance,
                "full_scale_m": bend_full_scale,
                "scale_ratio_raw": bend_ratio_raw,
                "scale_ratio_used": bend_ratio,
                "deadzone_active": bend_distance < DEADZONE_M,
                "saturated": bend_ratio_raw > 1.0,
                "mapped_q": bend,
            }
            diagnostics[joints[1]] = {
                "driver": "hand-bend-plane-plus-wrist-roll-rad",
                "bend_plane_rad": rotation,
                "wrist_roll_rad": roll,
                "wrapped_q": mapped_rotation,
            }

            # Away from the torso extends the instrument along the initial view axis.
            insertion_index = QP_ORDER.index(joints[2])
            insertion_offset = dx * forward_x + dz * forward_z
            insertion_home, insertion_travel = self._insertion_home_and_travel(
                insertion_index)
            insertion_full_scale = self._calibration.arm_insertion_full_scale_m[joints[2]]
            insertion_ratio_raw = insertion_offset / insertion_full_scale
            insertion_ratio = max(-1.0, min(1.0, insertion_ratio_raw))
            values[joints[2]] = insertion_home + insertion_ratio * insertion_travel
            diagnostics[joints[2]] = {
                "driver": "hand-insertion-offset-m",
                "offset_m": insertion_offset,
                "full_scale_m": insertion_full_scale,
                "scale_ratio_raw": insertion_ratio_raw,
                "scale_ratio_used": insertion_ratio,
                "saturated": abs(insertion_ratio_raw) > 1.0,
                "home_mm": insertion_home,
                "travel_mm": insertion_travel,
                "mapped_q": values[joints[2]],
            }
        self._hand_neutral.update(pending_neutral)
        self._hand_neutral_orientation.update(pending_neutral_orientation)
        self._bend_branch.update(pending_branch)
        self._diagnostics = diagnostics
        return values

    def reset(self) -> None:
        """Clear all captured hand poses; the next update captures new ones."""
        self._hand_neutral = {"left": None, "right": None}
        self._hand_neutral_orientation = {"left": None, "right": None}
        self._bend_branch = {"left": None, "right": None}

    def recenter(self, payload: Mapping) -> None:
        """Capture the current pose of every connected hand as neutral."""
        if not isinstance(payload, Mapping):
            raise ValueError("input payload must be an object")
        for hand in ("left", "right"):
            state = payload.get(hand)
            if not isinstance(state, Mapping):
                raise ValueError(f"missing or invalid '{hand}' controller")
            if not state.get("connected", False):
                self._hand_neutral[hand] = None
                self._hand_neutral_orientation[hand] = None
                self._bend_branch[hand] = None
                continue
            position = read_vector(
                state.get("position"), ("x", "y", "z"), f"{hand}.position")
            self._hand_neutral[hand] = position
            self._bend_branch[hand] = None
            if "orientation" in state:
                self._hand_neutral_orientation[hand] = read_quaternion(
                    state.get("orientation"), f"{hand}.orientation")
            else:
                self._hand_neutral_orientation[hand] = None