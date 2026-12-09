"""Serialize and send STRAS geometry frames to the Godot visualization."""
from __future__ import annotations

import json
import socket

import numpy as np

from robot_control.network_constants import (
    GEOMETRY_PORT,
    GEOMETRY_PROTOCOL_VERSION,
    LOOPBACK_HOST,
)
from robot_control.stras.model.kinematics import ShapeOutput
from robot_control.stras.input.mapping_and_limits.limits import RobotLimits


_HUD_JOINTS = ("BL", "RL", "TL", "BR", "RR", "TR")


def _normalized_hud_values(q, limits: RobotLimits,
                           reachable_ranges=None) -> dict:
    joint_limits = limits.virtual_cs
    values = np.asarray(q, dtype=np.float64)
    if values.shape != joint_limits.lower.shape:
        raise ValueError("q must match the virtual joint limits")
    indices = {label: joint_limits.labels.index(label) for label in _HUD_JOINTS}
    hud = {}
    hud_ranges = {}
    for label in _HUD_JOINTS:
        index = indices[label]
        lower = float(joint_limits.lower[index])
        upper = float(joint_limits.upper[index])
        range_min = lower
        range_max = upper
        neutral = (lower + upper) / 2.0
        q_range = (reachable_ranges or {}).get(label)
        if q_range is not None:
            if len(q_range) != 3:
                raise ValueError(f"HUD range for {label} must contain min, max and neutral")
            range_min, range_max, neutral = (float(value) for value in q_range)
            if (not np.all(np.isfinite((range_min, range_max, neutral)))
                    or range_min > range_max):
                raise ValueError(f"HUD range for {label} must be finite and ordered")
            if range_min < lower or range_max > upper:
                raise ValueError(f"HUD range for {label} must fit configured joint limits")
            if not range_min <= neutral <= range_max:
                raise ValueError(f"HUD neutral for {label} must fit its reachable range")
        reachable_span = range_max - range_min
        if reachable_span <= 0.0:
            raise ValueError(f"HUD reachable range for {label} must have positive width")
        hud[label] = float(np.clip(
            (values[index] - range_min) / reachable_span, 0.0, 1.0))
        hud_ranges[label] = {
            "min": 0.0,
            "max": 1.0,
            "neutral": (neutral - range_min) / reachable_span,
        }
    hud["reachable_ranges"] = hud_ranges
    return hud


def build_geometry_packet(frame: int, shape: ShapeOutput,
                          camera_calibration=None, q=None,
                          limits: RobotLimits | None = None,
                          recenter_count: int = 0,
                          hud_ranges=None) -> dict:
    """Build the JSON-compatible frame expected by ``stras_receiver.gd``."""
    right_sections = [np.asarray(section).tolist() for section in shape.right_sections]
    left_sections = [np.asarray(section).tolist() for section in shape.left_sections]
    endoscope_sections = shape.endoscope_sections or ()
    endoscope = (np.concatenate(endoscope_sections, axis=0)
                 if endoscope_sections else np.empty((0, 3)))
    camera = {"pose": np.asarray(shape.tip_e).tolist(), "intrinsics": None}
    if camera_calibration is not None:
        camera["intrinsics"] = {
            "fx": float(camera_calibration.f[0]),
            "fy": float(camera_calibration.f[1]),
            "cx": float(camera_calibration.c[0]),
            "cy": float(camera_calibration.c[1]),
            "width": int(camera_calibration.imgSize[0]),
            "height": int(camera_calibration.imgSize[1]),
        }
    packet = {
        "v": GEOMETRY_PROTOCOL_VERSION,
        "frame": int(frame),
        "right": np.asarray(shape.right).tolist(),
        "left": np.asarray(shape.left).tolist(),
        "endoscope": endoscope.tolist(),
        "right_sections": right_sections,
        "left_sections": left_sections,
        "endoscope_sections": [np.asarray(section).tolist()
                               for section in endoscope_sections],
        "camera": camera,
    }
    if (q is None) != (limits is None):
        raise ValueError("q and limits must be provided together")
    if q is not None and limits is not None:
        packet["hud"] = _normalized_hud_values(q, limits, hud_ranges)
        packet["hud"]["recenter_count"] = int(recenter_count)
    return packet


class GodotGeometrySender:
    """Send latest-only STRAS geometry frames to the Godot UDP receiver."""

    def __init__(self, host: str = LOOPBACK_HOST, port: int = GEOMETRY_PORT):
        self._address = (host, port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, frame: int, shape: ShapeOutput,
             camera_calibration=None, q=None,
             limits: RobotLimits | None = None,
             recenter_count: int = 0, hud_ranges=None) -> None:
        packet = build_geometry_packet(
            frame, shape, camera_calibration, q=q, limits=limits,
            recenter_count=recenter_count, hud_ranges=hud_ranges)
        self._socket.sendto(
            json.dumps(packet, separators=(",", ":")).encode("utf-8"), self._address)

    def close(self) -> None:
        self._socket.close()