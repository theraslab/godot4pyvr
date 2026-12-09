import json

import numpy as np

from robot_control.stras.input.mapping_and_limits.input_calibration import InputCalibration
from robot_control.stras.input.mapping_and_limits.limits import (
    RobotLimits,
    VIRTUAL_LOWER,
    VIRTUAL_UPPER,
)
from robot_control.stras.input.mapping_and_limits.mapping_math import (
    ARM_BEND_FULL_SCALE_M,
    ARM_INSERTION_FULL_SCALE_M,
    HEAD_BEND_FULL_SCALE_RAD,
    YAW_FULL_SCALE_RAD,
)
from robot_control.stras.input.mapping_and_limits.session_limits import SessionLimitRecorder
from robot_control.stras.simulation.constants import QP_ORDER


def test_session_joint_observations_do_not_replace_fixed_hard_limits(tmp_path, monkeypatch):
    (tmp_path / "session_limits.json").write_text(json.dumps({
        "lower": {label: -0.001 for label in QP_ORDER},
        "upper": {label: 0.001 for label in QP_ORDER},
    }), encoding="utf-8")
    monkeypatch.chdir(tmp_path)

    limits = RobotLimits.default().virtual_cs

    for index, label in enumerate(limits.labels):
        assert limits.lower[index] == VIRTUAL_LOWER[label]
        assert limits.upper[index] == VIRTUAL_UPPER[label]


def test_legacy_session_file_uses_default_input_sensitivity(tmp_path):
    path = tmp_path / "session_limits.json"
    path.write_text(json.dumps({"lower": {}, "upper": {}}), encoding="utf-8")

    calibration = InputCalibration.from_session_file(path)

    assert calibration.arm_bend_full_scale_m["BR"] == ARM_BEND_FULL_SCALE_M
    assert calibration.arm_insertion_full_scale_m["TR"] == ARM_INSERTION_FULL_SCALE_M
    assert calibration.camera_full_scale_rad["EBH"] == HEAD_BEND_FULL_SCALE_RAD
    assert calibration.camera_full_scale_rad["ER"] == YAW_FULL_SCALE_RAD


def test_session_input_ranges_calibrate_sensitivity_with_bounded_scales(tmp_path):
    path = tmp_path / "session_limits.json"
    path.write_text(json.dumps({
        "lower": {"BR": -0.02},
        "upper": {"BR": 0.02},
        "input_ranges": {
            "BR": {"max_distance_m": 0.075},
            "TR": {"max_abs_offset_m": 0.10},
            "EBH": {"max_abs_delta_rad": 0.40},
            "ER": {"max_abs_delta_rad": 100.0},
        },
    }), encoding="utf-8")

    calibration = InputCalibration.from_session_file(path)

    assert calibration.arm_bend_full_scale_m["BR"] == 0.075
    assert calibration.arm_bend_full_scale_m["BL"] == ARM_BEND_FULL_SCALE_M
    assert calibration.arm_insertion_full_scale_m["TR"] == 0.10
    assert calibration.camera_full_scale_rad["EBH"] == 0.40
    assert calibration.camera_full_scale_rad["ER"] == 3.0 * YAW_FULL_SCALE_RAD


def test_recorder_saves_raw_input_excursions_for_sensitivity_calibration():
    recorder = SessionLimitRecorder()
    diagnostics = {
        "BR": {"driver": "hand-bend-offset-m", "distance_m": 0.08},
        "TR": {"driver": "hand-insertion-offset-m", "offset_m": -0.12},
        "EBH": {"driver": "head-ebh-angle-delta-rad", "delta_rad": -0.2},
        "ET": {"driver": "fixed-endoscope-insertion"},
    }

    snapshot = recorder.update(np.zeros(len(QP_ORDER)), diagnostics)

    assert snapshot["input_ranges"] == {
        "BR": {"max_distance_m": 0.08},
        "TR": {"max_abs_offset_m": 0.12},
        "EBH": {"max_abs_delta_rad": 0.2},
    }