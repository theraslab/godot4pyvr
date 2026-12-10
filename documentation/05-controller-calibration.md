# Calibrate Controller Sensitivity

## Index

- [Start calibration](#start-calibration)
- [Use the calibration](#use-the-calibration)

Calibration is optional. It adjusts controller sensitivity to your normal movement range without changing the fixed virtual joint limits.

Run WiVRn and Godot normally from the Quick Start. Only start the Python runner in calibration mode.

## Start calibration

```bash
cd /path/to/godot4pyvr
conda activate pyvr
python -m robot_control.stras_vr_simulator --calibration-mode
```

Exercise the controllers through the movement range you normally expect to use.

Press **Ctrl+C** to stop the runner. It writes:

- `session_limits.json`: calibrated sensitivity used by the next normal run.
- `session_history.jsonl`: cumulative calibration observations.

## Use the calibration

Start the runner normally:

```bash
python -m robot_control.stras_vr_simulator
```

To return to default sensitivity, remove or rename `session_limits.json`. Remove `session_history.jsonl` to discard all saved calibration observations.
