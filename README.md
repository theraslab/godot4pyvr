# Godot VR / STRAS Visualization

This project provides a VR-based simulation of a STRAS system. Godot captures headset and controller poses through OpenXR; Python processes the input, calculates forward kinematics, and sends the resulting geometry back to the VR scene.

> **Important:** this repository does not control or send commands to physical robots. All robot arms and endoscope components are virtual.

## Architecture

```mermaid
flowchart LR
    VR[OpenXR headset and controllers] --> G[Godot 4]
    G -->|UDP 9000: XR snapshots| PY[Python runner]
    PY -->|mapping and limits| Q[Virtual configuration q]
    Q --> FK[STRAS forward kinematics]
    FK -->|UDP 9100: geometry and camera| G
    G -->|meshes, HUD, and endoscope view| USER[VR user]
```

### Components

- **Godot** captures XR input, renders the simulation, and processes incoming geometry packets.
- **Python** validates input, applies mapping and limits, maintains virtual state, and calculates kinematics.
- **UDP loopback** connects both processes: port `9000` receives XR input and port `9100` sends geometry.
- **Py4Godot is not used for scientific calculations**: Python runs as an independent process.

The configuration vector contains ten degrees of freedom:

| Indices | Joints | Description |
|---|---|---|
| 0–2 | `BR`, `RR`, `TR` | Right arm: curvature, yaw, and insertion |
| 3–5 | `BL`, `RL`, `TL` | Left arm: curvature, yaw, and insertion |
| 6–9 | `EBV`, `EBH`, `ER`, `ET` | Endoscope: vertical/horizontal curvature, roll, and insertion |

Internal model units are retained: translations and insertion distances are in millimetres, curvatures use `mm⁻¹`, and rotations use radians.

## Requirements

- Godot 4.7 or a compatible release with OpenXR enabled.
- An OpenXR runtime, such as WiVRn on Linux.
- A Python scientific environment with NumPy, SciPy, and model dependencies such as `liegroups`.
- Linux with VR/NVIDIA support for the WiVRn configuration described below.

The commands use a Conda environment named `pyvr`, but it can be replaced with the local environment name.

## Quick Start

### Run the simulator

1. Activate the Python environment:

```bash
conda activate pyvr
```

2. From the repository root, start the runner:

```bash
python -m robot_control.stras_vr_simulator
```

3. Run `main.tscn` in Godot with OpenXR enabled.

The runner listens for XR snapshots on `127.0.0.1:9000`, sends geometry to `127.0.0.1:9100`, and defaults to a maximum of 30 FPS.

Useful options:

```bash
python -m robot_control.stras_vr_simulator --help
python -m robot_control.stras_vr_simulator --stats-interval 1
python -m robot_control.stras_vr_simulator --max-fps 60
python -m robot_control.stras_vr_simulator --debug-input --debug-interval 0.5
```

### Running modes

- **Runtime**: default mode. Loads `session_limits.json` if present. Only `input_ranges` affects sensitivity; fixed virtual joint bounds remain unchanged, and the history is not modified.
- **Calibration**: run `python -m robot_control.stras_vr_simulator --calibration-mode`. Records maximum input excursions, appends the session to `session_history.jsonl`, and rebuilds `session_limits.json`.

Use calibration mode only to update measured ranges. Then, switch back to runtime mode.


## Release Notes for Linux + WiVRn

For Linux setups using WiVRn, use the commands below to launch the runtime and Godot. These are the platform-specific launch commands for the quick start mentioned above.

### Terminal 1: launch WiVRn

```bash
flatpak override --user --device=all --share=ipc io.github.wivrn.wivrn
```

```bash
flatpak run \
  --env=__NV_PRIME_RENDER_OFFLOAD=1 \
  --env=__GLX_VENDOR_LIBRARY_NAME=nvidia \
  io.github.wivrn.wivrn
```

### Terminal 2: launch Godot with the OpenXR runtime

```bash
cd ~/Documents/godot/godot-bin

# 1. Completely remove Intel Mesa targets from the loader's scope
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json

# 2. Select the current WiVRn Flatpak OpenXR runtime manifest
export XR_RUNTIME_JSON="$(flatpak info --show-location io.github.wivrn.wivrn)/files/share/openxr/1/openxr_wivrn.json"

# 3. Set the Python path
export PYTHONPATH=~/miniconda3/envs/pyvr/lib/python3.10/site-packages:$PYTHONPATH

# 4. Apply standard PRIME hardware parameters
export __NV_PRIME_RENDER_OFFLOAD=1
export __NV_PRIME_RENDER_OFFLOAD_PROVIDER=NVIDIA-G0
export __GLX_VENDOR_LIBRARY_NAME=nvidia

# 5. Open the editor; press F5 to run the project
./Godot_v4.7-stable_linux.x86_64 -e --path ~/Documents/godot/hello-world/
```

Or run directly without the editor:

```bash
cd ~/Documents/godot/godot-bin

export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
export XR_RUNTIME_JSON="$(flatpak info --show-location io.github.wivrn.wivrn)/files/share/openxr/1/openxr_wivrn.json"
export __NV_PRIME_RENDER_OFFLOAD=1
export __NV_PRIME_RENDER_OFFLOAD_PROVIDER=NVIDIA-G0
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export CUDA_CACHE_DISABLE=0

./Godot_v4.7-stable_linux.x86_64 --path ~/Documents/godot/hello-world/ --xr-mode on --rendering-method forward_plus
```

Do not point `XR_RUNTIME_JSON` to a copied manifest in the Godot directory; its bundled runtime library may not match the running WiVRn service. The command above selects the manifest installed by the current WiVRn Flatpak. If `flatpak info` fails, ensure WiVRn is installed for the same user/system scope and use its installed path `share/openxr/1/openxr_wivrn.json`.

## Inspecting input and output by DOF

Add `--debug-input` to the Python runner command to print the raw input frame, controller trace for each DOF, configured limits, and the final `q` passed to the simulated STRAS kinematics. The controller trace includes hand/head deltas relative to neutral, clipped and used scale ratios, saturation/deadzone flags, and combined endoscope curvature limiting. `final_limit_clip` reports only the last guard linked to the joint; mapper-level clipping is shown separately in the trace. For VR pose packets, `input_norm` is `-` because the source is a pose, not a packet of normalized joints. Use `--debug-interval 0.5` to sample verbose reports twice per second instead of every processed frame; this reduces diagnostic overhead. This runner visualizes the model and does not send hardware commands.

## Testing without VR

To check UDP transport without a headset:

```bash
conda activate pyvr
python -m robot_control.stras.input.transport_and_validation.input_server
```

Open `mock_input.tscn` and run the scene with **F6**. When working, you will see increasing sequences and `R.grip=1.0` in the terminal.

> Do not run this listener while `stras_vr_simulator` is also using port `9000`.

## Debugging

Compare a run with and without session limits:

```bash
bash scripts/debug_with_session_limits.sh
bash scripts/debug_without_session_limits.sh
```

Logs are saved as `input_debug_*.log`.

## Calibration

- `session_history.jsonl`: cumulative history of calibrated sessions.
- `session_limits.json`: median of recorded `input_ranges`, used only for input sensitivity at runtime.
- Implementation: `robot_control/stras/input/mapping_and_limits/session_limits.py` and `input_calibration.py`.

Calibration mode records maximum input excursions. It stores only the maximum distance or absolute offset/angle needed to derive a full-scale sensitivity:

- Hand bend: `max_distance_m`.
- Arm insertion: `max_abs_offset_m`.
- Head bend and yaw: `max_abs_delta_rad`.

At startup, `InputCalibration.from_session_file()` loads these ranges and bounds each calibrated full scale between one third and three times its default value. The arm and camera mappers divide the live offset by that scale, clamp the normalized result to `[-1, 1]`, and then map it to fixed joint bounds.

Thus, calibration changes controller sensitivity, not the virtual joint limits. Fixed limits remain defined by `RobotLimits.default()` and are still enforced by a final joint-by-joint clip.

Calibration does not persist physical data or generate commands for hardware.

## Deterministic input recording

Record one live UDP input session, then replay the exact frames against calibrated and default sensitivity entirely outside Godot:

```bash
conda activate pyvr
bash scripts/record_input_session.sh input_session.jsonl 30
bash scripts/replay_input_recording.sh input_session.jsonl session_limits.json replay_output
```

The replay writes JSON, text, and CSV reports in `replay_output`. The CSV contains one row per frame and joint, including mapped/sent values and absolute differences. Use `--duration 0` or omit the duration to record until Ctrl-C.

Direct module usage is also available:

```bash
python -m robot_control.stras.input.input_recording record --output input_session.jsonl --duration 30
python -m robot_control.stras.input.input_recording replay --recording input_session.jsonl --session-limits session_limits.json --csv-output comparison.csv
```

## Testing

From the repository root:

```bash
pytest -q
```

Tests cover transport, input validation, mapping, limits, kinematics, and runner integration.

## Main structure

```text
main.gd / main.tscn            XR input and main scene
mock_input.gd / mock_input.tscn  UDP input without headset
robot_control/                  Runner, input, model, and geometry Python code
robot_control/tests/            Automated tests
module_main/                    Model setup, data, and utilities
robot_control/stras/visualization/ Rendering and visualization in Godot
documentation/                  Technical guides
scripts/                        Debugging utilities
```

## Documentation

- [Overall pipeline](documentation/01-pipeline-general.md)
- [Robot control guide](documentation/02-robot-control-guide.md)
- [Position and motion mapping guide](documentation/03-guia-mapeo-posiciones-y-movimiento.md)
- [Godot scene, camera, and world](documentation/04-godot-scene-camera-world.md)

## Troubleshooting

- If port `9000` is in use, stop the other server or runner.
- If geometry does not appear in the viewport, ensure Godot is using OpenXR and the runner is active.
- If `liegroups` is missing, activate the `pyvr` environment and install scientific dependencies there.
- Keep `robot_control/network_constants.py` and `robot_control/network_constants.gd` in sync if you change ports or versions.

