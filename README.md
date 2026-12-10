# STRAS VR Simulator

A virtual STRAS robot simulation built with **Godot 4**, **OpenXR**, and **Python**. Godot receives headset and controller poses, Python calculates the virtual robot geometry, and Godot displays the result in VR.


## How It Works

```mermaid
flowchart LR
    VR[Headset and controllers] -->|OpenXR| G[Godot]
    G -->|UDP port 9000| PY[Python runner]
    PY -->|Kinematics| G
    G -->|UDP port 9100| VR
```

- **Godot** captures XR input and renders the virtual robot.
- **Python** validates input, applies movement limits, and calculates forward kinematics.
- **UDP loopback** connects the processes locally.

## Documentation

- [Pipeline overview](documentation/01-pipeline-general.md)
- [Robot control guide](documentation/02-robot-control-guide.md)
- [Position and motion mapping](documentation/03-guia-mapeo-posiciones-y-movimiento.md)
- [Godot scene, camera, and world](documentation/04-godot-scene-camera-world.md)
- [Controller calibration](documentation/05-controller-calibration.md)
- [Test without VR](documentation/06-testing-without-vr.md)
- [Automated testing](documentation/07-testing.md)
- [Dead-code and cleanup candidates](documentation/08-dead-code-candidates.md)


## Requirements

- Godot 4.7 or a compatible release with OpenXR enabled.
- A compatible OpenXR runtime:
  - **Linux:** WiVRn or another installed runtime.
  - **Windows/macOS:** the runtime supported by your headset.
- Python with NumPy, SciPy, OpenCV, SymPy, and `liegroups`.

The examples use a Conda environment named `pyvr`. Replace this name if you use another environment.

### Python Environment Setup

Run this section once for first-time setup or when dependencies are missing:

```bash
cd /path/to/godot4pyvr
conda create -n pyvr python=3.10
conda activate pyvr
conda install numpy scipy opencv sympy pytest
python -m pip install liegroups
```

For an existing `pyvr` environment, activate it before running the project:

```bash
conda activate pyvr
```

## Quick Start

### Terminal 1 — Start WiVRn (Linux only)

```bash
flatpak override --user --device=all --share=ipc io.github.wivrn.wivrn
flatpak run \
  --env=__NV_PRIME_RENDER_OFFLOAD=1 \
  --env=__GLX_VENDOR_LIBRARY_NAME=nvidia \
  io.github.wivrn.wivrn
```

For another platform or OpenXR runtime, start the headset/runtime normally and skip this step.

### Terminal 2 — Configure and launch Godot (Linux with WiVRn)

> **Important:** Before running these commands, replace `~/Documents/godot/godot-bin` and `~/Documents/godot/hello-world/` with the actual paths to your Godot installation and project directory.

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

In the Godot editor, press **F5** or click **Run Project**.

For direct launch:

```bash
./Godot_v4.7-stable_linux.x86_64 --path /path/to/godot4pyvr --xr-mode on --rendering-method forward_plus
```

### Terminal 3 — Start the Python Runner

Place yourself in project root `cd /path/to/godot4pyvr`

```bash
conda activate pyvr
python -m robot_control.stras_vr_simulator
```

Keep the runner running alongside WiVRn and Godot.


## Additional Runner Options

> These options are useful for calibration, performance tuning, statistics, or advanced network settings. They are not required for the Quick Start.
>
> For calibration details, see [Controller Calibration](documentation/05-controller-calibration.md). For testing and debugging workflows, see [Test Without VR](documentation/06-testing-without-vr.md) and [Testing](documentation/07-testing.md).

```bash
python -m robot_control.stras_vr_simulator --help
```

- `--calibration-mode`: record controller movement ranges for calibration.
- `--max-fps <n>`: limit geometry updates per second. Default: `30`.
- `--stats-interval <seconds>`: print runner statistics; use `0` to disable. Default: `0`.
- `--input-host`, `--input-port`: change the XR input address or port.
- `--godot-host`, `--godot-port`: change the Godot geometry address or port.

Examples of use:

```bash
python -m robot_control.stras_vr_simulator --max-fps 60
python -m robot_control.stras_vr_simulator --calibration-mode --stats-interval 1
python -m robot_control.stras_vr_simulator --stats-interval 0
```

## Troubleshooting

- **Port `9000` is in use:** stop the existing listener or simulator.
- **No geometry appears:** confirm Godot has OpenXR enabled and the Python runner is active.
- **WiVRn is not found:** confirm it is installed for the current user and `XR_RUNTIME_JSON` points to the active Flatpak manifest.
- **A Python package is missing:** activate `pyvr` and install the missing dependency.
- **Network constants changed:** keep `robot_control/network_constants.py` and `robot_control/network_constants.gd` synchronized.


