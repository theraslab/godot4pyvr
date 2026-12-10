# Test Without VR

Use the mock input scene to verify the UDP input path without a headset.

## Run the input listener

In Terminal 1:

```bash
cd /path/to/godot4pyvr
conda activate pyvr
python -m robot_control.stras.input.transport_and_validation.input_server
```

## Run the mock scene

In Godot, open `mock_input.tscn` and run it with **F6**.

A working connection shows increasing frame sequences and `R.grip=1.0` in the listener terminal.

> Do not run this listener while `stras_vr_simulator` is using port `9000`.
