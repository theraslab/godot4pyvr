# Dead-Code and Cleanup Candidates

## Index

- [High-confidence cleanup](#high-confidence-cleanup)
- [Legacy module to investigate](#legacy-module-to-investigate)
- [Items that are not dead code](#items-that-are-not-dead-code)
- [Review procedure](#review-procedure)

This document records cleanup candidates found during a static review on 2026-12-10. These items are not confirmed bugs. They should be verified against future refactors, external scripts, and runtime integrations before removal.

## High-confidence cleanup

| Location | Candidate | Why it is likely removable |
|---|---|---|
| `module_main/model_utilities/camera_model.py` | Duplicate `project_point` definition | The method near the top is overwritten by a second `project_point` definition later in the class. |
| `module_main/model_utilities/camera_model.py` | `undist_m` local variable | Assigned at the end of `interpolate_map`, but never read. |
| `module_main/model_utilities/robot_model.py` | `l2` at the `computeJacobian` and duplicate Jacobian implementation | Assigned in both implementations but not subsequently used. |
| `module_main/model_utilities/robot_model.py` | `Hb_w` in `computeJacobian_new` | Assigned but not subsequently used. |
| `module_main/model_utilities/robot_model.py` | `q_` in `computeJacobian_new` | Assigned but not subsequently used. |
| `module_main/model_utilities/stras_model.py` | `numpy` import | No NumPy symbol is used in this module. |
| `module_main/useful.py` | `offsetOnHeight` local variable | Assigned but never read. |
| `robot_control/stras_vr_simulator.py` | `build_geometry_packet` import | Imported but not called by this module. |
| `robot_control/tests/test_client_server.py` | `os` import | Not used in the test module. |
| `robot_control/tests/test_input_server.py` | `os` import | Not used in the test module. |
| `robot_control/tests/test_latest_slot.py` | `os` import | Not used in the test module. |

## Legacy module to investigate

`module_main/useful.py` has no observed imports or call sites outside its own file in the current workspace. Before removing it, search external launch scripts and downstream applications because legacy model utilities may be invoked outside Python module discovery.

## Items that are not dead code

- TODO comments mark incomplete analytical-Jacobian work and upstream behavior; they describe future implementation, not currently unreachable code.
- The `NotImplementedError` in `robot_control/tests/test_kinematics.py` is inside test scaffolding and is intentional unless the corresponding test is implemented.
- `pass` statements in UDP exception handlers intentionally ignore benign packet or socket errors without blocking the frame loop.
- `mock_input.gd`, `mock_input.tscn`, and input-recording/replay scripts are test utilities. They are not part of normal VR startup, but they are documented workflows and should not be removed without a separate test-tooling decision.

## Review procedure

Before deleting any candidate:

1. Search the entire repository, scripts, and downstream projects for direct references.
2. Run the automated test suite:

   ```bash
   pytest
   ```

3. Exercise the relevant VR or no-VR workflow.
4. Remove the smallest candidate set possible and rerun tests.

The findings came from Ruff checks for unused imports and variables, plus manual reference searches. This is a review aid, not a substitute for runtime or integration testing.
