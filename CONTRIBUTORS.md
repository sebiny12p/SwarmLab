# Contributors

SwarmLab was developed by two people. The history of this repository starts with a single import of the code (Dec 2026), so this file records who wrote which part.

## Pavlos-Sebastian Paris ([@sebiny12p](https://github.com/sebiny12p))

Original author of SwarmLab and of this public release: the simulator (6-DOF dynamics, aerodynamic wake model, flocking and avoidance controllers, renderer and UI), the hardware-in-the-loop bridge, the analysis scripts and the documentation, except for the parts listed below.

## Jinkai Liu ([@JinkaiLiu](https://github.com/JinkaiLiu))

Real-flight side: safety of the live chain, flight logging and test tooling. These changes were first merged as pull requests #2–#7 in the team's private development repository (Nov–Dec 2026) and are included here with the renaming done for the public release.

| PR | Merged | Change | Where it is in this repository |
|---|---|---|---|
| #2 | 2026-11-12 | Land before quitting when Ctrl+C is pressed in live mode | `hardware/swarm_hil_bridge.py` (live-mode Ctrl+C handler) |
| #3 | 2026-11-27 | Optional mirror + stream mode for live flights, added after the 20/11 test-flight crash | `simulator/src/main.cpp`, `Swarm.cpp`, `LiveBridge.cpp` (`--mirror-stream`); `hardware/swarm_hil_bridge.py` (`--stream`, keep-out radii, stale-pose landing); `hardware/utils/stream_tracker.py`; `simulator/tools/live_headless.cpp`; `hardware/tests/` (fake cflib, `run_e2e.py`, `test_stream_tracker.py`); added tests in `simulator/tests/test_suite.cpp` |
| #4 | 2026-11-27 | Guard the default go_to chain: take-off sync, distance guard (`max_goto_gap`), go_to duration from distance and `vmax` | `hardware/swarm_hil_bridge.py`; `simulator/src/LiveBridge.cpp`, `Swarm.cpp`; added tests in `simulator/tests/test_suite.cpp` |
| #5 | 2026-11-27 | Per-flight bridge log (commands, poses, twins, events) | `hardware/utils/flight_log.py`; `hardware/swarm_hil_bridge.py` |
| #6 | 2026-12-02 | Draw the solid wake cone below the drone | `simulator/src/Renderer3D.cpp` |
| #7 | 2026-12-07 | Create Lighthouse config files without cfclient | `hardware/lighthouse_geometry.py`, `hardware/tests/test_lighthouse_geometry.py`; LH Flasher buttons in `simulator/src/Renderer3D.cpp`; CI steps |

Not in this release: PR #1 (logging and landing fixes to `pir_scenarios_real.py`, a script that is not part of this repository) and the latency step test from PR #5 (`latency_step_test.py`).
