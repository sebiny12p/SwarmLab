# SwarmLab

Real-time 6-DOF heterogeneous quadrotor swarm simulator, aerodynamic wake-avoidance controller, and Crazyflie / Bolt Hardware-in-the-Loop (HIL) ground station.

## Features
- **6-DOF Quaternion Dynamics & URDF Tiers**: Supports micro (`27 g`), mid-tier (`350 g`), and heavy (`2.0 kg`) quadrotor models with dynamic thrust-to-RPM coupling and Cheeseman–Bennett ground effect.
- **Explainable Rotor Downwash & Crash Physics**: Actuator-disk + turbulent Gaussian downwash jets, 4-rotor differential shear torques, floor-impingement radial wall-jet outwash, and physical collision/flip/floor-slam crash dynamics.
- **Heterogeneous VAT Flocking**: Extends the Vásárhelyi-with-Attraction (VAT) flocking law with tier-scaled anisotropic wake-avoidance ellipsoids, Escort Ring, V-Wedge, and per-drone 3D line sweeps.
- **Hardware-in-the-Loop (HIL) Bridge (`hardware/swarm_hil_bridge.py`)**: Non-blocking localhost UDP bridge to Bitcraze `cflib` (`SyncCrazyflie` + `HighLevelCommander`) with Lighthouse V2 localization, live pre-flight checks, RTH anti-stacking landing, and Lighthouse config tools.
- **Telemetry & 3D Replay**: 40-column CSV flight recording, interactive 3D replay scrubbing, and automated 4-panel post-flight plotting (`analysis/generate_flight_report.py`).

## Quick Start

### 1. Build & Run Simulator (C++20 / CMake / Raylib)
```bash
cmake -S simulator -B simulator/build
cmake --build simulator/build -j
ctest --test-dir simulator/build --output-on-failure
```

### 2. Run Hardware Bridge & Python Tests
```bash
pip install -r hardware/requirements.txt
python hardware/swarm_hil_bridge.py --dry-run
python hardware/tests/test_stream_tracker.py
```
