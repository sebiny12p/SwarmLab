# SwarmLab

[![SwarmLab CI](https://github.com/sebiny12p/SwarmLab/actions/workflows/ci.yml/badge.svg)](https://github.com/sebiny12p/SwarmLab/actions/workflows/ci.yml)
[![Launch Web Simulator](https://img.shields.io/badge/Launch_Web_Simulator-WebAssembly-0ea5e9?logo=webassembly&logoColor=white)](https://sebiny12p.github.io/Portfolio/sim/swarmlab/)

Real-time 6-DOF heterogeneous quadrotor swarm simulator, aerodynamic wake-avoidance controller, and Crazyflie / Bolt Hardware-in-the-Loop (HIL) ground station.

> **Interactive Web Simulator:** [**▶ Launch Web Simulator (WebAssembly / WebGL)**](https://sebiny12p.github.io/Portfolio/sim/swarmlab/)
>
> **Note:** This is the public release of the software developed by **Pavlos-Sebastian Paris** and **Jinkai Liu** for heterogeneous UAV swarm research at **INRIA / INSA Lyon**. It contains only original code authored by our team and open-source dependencies (`Raylib`, `cflib`, `NumPy`, `Matplotlib`), with all institution-owned scripts, hardware addresses, and internal calibration files excluded.

<p align="center">
  <img src="docs/images/swarmlab_demo.gif" alt="SwarmLab 3D Simulation & Aerodynamic Downwash Demo" width="820" />
</p>

## System & Software Architecture

<p align="center">
  <img src="docs/images/architecture_system.png" alt="SwarmLab Modular C++20 Simulator & HIL Architecture" width="860" />
</p>

<p align="center">
  <img src="docs/images/architecture_cpp_core.png" alt="SwarmLab C++20 Shared Static Library & Build Targets" width="860" />
</p>

## Features
- **6-DOF Quaternion Dynamics & URDF Tiers**: Supports micro (`27 g` Crazyflie), mid-tier (`350 g` Bolt), and `2.0 kg` Titan quadrotor models with dynamic thrust-to-RPM coupling and Cheeseman–Bennett ground effect.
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
