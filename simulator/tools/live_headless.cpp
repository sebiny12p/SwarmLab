// Headless real-time live runner: the SwarmLab core + LiveBridge without the 3D window, scripted like an operator
// (wait for the bridge to sync, TAKE OFF, fly, LAND). Used to test the HIL chain end to end on any machine,
// e.g. against swarm_hil_bridge.py running on a mocked cflib. Same loop order as main.cpp:
// poll real poses -> fixed 10 ms physics sub-steps -> broadcast telemetry.
//
// Usage: swarmlab_live_headless [--mirror-stream] [--mode vat|escort|free] [--tripod-leader]
//                               [--fly-after S] [--fly-for S] [--land-wait S] [--out-csv FILE]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

#include "LiveBridge.hpp"
#include "SimulationConfig.hpp"
#include "Swarm.hpp"

using namespace swarm;

int main(int argc, char* argv[]) {
    SimulationConfig config;
    config.bridge.enabled = true;
    config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    config.arena.width = 4.6f;
    config.arena.length = 3.46f;
    config.arena.height = 1.9f;
    config.fleet.num_heavy_quad = 0;
    config.fleet.num_bolt = 0;
    config.fleet.num_crazyflie = 0;
    float fly_after = 2.0f, fly_for = 20.0f, land_wait = 14.0f;
    std::string out_csv;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--mirror-stream") {
            config.bridge.mirror_stream = true;
        } else if (a == "--mode" && i + 1 < argc) {
            std::string m = argv[++i];
            config.flocking.formation_mode = (m == "vat") ? FormationMode::BONNEFOND_VAT
                                           : (m == "free") ? FormationMode::FREE_FLOCKING
                                                           : FormationMode::ESCORT_RING;
        } else if (a == "--tripod-leader") {
            config.virtual_obstacle.is_leader = true;
        } else if (a == "--fly-after" && i + 1 < argc) {
            fly_after = std::stof(argv[++i]);
        } else if (a == "--fly-for" && i + 1 < argc) {
            fly_for = std::stof(argv[++i]);
        } else if (a == "--land-wait" && i + 1 < argc) {
            land_wait = std::stof(argv[++i]);
        } else if (a == "--out-csv" && i + 1 < argc) {
            out_csv = argv[++i];
        }
    }

    Swarm swarm(config);
    swarm.arena().set_config(config.arena);
    LiveBridge bridge;

    using clock = std::chrono::steady_clock;
    auto t_prev = clock::now();
    auto t_start = t_prev;
    double physics_accum = 0.0, synced_for = 0.0, phase_t = 0.0, log_accum = 0.0;
    constexpr float FIXED_DT = 0.01f;
    enum class Phase { WAIT_SYNC, FLYING, LANDING } phase = Phase::WAIT_SYNC;
    bool csv_header = true;

    std::cout << "[live_headless] mirror_stream=" << (config.bridge.mirror_stream ? 1 : 0)
              << " waiting for bridge sync..." << std::endl;
    while (true) {
        std::this_thread::sleep_for(std::chrono::milliseconds(16));  // ~60 FPS like the GUI
        auto now = clock::now();
        float dt = std::min(std::chrono::duration<float>(now - t_prev).count(), 0.05f);
        t_prev = now;

        bridge.poll_hardware_feedback(swarm, config, dt);
        physics_accum += dt;
        int substeps = 0;
        while (physics_accum >= FIXED_DT && substeps < 8) {
            swarm.update(FIXED_DT, config);
            physics_accum -= FIXED_DT;
            substeps++;
        }
        bridge.broadcast_telemetry(swarm, config, dt);

        phase_t += dt;
        if (phase == Phase::WAIT_SYNC) {
            synced_for = config.bridge.hardware_synced ? synced_for + dt : 0.0;
            if (synced_for >= fly_after) {
                config.bridge.hil_cmd = HILFlightCommand::FLY;
                config.bridge.hil_cmd_seq++;
                phase = Phase::FLYING;
                phase_t = 0.0;
                std::cout << "[live_headless] TAKE OFF (" << config.bridge.synced_drone_count << " drones synced, tripod="
                          << (config.virtual_obstacle.enabled ? 1 : 0) << ")" << std::endl;
            }
        } else if (phase == Phase::FLYING && phase_t >= fly_for) {
            config.bridge.hil_cmd = HILFlightCommand::LAND;
            config.bridge.hil_cmd_seq++;
            phase = Phase::LANDING;
            phase_t = 0.0;
            std::cout << "[live_headless] LAND" << std::endl;
        } else if (phase == Phase::LANDING && phase_t >= land_wait) {
            break;
        }

        if (!out_csv.empty() && phase != Phase::WAIT_SYNC) {
            log_accum += dt;
            if (log_accum >= 0.05) {
                log_accum = 0.0;
                swarm.append_timeseries_csv(out_csv, csv_header);
                csv_header = false;
            }
        }
        if (std::chrono::duration<double>(now - t_start).count() > 300.0) {
            std::cerr << "[live_headless] timeout" << std::endl;
            return 2;
        }
    }
    std::cout << "[live_headless] done" << std::endl;
    return 0;
}
