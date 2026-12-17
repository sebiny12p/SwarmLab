#include <algorithm>
#include <iostream>
#include "SimulationConfig.hpp"
#include "Swarm.hpp"
#include "Renderer3D.hpp"
#include "LiveBridge.hpp"
#include "ExperimentRunner.hpp"
#include "SettingsManager.hpp"
#if defined(__EMSCRIPTEN__)
#include <emscripten/emscripten.h>
#endif

static void print_help(const char* prog_name) {
    std::cout << "Heterogeneous Drone Swarm Simulator — SwarmLab / SwarmLab Lyon\n"
              << "Usage: " << prog_name << " [options]\n\n"
              << "Options:\n"
              << "  --run-experiments [dir] Run full & VAT experiment suite and export CSV logs\n"
              << "  --headless-run [opts]   Run one configurable headless sim (--heavy_quad N --bolt N --cf N --mode M\n"
              << "                          --avoid A --scale K --cage C --obstacle --gust-at T --duration S\n"
              << "                          --seed S --name ID --out-csv F --append-summary F)\n"
              << "  --pir-over              Start in Scenario A: Robots crossing over each other at 1m high\n"
              << "  --pir-side              Start in Scenario B: Robots passing side-by-side at 1m high\n"
              << "  --vat                   Start in Bonnefond VAT Flocking + Heterogeneous Avoidance mode\n"
              << "  --bridge                Enable UDP telemetry broadcast to HIL bridge on startup (port 9090)\n"
              << "  --mirror-stream         Live: compute flocking/avoidance on real Lighthouse poses (implies --bridge;\n"
              << "                          run swarm_hil_bridge.py with --stream)\n"
              << "  --anchor, --stationary  Start with leader drone stationary / anchored\n"
              << "  -h, --help              Show this help message and exit\n\n"
              << "Keyboard & Mouse Controls:\n"
              << "  Space                   Pause / resume simulation physics\n"
              << "  R                       Reset simulation state and timers\n"
              << "  W                       Toggle aerodynamic wake cones on/off\n"
              << "  P                       Toggle airflow streamline particles\n"
              << "  C                       Toggle safety clearance radii\n"
              << "  V                       Cycle camera presets (Orbit, Top-Down, Chase Lead, Chase Scout)\n"
              << "  G                       Trigger horizontal aerodynamic wind gust (1.6 N)\n"
              << "  O                       Toggle cylindrical obstacle pillar (Bonnefond & Simonin 2021)\n"
              << "  K                       Toggle cage preset (Standard 3x3x3 vs Indoor Flight Cage)\n"
              << "  [ / ]                   Simulation speed: slow-motion (0.25x, 0.5x) or speed-up (1.0x, 2.0x)\n"
              << "  A                       Toggle leader stationary anchor mode\n"
              << "  B                       Toggle UDP telemetry bridge on/off\n"
              << "  L                       Toggle continuous time-series CSV recording (pos, quat, RPM, wind)\n"
              << "  H                       Recenter waypoint to (0, 0)\n"
              << "  1                       Preset 1: Hazard Baseline (Ablation: Avoidance OFF)\n"
              << "  2                       Preset 2: Active Downwash Avoidance (Avoidance ON)\n"
              << "  3                       Preset 3: 3-Tier Heterogeneous Fleet (1 HEAVY_QUAD, 1 Bolt, 4 CF)\n"
              << "  4                       Preset 4: Dynamic V-Formation Escort\n"
              << "  5                       Preset 5: Scenario — Robots Over Each Other at 1m High\n"
              << "  6                       Preset 6: Scenario — Robots Side-by-Side at 1m High\n"
              << "  7                       Preset 7: Bonnefond VAT Flocking + Heterogeneous Avoidance\n";
}

int main(int argc, char* argv[]) {
    using namespace swarm;

    // Simulation configuration with physically calibrated defaults (3x3x3 room, 1 HEAVY_QUAD, 3 Crazyflies)
    SimulationConfig config;
    config.arena.width = 3.0f;
    config.arena.length = 3.0f;
    config.arena.height = 3.0f;

    config.fleet.num_heavy_quad = 1;
    config.fleet.num_bolt = 0;
    config.fleet.num_crazyflie = 3;

    config.flocking.aerodynamic_avoidance_weight = 4.5f;
    config.flocking.separation_weight = 2.5f;
    config.flocking.formation_mode = FormationMode::ESCORT_RING;
#if defined(__EMSCRIPTEN__)
    // Start active & airborne in 3-tier heterogeneous fleet on Web Simulator
    config.fleet.num_heavy_quad = 1;
    config.fleet.num_bolt = 1;
    config.fleet.num_crazyflie = 3;
    config.flocking.use_heterogeneous_avoidance = true;
    config.display.show_wake_cones = true;
    config.bridge.hil_cmd = HILFlightCommand::FLY;
#else
    config.bridge.hil_cmd = HILFlightCommand::GROUND;
#endif

    // Load persisted user preferences / tuned parameters if present
    SettingsManager::load(config);

    bool start_crossing_over = false;
    bool start_crossing_side = false;
    bool headless_mode = false;
    swarm::HeadlessRunOptions h_opts;

    // Command-line flag parsing
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_help(argv[0]);
            return 0;
        } else if (arg == "--run-experiments") {
            std::string out_dir = "experiments/data";
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                out_dir = argv[++i];
            }
            ExperimentRunner::run_all_experiments(out_dir);
            return 0;
        } else if (arg == "--pir-over") {
            start_crossing_over = true;
        } else if (arg == "--pir-side") {
            start_crossing_side = true;
        } else if (arg == "--vat") {
            config.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
            config.flocking.use_heterogeneous_avoidance = true;
            config.fleet.num_heavy_quad = 1;
            config.fleet.num_bolt = 1;
            config.fleet.num_crazyflie = 3;
        } else if (arg == "--bridge") {
            config.bridge.enabled = true;
        } else if (arg == "--mirror-stream") {
            // Live mode: pin twins to real Lighthouse poses and let the bridge stream setpoints (bridge needs --stream)
            config.bridge.enabled = true;
            config.bridge.mirror_stream = true;
        } else if (arg == "--anchor" || arg == "--stationary") {
            config.leader.is_anchored = true;
            h_opts.anchor_leader = true;
        } else if (arg == "--headless-run") {
            headless_mode = true;
        } else if (arg == "--heavy_quad" && i + 1 < argc) {
            h_opts.num_heavy_quad = std::stoi(argv[++i]);
        } else if (arg == "--bolt" && i + 1 < argc) {
            h_opts.num_bolt = std::stoi(argv[++i]);
        } else if (arg == "--cf" && i + 1 < argc) {
            h_opts.num_crazyflie = std::stoi(argv[++i]);
        } else if (arg == "--mode" && i + 1 < argc) {
            h_opts.formation = argv[++i];
        } else if (arg == "--avoid" && i + 1 < argc) {
            h_opts.avoid_mode = argv[++i];
        } else if (arg == "--scale" && i + 1 < argc) {
            h_opts.envelope_scale = std::stof(argv[++i]);
        } else if (arg == "--weight" && i + 1 < argc) {
            h_opts.avoid_weight = std::stof(argv[++i]);
        } else if (arg == "--cage" && i + 1 < argc) {
            h_opts.cage = argv[++i];
        } else if (arg == "--width" && i + 1 < argc) {
            h_opts.custom_width = std::stof(argv[++i]);
        } else if (arg == "--length" && i + 1 < argc) {
            h_opts.custom_length = std::stof(argv[++i]);
        } else if (arg == "--height" && i + 1 < argc) {
            h_opts.custom_height = std::stof(argv[++i]);
        } else if (arg == "--obstacle") {
            h_opts.obstacle = true;
        } else if (arg == "--gust-at" && i + 1 < argc) {
            h_opts.gust_at_s = std::stof(argv[++i]);
        } else if (arg == "--duration" && i + 1 < argc) {
            h_opts.duration_s = std::stof(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            h_opts.seed = static_cast<uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--name" && i + 1 < argc) {
            h_opts.run_name = argv[++i];
        } else if (arg == "--out-csv" && i + 1 < argc) {
            h_opts.output_csv = argv[++i];
        } else if (arg == "--append-summary" && i + 1 < argc) {
            h_opts.summary_csv = argv[++i];
        } else if (arg == "--log-hz" && i + 1 < argc) {
            h_opts.log_hz = std::stof(argv[++i]);
        } else if (arg == "--leader" && i + 1 < argc) {
            h_opts.leader_type = argv[++i];
        } else if (arg == "--follower" && i + 1 < argc) {
            h_opts.follower_type = argv[++i];
        } else if (arg == "--offset" && i + 1 < argc) {
            h_opts.offset_m = std::stof(argv[++i]);
        } else if (arg == "--both-moving") {
            h_opts.both_moving = true;
        }
    }

    if (headless_mode) {
        return swarm::ExperimentRunner::run_headless_case(h_opts) ? 0 : 1;
    }

    // Create Swarm instance
    Swarm swarm(config);

    if (start_crossing_over) {
        config.crossing_scenario.mode = ScenarioMode::CROSSING_VERTICAL_CROSSING_1M;
        config.crossing_scenario.leader_altitude_m = 1.0f;
        config.crossing_scenario.leader_type_idx = 1;
        config.crossing_scenario.follower_type_idx = 0;
        config.crossing_scenario.delta_z_m = -0.20f;
        config.crossing_scenario.both_moving_cross = true;
        swarm.setup_crossing_pair(DroneType::BOLT, DroneType::CRAZYFLIE, config);
    } else if (start_crossing_side) {
        config.crossing_scenario.mode = ScenarioMode::CROSSING_HORIZONTAL_PASS_1M;
        config.crossing_scenario.leader_altitude_m = 1.0f;
        config.crossing_scenario.leader_type_idx = 1;
        config.crossing_scenario.follower_type_idx = 0;
        config.crossing_scenario.delta_x_m = 0.20f;
        config.crossing_scenario.both_moving_cross = true;
        swarm.setup_crossing_pair(DroneType::BOLT, DroneType::CRAZYFLIE, config);
    }

    // Create Hardware/HIL Live Bridge
    LiveBridge bridge;

    // Create 3D Renderer and Window
    Renderer3D renderer(1600, 900, "SwarmLab", config.display.skip_opening_animation);

    // Fixed-timestep 100 Hz physics accumulator ensures GUI matches headless determinism
    double physics_accum = 0.0;
    constexpr float FIXED_DT = 0.01f;

    auto step_frame = [&]() {
        float dt = std::min(GetFrameTime(), 0.05f);

        // Update Camera and Input
        renderer.update_camera(config, swarm);

        if (!config.replay.active) {
            // Poll Real-to-Sim Pose Sync from Hardware Bridge (port 9091)
            bridge.poll_hardware_feedback(swarm, config, dt);

            // Advance Physics and Aerodynamics in deterministic 10 ms sub-steps
            physics_accum += static_cast<double>(dt);
            int substeps = 0;
            while (physics_accum >= FIXED_DT && substeps < 8) {
                swarm.update(FIXED_DT, config);
                physics_accum -= FIXED_DT;
                substeps++;
            }

            // Broadcast HIL / Hardware Telemetry over UDP
            bridge.broadcast_telemetry(swarm, config, dt);
        }

        // Render 3D Scene and GUI
        renderer.render(swarm, config);
    };

#if defined(__EMSCRIPTEN__)
    struct WebLoopState {
        decltype(step_frame)* fn;
    } web_state{&step_frame};
    emscripten_set_main_loop_arg(
        [](void* arg) {
            (*static_cast<WebLoopState*>(arg)->fn)();
        },
        &web_state, 0, 1);
#else
    // Main application simulation and rendering loop
    while (!renderer.should_close()) {
        step_frame();
    }
#endif

    return 0;
}
