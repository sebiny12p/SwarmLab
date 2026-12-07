#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "Aerodynamics.hpp"
#include "Drone.hpp"
#include "ExperimentRunner.hpp"
#include "FlightReplay.hpp"
#include "SettingsManager.hpp"
#include "SimulationConfig.hpp"
#include "Swarm.hpp"

using namespace swarm;

namespace {
void require(bool cond, const char* msg) {
    if (!cond) {
        throw std::runtime_error(msg);
    }
}

bool is_finite_vec(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void test_hover_momentum_conservation() {
    for (DroneType t : {DroneType::CRAZYFLIE, DroneType::BOLT, DroneType::HEAVY_QUAD}) {
        Drone d(0, t, Vec3{0.0f, 1.0f, 0.0f});
        const auto& p = d.profile();
        float thrust_hover = 4.0f * p.k_thrust * p.hover_omega_rad_s * p.hover_omega_rad_s;
        float weight = p.mass_kg * 9.81f;
        require(std::abs(thrust_hover - weight) / weight < 0.02f, "Hover thrust should match m*g within 2%");

        Arena arena;
        for (int i = 0; i < 100; ++i) {
            d.update_physics(0.01f, arena);
        }
        require(is_finite_vec(d.position()) && is_finite_vec(d.velocity()), "Hover kinematics must stay finite");
        require(std::abs(d.position().y - 1.0f) < 0.02f, "Free hover should hold altitude without drift");
    }
}

void test_grounded_particle_silence() {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::GROUND;
    cfg.display.show_particles = true;
    Swarm swarm(cfg);

    for (int i = 0; i < 60; ++i) {
        swarm.update(0.01f, cfg);
    }
    for (const auto& d : swarm.drones()) {
        require(d.propeller_omega_rad_s() < 1.0f, "Grounded drone rotors must stay stopped");
    }
    require(swarm.particle_system().particle_count() == 0, "Grounded drones must emit zero wind particles");
}

void test_aerodynamics_field_invariants() {
    Drone cf_hover(2, DroneType::CRAZYFLIE, Vec3{0.0f, 1.0f, 0.0f});
    Drone bolt_hover(3, DroneType::BOLT, Vec3{0.0f, 1.0f, 0.0f});
    Drone heavy_quad(0, DroneType::HEAVY_QUAD, Vec3{0.0f, 2.0f, 0.0f});
    require(cf_hover.slipstream_velocity_w0() < bolt_hover.slipstream_velocity_w0() &&
            bolt_hover.slipstream_velocity_w0() + 4.0f < heavy_quad.slipstream_velocity_w0(),
            "Hover slipstream w0 must strictly increase across Crazyflie < Bolt < HEAVY_QUAD");

    Vec3 w_near = Aerodynamics::compute_wind_at_point(Vec3{0.0f, 1.5f, 0.0f}, heavy_quad);
    Vec3 w_far = Aerodynamics::compute_wind_at_point(Vec3{0.0f, 0.5f, 0.0f}, heavy_quad);
    require(w_near.y < -8.0f, "Downwash below HEAVY_QUAD must point strongly downward");
    require(std::abs(w_near.y) > std::abs(w_far.y), "Centerline downwash must decay with axial depth");

    // Ground-impingement radial wall-jet outwash check near floor
    Drone heavy_quad_low(4, DroneType::HEAVY_QUAD, Vec3{0.0f, 1.2f, 0.0f});
    Vec3 w_wall = Aerodynamics::compute_wind_at_point(Vec3{0.75f, 0.18f, 0.0f}, heavy_quad_low);
    require(w_wall.x > 0.8f, "HEAVY_QUAD floor-impingement wall-jet must push radially outward near ground");

    heavy_quad.set_propeller_omega_rad_s(0.0f);
    Vec3 w_off = Aerodynamics::compute_wind_at_point(Vec3{0.0f, 1.5f, 0.0f}, heavy_quad);
    require(w_off.length_sq() < 1e-8f, "Stopped rotors must induce zero wind");

    Drone cf(1, DroneType::CRAZYFLIE, Vec3{0.10f, 1.95f, 0.0f});
    FlockingConfig fcfg;
    fcfg.envelope_scale = 0.0f; // Core-only floor check
    auto res = Aerodynamics::compute_interaction(heavy_quad, cf, fcfg);
    require(res.is_in_propeller_core, "Proximity inside tip span must flag propeller core violation");
}

void test_multi_heavy_quad_no_deadlock() {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    cfg.arena.width = 4.6f;
    cfg.arena.length = 3.46f;
    cfg.arena.height = 1.9f;
    cfg.fleet.num_heavy_quad = 4;
    cfg.fleet.num_bolt = 0;
    cfg.fleet.num_crazyflie = 0;
    cfg.fleet.spawn_seed = 1;
    cfg.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
    cfg.flocking.use_heterogeneous_avoidance = true;

    Swarm swarm(cfg);
    require(swarm.min_inter_drone_distance() > 0.40f, "Multi-HEAVY_QUAD spawn must stay clear of core overlap");
    for (int i = 0; i < 600; ++i) {
        swarm.update(0.01f, cfg);
    }
    require(swarm.min_inter_drone_distance() > 0.25f, "Multi-HEAVY_QUAD VAT must avoid propeller core lock");
}

void test_mirror_stream_mode() {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    cfg.arena.width = 4.6f;
    cfg.arena.length = 3.46f;
    cfg.arena.height = 1.9f;
    cfg.fleet.num_heavy_quad = 0;
    cfg.fleet.num_bolt = 0;
    cfg.fleet.num_crazyflie = 2;
    cfg.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
    cfg.bridge.hardware_synced = true;
    cfg.bridge.mirror_stream = true;

    Swarm swarm(cfg);
    const int id0 = swarm.drones()[0].id();
    const int id1 = swarm.drones()[1].id();
    const Vec3 real0{0.9f, 0.7f, -0.4f};
    const Vec3 real1{-0.9f, 0.7f, 0.4f};
    swarm.drones()[0].set_position(Vec3{-1.8f, 1.2f, 0.0f});  // twin far away from its real drone (20/11 case)

    auto feed = [&](bool lh_ok) {
        swarm.apply_hardware_ground_pose(DroneType::CRAZYFLIE, 0, real0, false, "E1", lh_ok, 4.0f);
        swarm.apply_hardware_ground_pose(DroneType::CRAZYFLIE, 1, real1, false, "E2", lh_ok, 4.0f);
    };
    feed(true);
    swarm.update(0.01f, cfg);
    require(swarm.is_mirrored(id0) && swarm.is_mirrored(id1), "Fresh valid real pose must be mirrored");
    require(swarm.drones()[0].position().distance_to(real0) < 0.01f, "Mirrored twin must sit on its real drone");
    for (int k = 0; k < 50; ++k) {
        if (k % 10 == 0) feed(true);  // 10 Hz Lighthouse
        swarm.update(0.01f, cfg);
        for (int id : {id0, id1}) {
            Vec3 c = swarm.mirror_cmd_velocity(id);
            require(is_finite_vec(c), "Command velocity must be finite");
            require(std::hypot(c.x, c.z) <= Swarm::MIRROR_MAX_SPEED_XZ + 1e-4f, "Horizontal command must be capped");
            require(std::abs(c.y) <= Swarm::MIRROR_MAX_SPEED_Y + 1e-4f, "Vertical command must be capped");
        }
    }
    // Stale pose (no update for > mirror_pose_timeout_s): no longer mirrored, zero command so the bridge holds
    for (int k = 0; k < 40; ++k) swarm.update(0.01f, cfg);
    require(!swarm.is_mirrored(id0), "Stale pose must not be mirrored");
    require(swarm.mirror_cmd_velocity(id0).length() == 0.0f, "Stale pose must give a zero command");
    // Lighthouse not OK: not mirrored even if a pose arrives
    feed(false);
    swarm.update(0.01f, cfg);
    require(!swarm.is_mirrored(id0), "Pose without Lighthouse lock must not be mirrored");
    // Paused simulator: never stream a frozen command
    feed(true);
    swarm.update(0.01f, cfg);
    require(swarm.is_mirrored(id0), "Valid pose mirrored again");
    cfg.state.is_paused = true;
    swarm.update(0.01f, cfg);
    require(!swarm.is_mirrored(id0) && swarm.mirror_cmd_velocity(id0).length() == 0.0f, "Paused sim must not command");
    cfg.state.is_paused = false;
    // Mode off: twin is free (Paris's original behaviour), never mirrored
    cfg.bridge.mirror_stream = false;
    swarm.drones()[0].set_position(Vec3{-1.8f, 1.2f, 0.0f});
    feed(true);
    swarm.update(0.01f, cfg);
    require(!swarm.is_mirrored(id0), "Mirror off must not mirror");
    require(swarm.drones()[0].position().distance_to(real0) > 1.0f, "Mirror off must leave the twin where it was");
}

void test_twins_held_during_bridge_takeoff() {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    cfg.arena.width = 4.6f;
    cfg.arena.length = 3.46f;
    cfg.arena.height = 1.9f;
    cfg.fleet.num_heavy_quad = 0;
    cfg.fleet.num_bolt = 0;
    cfg.fleet.num_crazyflie = 2;
    cfg.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
    cfg.bridge.hardware_synced = true;

    Swarm swarm(cfg);
    const int id0 = swarm.drones()[0].id();
    Vec3 real0{0.88f, 0.05f, 0.40f};
    swarm.apply_hardware_ground_pose(DroneType::CRAZYFLIE, 0, real0, false, "E3", true, 4.0f);

    // Bridge in its takeoff sequence: the twin follows its real drone (climbing), it never runs ahead
    cfg.bridge.hw_taking_off = true;
    for (int k = 0; k < 300; ++k) {  // 3 s
        real0.y = 0.05f + 0.60f * std::min(1.0f, k / 300.0f);
        if (k % 10 == 0) swarm.apply_hardware_ground_pose(DroneType::CRAZYFLIE, 0, real0, false, "E3", true, 4.0f);
        swarm.update(0.01f, cfg);
        require(swarm.drones()[0].position().distance_to(swarm.hardware_real_pose_for(id0)) < 1e-4f,
                "Twin must stay on its real drone during the bridge takeoff");
    }
    // Takeoff sequence over: the twin flies on its own again (original behaviour)
    cfg.bridge.hw_taking_off = false;
    for (int k = 0; k < 300; ++k) swarm.update(0.01f, cfg);
    require(swarm.drones()[0].position().distance_to(real0) > 0.05f, "Twin must be free after the takeoff sequence");
}

void test_settings_and_replay_roundtrip() {
    namespace fs = std::filesystem;
    fs::path tmp = fs::temp_directory_path() / "swarmlab_ctest_tmp";
    fs::create_directories(tmp);
    std::string spath = (tmp / "settings.json").string();
    std::string cpath = (tmp / "replay.csv").string();

    SimulationConfig cfg;
    cfg.flocking.vat_v_flock = 0.62f;
    cfg.bridge.target_port = 9191;
    cfg.display.skip_opening_animation = true;
    require(SettingsManager::save(cfg, spath), "SettingsManager::save must succeed");

    SimulationConfig loaded;
    require(SettingsManager::load(loaded, spath), "SettingsManager::load must succeed");
    require(std::abs(loaded.flocking.vat_v_flock - 0.62f) < 1e-3f, "vat_v_flock roundtrip mismatch");
    require(loaded.bridge.target_port == 9191, "target_port roundtrip mismatch");
    require(loaded.display.skip_opening_animation, "skip_opening_animation roundtrip mismatch");

    HeadlessRunOptions h;
    h.run_name = "ctest_replay";
    h.output_csv = cpath;
    h.duration_s = 1.0f;
    h.log_hz = 20.0f;
    require(ExperimentRunner::run_headless_case(h), "Headless CSV export run must succeed");

    FlightReplayPlayer player;
    require(player.load_csv(cpath), "FlightReplayPlayer must parse exported CSV");
    require(player.frame_count() >= 15 && player.duration() > 0.5f, "Replay frame count/duration too small");

    SimulationConfig rcfg;
    Swarm rswarm(rcfg);
    player.apply_at_time(0.5f, rswarm, rcfg);
    require(rswarm.drones().size() == 5, "Replay must populate all 5 recorded drones");
    for (const auto& d : rswarm.drones()) {
        require(is_finite_vec(d.position()) && d.position().y >= 0.0f, "Replay positions must decode ENU->Sim cleanly");
    }

    std::error_code ec;
    fs::remove_all(tmp, ec);
}

void test_crash_physics() {
    // 1. Mid-air rotor collision between two drones must trigger crash and drop to physical floor (0.04m)
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.fleet.num_heavy_quad = 0;
    cfg.fleet.num_bolt = 0;
    cfg.fleet.num_crazyflie = 2;
    cfg.flocking.aerodynamic_avoidance_weight = 0.0f;
    Swarm swarm(cfg);
    swarm.drones()[0].set_position(Vec3{0.0f, 1.0f, 0.0f});
    swarm.drones()[1].set_position(Vec3{0.03f, 1.0f, 0.0f});
    for (int i = 0; i < 120; ++i) {
        swarm.update(0.01f, cfg);
    }
    require(swarm.drones()[0].is_crashed() && swarm.drones()[1].is_crashed(),
            "Overlapping rotors must trigger physical mid-air crash");
    require(swarm.drones()[0].position().y < 0.08f, "Crashed drone must fall onto the physical floor");
}
} // namespace

int main() {
    test_hover_momentum_conservation();
    test_grounded_particle_silence();
    test_aerodynamics_field_invariants();
    test_multi_heavy_quad_no_deadlock();
    test_settings_and_replay_roundtrip();
    test_mirror_stream_mode();
    test_twins_held_during_bridge_takeoff();
    test_crash_physics();
    std::cout << "[CTest] All 8 SwarmLab regression suites passed.\n";
    return 0;
}
