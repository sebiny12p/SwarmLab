#include "ExperimentRunner.hpp"
#include "Swarm.hpp"
#include "SimulationConfig.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <vector>
#include <filesystem>
#include <algorithm>

namespace swarm {

struct RunStats {
    std::string run_name;
    std::string scenario_category;
    std::string leader_type;
    std::string follower_type;
    float param_offset_m = 0.0f;
    float leader_max_dz_m = 0.0f;
    float leader_max_dx_m = 0.0f;
    float follower_max_dz_m = 0.0f;
    float follower_max_dx_m = 0.0f;
    float max_pos_err_m = 0.0f;
    float rms_pos_err_m = 0.0f;
    float max_tilt_deg = 0.0f;
    float peak_wind_mps = 0.0f;
    float peak_prop_rpm = 0.0f;
    float incursion_time_s = 0.0f;
    bool critical_disturbance = false;
    float envelope_scale = 1.0f;
    float settling_time_s = 0.0f;
    float mean_polarization = 0.0f;
    float min_clearance_m = 999.0f;
    float min_horiz_clearance_m = 999.0f;
    float mean_spread_m = 0.0f;
    float core_violation_time_s = 0.0f;
    float control_effort = 0.0f;
};

static const char* drone_type_str(DroneType t) {
    switch (t) {
        case DroneType::HEAVY_QUAD: return "HEAVY_QUAD";
        case DroneType::BOLT:  return "BOLT";
        default:               return "CRAZYFLIE";
    }
}

static RunStats execute_crossing_run(
    const std::string& output_dir,
    const std::string& run_name,
    const std::string& category,
    ScenarioMode mode,
    DroneType leader_t,
    DroneType follower_t,
    float leader_alt,
    float delta_z,
    float delta_x,
    float sweep_speed = 0.20f,
    float sweep_span = 1.00f,
    bool both_moving = false
) {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    cfg.arena.width = 4.6f;
    cfg.arena.length = 3.46f;
    cfg.arena.height = 2.2f;

    cfg.crossing_scenario.mode = mode;
    cfg.crossing_scenario.leader_altitude_m = leader_alt;
    cfg.crossing_scenario.delta_z_m = delta_z;
    cfg.crossing_scenario.delta_x_m = delta_x;
    cfg.crossing_scenario.sweep_speed_mps = sweep_speed;
    cfg.crossing_scenario.sweep_span_m = sweep_span;
    cfg.crossing_scenario.both_moving_cross = both_moving;

    // In PIR experiments (1 hover + 1 cross), HEAVY_QUAD stays fixed on tripod while generating wake
    cfg.leader.is_anchored = (!both_moving && leader_t == DroneType::HEAVY_QUAD);
    cfg.leader.anchor_height = leader_alt;
    cfg.display.show_particles = false;

    Swarm swarm(cfg);
    swarm.setup_crossing_pair(leader_t, follower_t, cfg);

    std::string csv_path = output_dir + "/" + run_name + ".csv";
    swarm.append_timeseries_csv(csv_path, true);

    float duration = (2.0f * sweep_span) / sweep_speed;
    float dt = 0.01f; // 100 Hz physics integration
    int steps = static_cast<int>(duration / dt);

    RunStats stats;
    stats.run_name = run_name;
    stats.scenario_category = category;
    stats.leader_type = drone_type_str(leader_t);
    stats.follower_type = drone_type_str(follower_t);
    stats.param_offset_m = (mode == ScenarioMode::CROSSING_VERTICAL_CROSSING_1M) ? delta_z : delta_x;

    double sum_sq_err = 0.0;
    double sum_pol = 0.0;
    double sum_spread = 0.0;
    int sample_count = 0;
    float dist_onset_t = -1.0f;
    float last_dist_t = -1.0f;

    for (int s = 0; s < steps; ++s) {
        swarm.update(dt, cfg);
        float cur_t = (s + 1) * dt;

        // Log at 50 Hz (every 2 steps)
        if (s % 2 == 0) {
            swarm.append_timeseries_csv(csv_path, false);
        }

        stats.min_clearance_m = std::min(stats.min_clearance_m, swarm.min_inter_drone_distance());
        stats.min_horiz_clearance_m = std::min(stats.min_horiz_clearance_m, swarm.min_horiz_distance());
        sum_pol += swarm.polarization();
        sum_spread += swarm.mean_inter_drone_distance();

        const auto& drones = swarm.drones();
        if (drones.size() >= 2) {
            const auto& d_lead = drones[0];
            const auto& d_foll = drones[1];

            float l_dz = std::abs(d_lead.position().y - d_lead.reference_position().y);
            float l_dx = std::hypot(d_lead.position().x - d_lead.reference_position().x,
                                    d_lead.position().z - d_lead.reference_position().z);
            float f_dz = std::abs(d_foll.position().y - d_foll.reference_position().y);
            float f_dx = std::hypot(d_foll.position().x - d_foll.reference_position().x,
                                    d_foll.position().z - d_foll.reference_position().z);

            stats.leader_max_dz_m = std::max(stats.leader_max_dz_m, l_dz);
            stats.leader_max_dx_m = std::max(stats.leader_max_dx_m, l_dx);
            stats.follower_max_dz_m = std::max(stats.follower_max_dz_m, f_dz);
            stats.follower_max_dx_m = std::max(stats.follower_max_dx_m, f_dx);

            float err_lead = d_lead.position().distance_to(d_lead.reference_position());
            float err_foll = d_foll.position().distance_to(d_foll.reference_position());
            float max_step_err = std::max(err_lead, err_foll);
            stats.max_pos_err_m = std::max(stats.max_pos_err_m, max_step_err);
            sum_sq_err += max_step_err * max_step_err;
            sample_count++;

            if (max_step_err > 0.030f && dist_onset_t < 0.0f) {
                dist_onset_t = cur_t;
            }
            if (dist_onset_t >= 0.0f && max_step_err > 0.025f) {
                last_dist_t = cur_t;
            }

            for (const auto& d : drones) {
                Vec3 eul = d.euler_deg();
                float tilt = std::hypot(eul.x, eul.y);
                stats.max_tilt_deg = std::max(stats.max_tilt_deg, tilt);
                stats.peak_wind_mps = std::max(stats.peak_wind_mps, d.local_wind_velocity().length());
                stats.peak_prop_rpm = std::max(stats.peak_prop_rpm, d.propeller_rpm());
            }
        }
    }

    stats.rms_pos_err_m = (sample_count > 0) ? static_cast<float>(std::sqrt(sum_sq_err / sample_count)) : 0.0f;
    stats.settling_time_s = (dist_onset_t >= 0.0f) ? std::max(0.0f, last_dist_t - dist_onset_t) : 0.0f;
    stats.mean_polarization = (sample_count > 0) ? static_cast<float>(sum_pol / sample_count) : 0.0f;
    stats.mean_spread_m = (sample_count > 0) ? static_cast<float>(sum_spread / sample_count) : 0.0f;
    stats.incursion_time_s = swarm.cumulative_incursion_time();
    stats.core_violation_time_s = swarm.cumulative_core_violation_time();
    stats.control_effort = swarm.cumulative_control_effort();
    stats.critical_disturbance = (stats.max_pos_err_m > 0.06f || stats.max_tilt_deg > 8.0f);
    return stats;
}

static RunStats execute_vat_flocking_run(
    const std::string& output_dir,
    const std::string& run_name,
    float aero_avoid_weight,
    bool heterogeneous_avoid,
    float envelope_scale = 1.0f
) {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
    cfg.arena.width = 4.6f;
    cfg.arena.length = 3.46f;
    cfg.arena.height = 1.9f;

    cfg.fleet.num_heavy_quad = 1;
    cfg.fleet.num_bolt = 1;
    cfg.fleet.num_crazyflie = 3;

    cfg.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
    cfg.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
    cfg.flocking.aerodynamic_avoidance_weight = aero_avoid_weight;
    cfg.flocking.use_heterogeneous_avoidance = heterogeneous_avoid;
    cfg.flocking.envelope_scale = envelope_scale;
    cfg.display.waypoint_mode = WaypointMode::FIGURE_8;
    cfg.display.show_particles = false;

    Swarm swarm(cfg);
    std::string csv_path = output_dir + "/" + run_name + ".csv";
    swarm.append_timeseries_csv(csv_path, true);

    float duration = 20.0f;
    float dt = 0.01f;
    int steps = static_cast<int>(duration / dt);

    RunStats stats;
    stats.run_name = run_name;
    stats.scenario_category = (std::abs(envelope_scale - 1.0f) < 1e-3f && !run_name.starts_with("vat_flocking_hetero_scale_"))
        ? "VAT_FLOCKING" : "VAT_SCALE_SWEEP";
    stats.leader_type = "HETEROGENEOUS_5";
    stats.follower_type = heterogeneous_avoid ? "HETERO_AVOID" : (aero_avoid_weight > 0.0f ? "HOMO_AVOID" : "NO_AVOID");
    stats.param_offset_m = (stats.scenario_category == "VAT_SCALE_SWEEP") ? envelope_scale : aero_avoid_weight;
    stats.envelope_scale = envelope_scale;

    float min_inter_dist = 999.0f;
    float min_horiz = 999.0f;
    double sum_pol = 0.0;
    double sum_spread = 0.0;
    for (int s = 0; s < steps; ++s) {
        swarm.update(dt, cfg);
        if (s % 4 == 0) {
            swarm.append_timeseries_csv(csv_path, false);
        }
        min_inter_dist = std::min(min_inter_dist, swarm.min_inter_drone_distance());
        min_horiz = std::min(min_horiz, swarm.min_horiz_distance());
        sum_pol += swarm.polarization();
        sum_spread += swarm.mean_inter_drone_distance();
        for (const auto& d : swarm.drones()) {
            Vec3 eul = d.euler_deg();
            stats.max_tilt_deg = std::max(stats.max_tilt_deg, std::hypot(eul.x, eul.y));
            stats.peak_wind_mps = std::max(stats.peak_wind_mps, d.local_wind_velocity().length());
            stats.peak_prop_rpm = std::max(stats.peak_prop_rpm, d.propeller_rpm());
        }
    }

    stats.max_pos_err_m = min_inter_dist; // Kept for backwards compatibility with existing plot script
    stats.min_clearance_m = min_inter_dist;
    stats.min_horiz_clearance_m = min_horiz;
    stats.mean_polarization = static_cast<float>(sum_pol / steps);
    stats.mean_spread_m = static_cast<float>(sum_spread / steps);
    stats.incursion_time_s = swarm.cumulative_incursion_time();
    stats.core_violation_time_s = swarm.cumulative_core_violation_time();
    stats.control_effort = swarm.cumulative_control_effort();
    stats.critical_disturbance = (stats.core_violation_time_s > 0.05f || stats.incursion_time_s > 0.5f);
    return stats;
}

bool ExperimentRunner::run_all_experiments(const std::string& output_dir) {
    std::filesystem::create_directories(output_dir);
    std::vector<RunStats> all_stats;

    std::cout << "================================================================================\n";
    std::cout << "  6-DOF SIMULATOR & HIL SWARM SIMULATOR — AUTOMATED & VAT EXPERIMENT SUITE\n";
    std::cout << "  Output Directory: " << output_dir << "\n";
    std::cout << "================================================================================\n";

    // -------------------------------------------------------------------------
    // 1. SCENARIO A1: Robots Going OVER Each Other at 1m High (Follower above Leader)
    // -------------------------------------------------------------------------
    std::cout << "[1/4] Running Scenario A1: Vertical Over-Crossing at 1.0m high...\n";
    for (float dz : {0.10f, 0.15f, 0.25f, 0.40f}) {
        int cm = static_cast<int>( std::round(dz * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_over_1m_CF_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "OVER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::CRAZYFLIE, DroneType::CRAZYFLIE, 1.0f, dz, 0.0f
        ));
    }
    for (float dz : {0.15f, 0.25f, 0.40f, 0.65f}) {
        int cm = static_cast<int>( std::round(dz * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_over_1m_CF_lead_BOLT_foll_dz" + std::to_string(cm) + "cm",
            "OVER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::CRAZYFLIE, DroneType::BOLT, 1.0f, dz, 0.0f
        ));
    }
    for (float dz : {0.10f, 0.20f, 0.35f}) {
        int cm = static_cast<int>( std::round(dz * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_over_1m_BOLT_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "OVER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::BOLT, DroneType::CRAZYFLIE, 1.0f, dz, 0.0f
        ));
    }
    for (float dz : {0.08f, 0.12f, 0.20f, 0.35f}) {
        int cm = static_cast<int>( std::round(dz * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_over_1m_HEAVY_QUAD_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "OVER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::HEAVY_QUAD, DroneType::CRAZYFLIE, 1.0f, dz, 0.0f
        ));
    }

    // -------------------------------------------------------------------------
    // 2. SCENARIO A2: Robots Going UNDER Each Other (Follower in Leader Downwash)
    // -------------------------------------------------------------------------
    std::cout << "[2/4] Running Scenario A2: Vertical Under-Crossing (Downwash Traverse)...\n";
    for (float dz : {-0.12f, -0.20f, -0.30f, -0.45f}) {
        int cm = static_cast<int>( std::round(std::abs(dz) * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_under_1m_CF_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "UNDER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::CRAZYFLIE, DroneType::CRAZYFLIE, 1.0f, dz, 0.0f
        ));
    }
    for (float dz : {-0.25f, -0.50f, -0.80f, -1.20f}) {
        int cm = static_cast<int>( std::round(std::abs(dz) * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_under_BOLT_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "UNDER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::BOLT, DroneType::CRAZYFLIE, 1.5f, dz, 0.0f
        ));
    }
    for (float dz : {-0.40f, -0.80f, -1.30f, -1.70f}) {
        int cm = static_cast<int>( std::round(std::abs(dz) * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_under_HEAVY_QUAD_lead_CF_foll_dz" + std::to_string(cm) + "cm",
            "UNDER_1M", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
            DroneType::HEAVY_QUAD, DroneType::CRAZYFLIE, 2.0f, dz, 0.0f
        ));
    }

    // -------------------------------------------------------------------------
    // 3. SCENARIO B: Robots Passing Side-by-Side at 1m High
    // -------------------------------------------------------------------------
    std::cout << "[3/4] Running Scenario B: Horizontal Side-by-Side Pass at 1.0m high...\n";
    for (float dx : {0.15f, 0.20f, 0.30f, 0.45f}) {
        int cm = static_cast<int>( std::round(dx * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_side_1m_CF_lead_CF_foll_dx" + std::to_string(cm) + "cm",
            "SIDE_1M", ScenarioMode::CROSSING_HORIZONTAL_PASS_1M,
            DroneType::CRAZYFLIE, DroneType::CRAZYFLIE, 1.0f, 0.0f, dx
        ));
    }
    for (float dx : {0.20f, 0.30f, 0.45f, 0.60f}) {
        int cm = static_cast<int>( std::round(dx * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_side_1m_BOLT_lead_CF_foll_dx" + std::to_string(cm) + "cm",
            "SIDE_1M", ScenarioMode::CROSSING_HORIZONTAL_PASS_1M,
            DroneType::BOLT, DroneType::CRAZYFLIE, 1.0f, 0.0f, dx
        ));
    }
    for (float dx : {0.35f, 0.50f, 0.70f, 0.90f}) {
        int cm = static_cast<int>( std::round(dx * 100.0f) );
        all_stats.push_back(execute_crossing_run(
            output_dir, "crossing_side_1m_HEAVY_QUAD_lead_CF_foll_dx" + std::to_string(cm) + "cm",
            "SIDE_1M", ScenarioMode::CROSSING_HORIZONTAL_PASS_1M,
            DroneType::HEAVY_QUAD, DroneType::CRAZYFLIE, 1.0f, 0.0f, dx
        ));
    }

    // -------------------------------------------------------------------------
    // 4. POST-EXPERIMENTAL: Bonnefond VAT Flocking Model Comparison
    // -------------------------------------------------------------------------
    std::cout << "[4/4] Running Post-Experimental Bonnefond VAT Flocking Models...\n";
    all_stats.push_back(execute_vat_flocking_run(output_dir, "vat_flocking_baseline_no_avoid", 0.0f, false));
    all_stats.push_back(execute_vat_flocking_run(output_dir, "vat_flocking_homogeneous_avoid", 4.5f, false));
    all_stats.push_back(execute_vat_flocking_run(output_dir, "vat_flocking_heterogeneous_avoid", 4.5f, true, 1.0f));

    // Symmetric Both-Moving Crossing Verification Runs
    all_stats.push_back(execute_crossing_run(
        output_dir, "crossing_over_1m_BOLT_lead_CF_foll_both_moving_dz15cm",
        "OVER_1M_BOTH", ScenarioMode::CROSSING_VERTICAL_CROSSING_1M,
        DroneType::BOLT, DroneType::CRAZYFLIE, 1.0f, 0.15f, 0.0f, 0.20f, 1.00f, true
    ));
    all_stats.push_back(execute_crossing_run(
        output_dir, "crossing_side_1m_BOLT_lead_CF_foll_both_moving_dx20cm",
        "SIDE_1M_BOTH", ScenarioMode::CROSSING_HORIZONTAL_PASS_1M,
        DroneType::BOLT, DroneType::CRAZYFLIE, 1.0f, 0.0f, 0.20f, 0.20f, 1.00f, true
    ));

    // Wind Bubble Scale (kappa) Pareto Sweep around Propeller Core Floor
    for (float sc : {0.00f, 0.25f, 0.50f, 1.00f, 1.30f}) {
        int pct = static_cast<int>(std::round(sc * 100.0f));
        char buf[64];
        std::snprintf(buf, sizeof(buf), "vat_flocking_hetero_scale_%03d", pct);
        all_stats.push_back(execute_vat_flocking_run(output_dir, buf, 4.5f, true, sc));
    }

    // Write summary statistics CSV
    std::string summary_path = output_dir + "/disturbance_summary.csv";
    std::ofstream sfile(summary_path);
    if (sfile.is_open()) {
        sfile << "run_name,category,leader_type,follower_type,offset_m,leader_max_dz_m,leader_max_dx_m,"
              << "follower_max_dz_m,follower_max_dx_m,max_pos_err_m,rms_pos_err_m,max_tilt_deg,"
              << "peak_wind_mps,peak_prop_rpm,incursion_time_s,critical_disturbance,"
              << "envelope_scale,settling_time_s,mean_polarization,min_clearance_m,"
              << "min_horiz_clearance_m,mean_spread_m,core_violation_time_s,control_effort\n";
        sfile << std::fixed << std::setprecision(4);
        for (const auto& st : all_stats) {
            sfile << st.run_name << ","
                  << st.scenario_category << ","
                  << st.leader_type << ","
                  << st.follower_type << ","
                  << st.param_offset_m << ","
                  << st.leader_max_dz_m << ","
                  << st.leader_max_dx_m << ","
                  << st.follower_max_dz_m << ","
                  << st.follower_max_dx_m << ","
                  << st.max_pos_err_m << ","
                  << st.rms_pos_err_m << ","
                  << st.max_tilt_deg << ","
                  << st.peak_wind_mps << ","
                  << st.peak_prop_rpm << ","
                  << st.incursion_time_s << ","
                  << (st.critical_disturbance ? 1 : 0) << ","
                  << st.envelope_scale << ","
                  << st.settling_time_s << ","
                  << st.mean_polarization << ","
                  << st.min_clearance_m << ","
                  << st.min_horiz_clearance_m << ","
                  << st.mean_spread_m << ","
                  << st.core_violation_time_s << ","
                  << st.control_effort << "\n";
        }
    }

    std::cout << "================================================================================\n";
    std::cout << "  COMPLETED " << all_stats.size() << " SIMULATION RUNS SUCCESSFULLY!\n";
    std::cout << "  Summary Statistics saved to: " << summary_path << "\n";
    std::cout << "================================================================================\n";
    return true;
}

static DroneType parse_drone_type(const std::string& s) {
    if (s == "heavy_quad" || s == "HEAVY_QUAD") return DroneType::HEAVY_QUAD;
    if (s == "bolt" || s == "BOLT")   return DroneType::BOLT;
    return DroneType::CRAZYFLIE;
}

bool ExperimentRunner::run_headless_case(const HeadlessRunOptions& opts) {
    SimulationConfig cfg;
    cfg.bridge.hil_cmd = HILFlightCommand::FLY;
    cfg.display.show_particles = false;
    cfg.display.waypoint_mode = WaypointMode::FIGURE_8;

    if (opts.cage == "3m") {
        cfg.arena.cage_preset = CagePreset::STANDARD_ROOM;
        cfg.arena.width = 3.0f;
        cfg.arena.length = 3.0f;
        cfg.arena.height = 3.0f;
    } else if (opts.cage == "6m") {
        cfg.arena.cage_preset = CagePreset::STANDARD_ROOM;
        cfg.arena.width = 6.0f;
        cfg.arena.length = 6.0f;
        cfg.arena.height = 2.5f;
    } else {
        cfg.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
        cfg.arena.width = 4.6f;
        cfg.arena.length = 3.46f;
        cfg.arena.height = 1.9f;
    }
    if (opts.custom_width > 0.5f)  cfg.arena.width  = opts.custom_width;
    if (opts.custom_length > 0.5f) cfg.arena.length = opts.custom_length;
    if (opts.custom_height > 0.5f) cfg.arena.height = opts.custom_height;
    if (opts.anchor_leader)        cfg.leader.is_anchored = true;

    cfg.fleet.num_heavy_quad = std::max(0, opts.num_heavy_quad);
    cfg.fleet.num_bolt = std::max(0, opts.num_bolt);
    cfg.fleet.num_crazyflie = std::max(0, opts.num_crazyflie);
    cfg.fleet.spawn_seed = opts.seed;

    cfg.obstacle.enabled = opts.obstacle;

    if (opts.avoid_mode == "none") {
        cfg.flocking.aerodynamic_avoidance_weight = 0.0f;
        cfg.flocking.use_heterogeneous_avoidance = false;
    } else if (opts.avoid_mode == "homo") {
        cfg.flocking.aerodynamic_avoidance_weight = opts.avoid_weight;
        cfg.flocking.use_heterogeneous_avoidance = false;
    } else {
        cfg.flocking.aerodynamic_avoidance_weight = opts.avoid_weight;
        cfg.flocking.use_heterogeneous_avoidance = true;
    }
    cfg.flocking.envelope_scale = opts.envelope_scale;

    bool is_pir = (opts.formation == "crossing_over" || opts.formation == "crossing_side");
    if (opts.formation == "crossing_over") {
        cfg.crossing_scenario.mode = ScenarioMode::CROSSING_VERTICAL_CROSSING_1M;
        cfg.crossing_scenario.delta_z_m = opts.offset_m;
    } else if (opts.formation == "crossing_side") {
        cfg.crossing_scenario.mode = ScenarioMode::CROSSING_HORIZONTAL_PASS_1M;
        cfg.crossing_scenario.delta_x_m = opts.offset_m;
    } else {
        cfg.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        if (opts.formation == "escort") {
            cfg.flocking.formation_mode = FormationMode::ESCORT_RING;
        } else if (opts.formation == "vform") {
            cfg.flocking.formation_mode = FormationMode::V_FORMATION;
        } else if (opts.formation == "free") {
            cfg.flocking.formation_mode = FormationMode::FREE_FLOCKING;
        } else {
            cfg.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
        }
    }

    if (is_pir) {
        cfg.crossing_scenario.leader_altitude_m = 1.0f;
        cfg.crossing_scenario.sweep_speed_mps = std::max(0.05f, opts.sweep_speed);
        cfg.crossing_scenario.sweep_span_m = 1.0f;
        cfg.crossing_scenario.both_moving_cross = opts.both_moving;
        DroneType lt = parse_drone_type(opts.leader_type);
        cfg.leader.is_anchored = (!opts.both_moving && lt == DroneType::HEAVY_QUAD);
    }

    Swarm swarm(cfg);
    if (is_pir) {
        swarm.setup_crossing_pair(parse_drone_type(opts.leader_type), parse_drone_type(opts.follower_type), cfg);
    }

    if (!opts.output_csv.empty()) {
        std::filesystem::path p(opts.output_csv);
        if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
        swarm.append_timeseries_csv(opts.output_csv, true);
    }

    const float dt = 0.01f;
    const int steps = std::max(1, static_cast<int>(std::round(opts.duration_s / dt)));
    const int log_stride = (opts.log_hz > 0.1f && !opts.output_csv.empty())
        ? std::max(1, static_cast<int>(std::round((1.0f / opts.log_hz) / dt))) : 0;

    bool gust_fired = false;
    float min_3d = 999.0f;
    float min_xy = 999.0f;
    float min_z = 999.0f;
    float max_spread = 0.0f;
    float max_err = 0.0f;
    float max_tilt = 0.0f;
    float peak_wind = 0.0f;
    float peak_rpm = 0.0f;
    double sum_sq_err = 0.0;
    double sum_pol = 0.0;
    double sum_spread = 0.0;
    double sum_speed = 0.0;
    float dist_onset_t = -1.0f;
    float last_dist_t = -1.0f;

    for (int s = 0; s < steps; ++s) {
        float cur_t = s * dt;
        if (!gust_fired && opts.gust_at_s >= 0.0f && cur_t >= opts.gust_at_s) {
            cfg.state.gust_timer = 2.5f;
            cfg.state.gust_force_x = 1.6f;
            cfg.state.gust_force_z = 0.8f;
            gust_fired = true;
        }

        swarm.update(dt, cfg);

        if (log_stride > 0 && (s % log_stride == 0)) {
            swarm.append_timeseries_csv(opts.output_csv, false);
        }

        min_3d = std::min(min_3d, swarm.min_inter_drone_distance());
        min_xy = std::min(min_xy, swarm.min_horiz_distance());
        min_z  = std::min(min_z,  swarm.min_vert_distance());
        max_spread = std::max(max_spread, swarm.max_inter_drone_distance());
        sum_pol += swarm.polarization();
        sum_spread += swarm.mean_inter_drone_distance();
        sum_speed += swarm.average_speed();

        float step_err = 0.0f;
        for (const auto& d : swarm.drones()) {
            Vec3 eul = d.euler_deg();
            max_tilt = std::max(max_tilt, std::hypot(eul.x, eul.y));
            peak_wind = std::max(peak_wind, d.local_wind_velocity().length());
            peak_rpm = std::max(peak_rpm, d.propeller_rpm());
            if (is_pir) {
                step_err = std::max(step_err, d.position().distance_to(d.reference_position()));
            }
        }
        if (is_pir) {
            max_err = std::max(max_err, step_err);
            sum_sq_err += step_err * step_err;
            float t_next = (s + 1) * dt;
            if (step_err > 0.030f && dist_onset_t < 0.0f) dist_onset_t = t_next;
            if (dist_onset_t >= 0.0f && step_err > 0.025f) last_dist_t = t_next;
        }
    }

    int n_tot = static_cast<int>(swarm.drones().size());
    float rms_err = static_cast<float>(std::sqrt(sum_sq_err / steps));
    float settle_s = (dist_onset_t >= 0.0f) ? std::max(0.0f, last_dist_t - dist_onset_t) : 0.0f;
    float mean_pol = static_cast<float>(sum_pol / steps);
    float mean_spread = static_cast<float>(sum_spread / steps);
    float avg_spd = static_cast<float>(sum_speed / steps);
    float inc_t = swarm.cumulative_incursion_time();
    float core_t = swarm.cumulative_core_violation_time();
    float effort = swarm.cumulative_control_effort();
    bool crit = (core_t > 0.05f || (is_pir && (max_err > 0.06f || max_tilt > 8.0f)) || (!is_pir && inc_t > 0.5f));

    if (!opts.summary_csv.empty()) {
        std::filesystem::path sp(opts.summary_csv);
        if (sp.has_parent_path()) std::filesystem::create_directories(sp.parent_path());
        bool write_hdr = !std::filesystem::exists(sp) || std::filesystem::file_size(sp) == 0;
        std::ofstream sf(opts.summary_csv, std::ios::app);
        if (!sf.is_open()) return false;
        if (write_hdr) {
            sf << "run_name,formation,avoid_mode,cage,obstacle,gust_at_s,seed,n_heavy_quad,n_bolt,n_cf,n_total,"
               << "duration_s,envelope_scale,avoid_weight,incursion_time_s,core_violation_time_s,"
               << "min_clearance_m,min_horiz_clearance_m,min_vert_clearance_m,mean_spread_m,max_spread_m,"
               << "mean_polarization,max_pos_err_m,rms_pos_err_m,settling_time_s,max_tilt_deg,"
               << "peak_wind_mps,peak_prop_rpm,control_effort,avg_speed_mps,critical_disturbance\n";
        }
        sf << std::fixed << std::setprecision(4)
           << opts.run_name << "," << opts.formation << "," << opts.avoid_mode << "," << opts.cage << ","
           << (opts.obstacle ? 1 : 0) << "," << opts.gust_at_s << "," << opts.seed << ","
           << opts.num_heavy_quad << "," << opts.num_bolt << "," << opts.num_crazyflie << "," << n_tot << ","
           << opts.duration_s << "," << opts.envelope_scale << "," << cfg.flocking.aerodynamic_avoidance_weight << ","
           << inc_t << "," << core_t << ","
           << min_3d << "," << min_xy << "," << min_z << "," << mean_spread << "," << max_spread << ","
           << mean_pol << "," << max_err << "," << rms_err << "," << settle_s << "," << max_tilt << ","
           << peak_wind << "," << peak_rpm << "," << effort << "," << avg_spd << "," << (crit ? 1 : 0) << "\n";
    }

    std::cout << "[Headless] " << opts.run_name
              << " | N=" << n_tot
              << " | mode=" << opts.formation << "/" << opts.avoid_mode
              << " | k=" << opts.envelope_scale
              << " | wake=" << inc_t << "s"
              << " | core=" << core_t << "s"
              << " | min_d=" << min_3d << "m"
              << " | phi=" << mean_pol
              << " | effort=" << effort << "\n";
    return true;
}

} // namespace swarm
