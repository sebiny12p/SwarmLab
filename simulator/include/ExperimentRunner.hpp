#pragma once

#include <cstdint>
#include <string>

namespace swarm {

struct HeadlessRunOptions {
    std::string run_name = "headless_run";
    std::string output_csv = "";          // Optional per-timestep CSV (empty = skip for fast batch sweeps)
    std::string summary_csv = "";         // Appends 1 summary statistics row (writes header if new)
    int num_heavy_quad = 1;
    int num_bolt = 1;
    int num_crazyflie = 3;
    std::string formation = "vat";        // vat | escort | vform | free | crossing_over | crossing_side
    std::string avoid_mode = "hetero";    // hetero | homo | none
    float envelope_scale = 1.0f;          // Wind bubble scale kappa around propeller core
    float avoid_weight = 4.5f;
    std::string cage = "inria";           // inria | 3m | 6m (overridden when custom dims > 0)
    float custom_width = -1.0f;
    float custom_length = -1.0f;
    float custom_height = -1.0f;
    bool anchor_leader = false;
    bool obstacle = false;
    float gust_at_s = -1.0f;              // If >= 0, triggers 1.6 N wind gust at t = gust_at_s
    float duration_s = 20.0f;
    float log_hz = 25.0f;                 // 0 = no timestep logging
    uint32_t seed = 1;
    // PIR pair parameters (when formation == crossing_over / crossing_side)
    std::string leader_type = "bolt";     // cf | bolt | heavy_quad
    std::string follower_type = "cf";     // cf | bolt | heavy_quad
    float offset_m = -0.22f;
    float sweep_speed = 0.20f;
    bool both_moving = false;
};

class ExperimentRunner {
public:
    // Executes the complete fixed-trajectory wind interaction suite
    // and the Post-Experimental Bonnefond VAT sweep, saving all logs to output_dir.
    static bool run_all_experiments(const std::string& output_dir);

    // Executes a single fully parameterized headless simulation run (no GUI/OpenGL window)
    // and optionally logs time-series CSV and appends a summary row for Monte Carlo sweeps.
    static bool run_headless_case(const HeadlessRunOptions& opts);
};

} // namespace swarm
