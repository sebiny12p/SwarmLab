#pragma once

#include <string>
#include <vector>
#include "Swarm.hpp"
#include "SimulationConfig.hpp"

namespace swarm {

struct ReplaySample {
    float t = 0.0f;
    int drone_id = 0;
    DroneType type = DroneType::CRAZYFLIE;
    Vec3 pos{0.0f, 0.0f, 0.0f};
    Vec3 ref_pos{0.0f, 0.0f, 0.0f};
    Vec3 vel{0.0f, 0.0f, 0.0f};
    Quat quat{1.0f, 0.0f, 0.0f, 0.0f};
    float prop_omega = 0.0f;
    Vec3 wind{0.0f, 0.0f, 0.0f};
    bool in_wake = false;
    bool in_core = false;
    bool has_real_pose = false;
    Vec3 real_pos{0.0f, 0.0f, 0.0f};
};

struct ReplayFrame {
    float t = 0.0f;
    std::vector<ReplaySample> samples;
};

class FlightReplayPlayer {
public:
    // Scans exports/, experiments/data/, and CWD for SwarmLab time-series CSV files.
    static std::vector<std::string> discover_csv_files(const std::string& app_dir = "");

    // Loads a recorded SwarmLab CSV (converts ENU x,y,z -> simulator x,z,y).
    bool load_csv(const std::string& filepath);
    void clear();

    [[nodiscard]] bool is_loaded() const { return !frames_.empty(); }
    [[nodiscard]] float duration() const { return duration_; }
    [[nodiscard]] float start_time() const { return start_time_; }
    [[nodiscard]] const std::string& filepath() const { return filepath_; }
    [[nodiscard]] size_t frame_count() const { return frames_.size(); }

    // Applies linearly interpolated drone states for timestamp t directly onto Swarm.
    void apply_at_time(float t, Swarm& swarm, SimulationConfig& config) const;

private:
    std::string filepath_;
    float start_time_ = 0.0f;
    float duration_ = 0.0f;
    std::vector<ReplayFrame> frames_;
};

} // namespace swarm
