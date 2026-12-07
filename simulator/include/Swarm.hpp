#pragma once

#include <vector>
#include <deque>
#include <string>
#include <unordered_map>
#include <algorithm>
#include "Drone.hpp"
#include "Arena.hpp"
#include "Aerodynamics.hpp"
#include "SimulationConfig.hpp"

namespace swarm {

class Swarm {
public:
    explicit Swarm(const SimulationConfig& config);

    void reset(const SimulationConfig& config);
    void update(float dt, const SimulationConfig& config);
    void set_fleet_counts(int num_heavy_quad, int num_bolt, int num_crazyflie, bool grounded = false);
    void setup_crossing_pair(DroneType leader_type, DroneType follower_type, const SimulationConfig& config);
    void set_manual_waypoint(const Vec3& wp);
    void apply_hardware_ground_pose(DroneType type, int type_slot, const Vec3& sim_pos, bool hold_on_ground,
                                    const std::string& hw_label = "", bool lh_ok = false, float vbat = 0.0f);
    void clear_hardware_ground_poses();
    void set_replay_hardware_pose(int drone_id, const Vec3& pos);
    void park_all_on_ground();
    void clear_particles() { particles_.clear(); }
    void update_particles(float dt) { particles_.update(dt, drones_, arena_); }
    [[nodiscard]] std::string hardware_label_for(int drone_id) const;
    [[nodiscard]] bool hardware_lh_ok_for(int drone_id) const;
    [[nodiscard]] bool has_hardware_real_pose(int drone_id) const;
    [[nodiscard]] Vec3 hardware_real_pose_for(int drone_id) const;
    [[nodiscard]] float hardware_vbat_for(int drone_id) const;

    // Mirror + stream mode (config.bridge.mirror_stream)
    [[nodiscard]] bool is_mirrored(int drone_id) const;          // twin pinned to a fresh real pose this frame
    [[nodiscard]] Vec3 mirror_cmd_velocity(int drone_id) const;  // commanded velocity (sim frame), zero if not mirrored
    [[nodiscard]] Vec3 hardware_real_velocity_for(int drone_id) const;
    static constexpr float MIRROR_CMD_HORIZON_S = 0.18f;  // = VAT TAU_CTRL, so v + a*T equals the VAT desired velocity
    static constexpr float MIRROR_MAX_SPEED_XZ = 0.45f;   // same cap as the existing hardware pacing
    static constexpr float MIRROR_MAX_SPEED_Y = 0.30f;

    [[nodiscard]] const std::vector<Drone>& drones() const { return drones_; }
    [[nodiscard]] std::vector<Drone>& drones() { return drones_; }
    [[nodiscard]] const Arena& arena() const { return arena_; }
    [[nodiscard]] Arena& arena() { return arena_; }

    [[nodiscard]] Vec3 current_waypoint() const { return waypoint_; }
    [[nodiscard]] int active_incursions() const { return active_incursions_; }
    [[nodiscard]] int active_core_violations() const { return active_core_violations_; }
    [[nodiscard]] float cumulative_incursion_time() const { return cumulative_incursion_time_; }
    [[nodiscard]] float cumulative_core_violation_time() const { return cumulative_core_violation_time_; }
    [[nodiscard]] float cumulative_control_effort() const { return cumulative_control_effort_; }
    [[nodiscard]] float max_thrust_demand() const { return max_thrust_demand_; }
    [[nodiscard]] float average_speed() const;
    [[nodiscard]] float polarization() const;
    [[nodiscard]] float min_inter_drone_distance() const;
    [[nodiscard]] float mean_inter_drone_distance() const;
    [[nodiscard]] float max_inter_drone_distance() const;
    [[nodiscard]] float min_horiz_distance() const;
    [[nodiscard]] float min_vert_distance() const;
    [[nodiscard]] float total_sim_time() const { return total_sim_time_; }

    [[nodiscard]] const AirflowParticleSystem& particle_system() const { return particles_; }
    [[nodiscard]] const std::deque<float>& speed_history() const { return speed_history_; }
    [[nodiscard]] const std::deque<int>& incursion_history() const { return incursion_history_; }
    [[nodiscard]] const std::deque<float>& min_dist_history() const { return min_dist_history_; }
    [[nodiscard]] const std::deque<float>& polarization_history() const { return polarization_history_; }

    bool export_csv(const std::string& filepath) const;
    bool append_timeseries_csv(const std::string& filepath, bool write_header = false) const;

    [[nodiscard]] bool is_in_transition() const { return leader_transition_timer_ < LEADER_TRANSITION_DURATION; }
    [[nodiscard]] float transition_progress() const { return std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.0f, 1.0f); }

private:
    void spawn_fleet(const FleetConfig& fleet_cfg);
    void update_waypoint(float dt, const SimulationConfig& config);
    void reassign_formation_slots(int leader_id, FormationMode mode);

    Vec3 compute_separation(const Drone& drone, const FlockingConfig& cfg) const;
    Vec3 compute_alignment(const Drone& drone, const FlockingConfig& cfg) const;
    Vec3 compute_cohesion(const Drone& drone, const FlockingConfig& cfg) const;
    Vec3 compute_goal_seeking(const Drone& drone, const FlockingConfig& cfg, int leader_id = 0) const;
    Vec3 compute_escort_formation(const Drone& drone, const FlockingConfig& cfg, int leader_id = 0) const;
    Vec3 compute_v_formation(const Drone& drone, const FlockingConfig& cfg, int leader_id = 0) const;
    Vec3 compute_bonnefond_vat(const Drone& drone, const FlockingConfig& cfg, int leader_id = 0) const;

    Arena arena_;
    std::vector<Drone> drones_;
    AirflowParticleSystem particles_;

    Vec3 waypoint_{0.0f, 1.0f, 0.0f};
    float waypoint_timer_ = 0.0f;
    int active_incursions_ = 0;
    int active_core_violations_ = 0;
    float cumulative_incursion_time_ = 0.0f;
    float cumulative_core_violation_time_ = 0.0f;
    float cumulative_control_effort_ = 0.0f;
    float max_thrust_demand_ = 1.0f;
    float total_sim_time_ = 0.0f;

    // Organic leader transition & stable slot mapping
    int active_leader_id_ = -1;
    bool tripod_is_leader_ = false;
    Vec3 tripod_leader_pos_{0.0f, 1.0f, 0.0f};
    FormationMode active_formation_mode_ = FormationMode::ESCORT_RING;
    float leader_transition_timer_ = 2.0f;
    static constexpr float LEADER_TRANSITION_DURATION = 1.8f;
    std::unordered_map<int, Vec3> transition_start_pos_;
    std::unordered_map<int, int> assigned_formation_slots_;
    std::unordered_map<int, Vec3> hw_ground_poses_;
    std::unordered_map<int, Vec3> hw_real_poses_;
    std::unordered_map<int, std::string> hw_labels_;
    std::unordered_map<int, bool> hw_lh_ok_;
    std::unordered_map<int, float> hw_vbats_;
    float hw_sync_timer_ = 0.0f;
    // Mirror + stream mode state. hw_clock_s_ advances with real (unscaled) frame time so pose age is deterministic.
    float hw_clock_s_ = 0.0f;
    std::unordered_map<int, float> hw_real_stamp_;
    std::unordered_map<int, Vec3> hw_real_vel_;
    std::unordered_map<int, Vec3> hw_cmd_vel_;
    std::unordered_map<int, bool> hw_mirrored_;
    [[nodiscard]] bool fresh_real_pose(int drone_id, float timeout_s) const;

    std::deque<float> speed_history_;
    std::deque<int> incursion_history_;
    std::deque<float> min_dist_history_;
    std::deque<float> polarization_history_;
    float history_timer_ = 0.0f;
    static constexpr size_t MAX_HISTORY_SAMPLES = 250;
};

} // namespace swarm
