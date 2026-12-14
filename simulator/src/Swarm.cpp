#include "Swarm.hpp"
#include <cmath>
#include <random>
#include <algorithm>
#include <fstream>
#include <iomanip>

namespace swarm {

namespace {
// Vasarhelyi / Bonnefond braking curve D_lin_sqrt(x, a, p)
float vel_decay_lin_sqrt(float dist, float p, float acc, float v_max, float r0) {
    float x_eff = dist - r0;
    float vel = x_eff * p;
    if (acc <= 0.0f || p <= 0.0f || vel <= 0.0f) {
        return 0.0f;
    }
    if (vel < acc / p) {
        return std::min(vel, v_max);
    }
    float arg = 2.0f * acc * x_eff - (acc * acc) / (p * p);
    if (arg <= 0.0f) return 0.0f;
    vel = std::sqrt(arg);
    return std::min(vel, v_max);
}
} // anonymous namespace

Swarm::Swarm(const SimulationConfig& config)
    : arena_(config.arena),
      active_leader_id_(config.display.leader_drone_id),
      active_formation_mode_(config.flocking.formation_mode),
      leader_transition_timer_(LEADER_TRANSITION_DURATION) {
    spawn_fleet(config.fleet);
    if (config.bridge.hil_cmd != HILFlightCommand::FLY) {
        park_all_on_ground();
    }
}

void Swarm::reset(const SimulationConfig& config) {
    arena_.set_config(config.arena);
    drones_.clear();
    particles_.clear();
    speed_history_.clear();
    incursion_history_.clear();
    min_dist_history_.clear();
    polarization_history_.clear();
    waypoint_timer_ = 0.0f;
    active_incursions_ = 0;
    active_core_violations_ = 0;
    cumulative_incursion_time_ = 0.0f;
    cumulative_core_violation_time_ = 0.0f;
    cumulative_control_effort_ = 0.0f;
    max_thrust_demand_ = 1.0f;
    history_timer_ = 0.0f;
    total_sim_time_ = 0.0f;
    active_leader_id_ = config.display.leader_drone_id;
    active_formation_mode_ = config.flocking.formation_mode;
    leader_transition_timer_ = LEADER_TRANSITION_DURATION;
    transition_start_pos_.clear();
    assigned_formation_slots_.clear();
    clear_hardware_ground_poses();
    spawn_fleet(config.fleet);
    if (config.bridge.hil_cmd != HILFlightCommand::FLY) {
        park_all_on_ground();
    }
}

void Swarm::set_manual_waypoint(const Vec3& wp) {
    waypoint_ = wp;
    Vec3 dummy_vel{0.0f, 0.0f, 0.0f};
    arena_.clamp_position(waypoint_, dummy_vel);
}

void Swarm::park_all_on_ground() {
    // Deconflict floor positions horizontally so no two drones ever park on top of each other
    for (int iter = 0; iter < 10; ++iter) {
        for (size_t i = 0; i < drones_.size(); ++i) {
            for (size_t j = i + 1; j < drones_.size(); ++j) {
                Vec3 pi = drones_[i].position();
                Vec3 pj = drones_[j].position();
                float r_sep = (drones_[i].profile().arm_length + drones_[i].profile().prop_radius) +
                              (drones_[j].profile().arm_length + drones_[j].profile().prop_radius) + 0.18f;
                float dx = pi.x - pj.x;
                float dz = pi.z - pj.z;
                float d_xz = std::hypot(dx, dz);
                if (d_xz < r_sep) {
                    float ang = (d_xz > 1e-4f) ? std::atan2(dz, dx) : (static_cast<float>(i * 7 + j * 13) * 1.1f);
                    float push = 0.52f * (r_sep - d_xz);
                    pi.x = std::clamp(pi.x + std::cos(ang) * push, arena_.min_x() + 0.25f, arena_.max_x() - 0.25f);
                    pi.z = std::clamp(pi.z + std::sin(ang) * push, arena_.min_z() + 0.25f, arena_.max_z() - 0.25f);
                    pj.x = std::clamp(pj.x - std::cos(ang) * push, arena_.min_x() + 0.25f, arena_.max_x() - 0.25f);
                    pj.z = std::clamp(pj.z - std::sin(ang) * push, arena_.min_z() + 0.25f, arena_.max_z() - 0.25f);
                    drones_[i].set_position(pi);
                    drones_[j].set_position(pj);
                }
            }
        }
    }

    for (auto& d : drones_) {
        Vec3 p = d.position();
        Vec3 ground_p{p.x, 0.05f, p.z};
        d.set_position(ground_p);
        d.set_velocity(Vec3{0.0f, 0.0f, 0.0f});
        d.set_orientation(Quat{1.0f, 0.0f, 0.0f, 0.0f});
        d.set_reference_position(ground_p);
        d.clear_trail();
        d.park_on_ground(ground_p, 1.0f);
    }
}

void Swarm::apply_hardware_ground_pose(DroneType type, int type_slot, const Vec3& sim_pos, bool hold_on_ground,
                                       const std::string& hw_label, bool lh_ok, float vbat) {
    Drone* target = nullptr;
    int seen_type = 0;
    for (auto& d : drones_) {
        if (d.type() == type) {
            if (seen_type == type_slot) {
                target = &d;
                break;
            }
            seen_type++;
        }
    }
    if (!target) return;

    if (!hw_label.empty()) {
        hw_labels_[target->id()] = hw_label;
    }
    hw_lh_ok_[target->id()] = lh_ok;
    if (vbat > 0.5f) {
        hw_vbats_[target->id()] = vbat;
    }
    hw_sync_timer_ = 1.8f;

    if (!lh_ok) return;

    Vec3 clamped{
        std::clamp(sim_pos.x, arena_.min_x() + 0.08f, arena_.max_x() - 0.08f),
        std::clamp(sim_pos.y, 0.05f, arena_.max_y() - 0.08f),
        std::clamp(sim_pos.z, arena_.min_z() + 0.08f, arena_.max_z() - 0.08f)
    };

    // Mirror mode: velocity of the real drone from successive Lighthouse poses (low-pass, Lighthouse is ~10 Hz)
    {
        const int id = target->id();
        auto prev_pose = hw_real_poses_.find(id);
        auto prev_stamp = hw_real_stamp_.find(id);
        if (prev_pose != hw_real_poses_.end() && prev_stamp != hw_real_stamp_.end()) {
            float gap = hw_clock_s_ - prev_stamp->second;
            if (gap > 0.02f && gap < 0.50f) {
                Vec3 v_raw = (clamped - prev_pose->second) / gap;
                v_raw = v_raw.clamped(1.5f);  // reject Lighthouse jumps
                Vec3 v_old = hw_real_vel_.count(id) ? hw_real_vel_[id] : Vec3{0.0f, 0.0f, 0.0f};
                hw_real_vel_[id] = v_old * 0.5f + v_raw * 0.5f;
            } else if (gap >= 0.50f) {
                hw_real_vel_[id] = Vec3{0.0f, 0.0f, 0.0f};  // long gap: do not differentiate across it
            }
        }
        hw_real_stamp_[id] = hw_clock_s_;
    }
    hw_real_poses_[target->id()] = clamped;
    if (hold_on_ground) {
        bool first_snap = (hw_ground_poses_.find(target->id()) == hw_ground_poses_.end());
        hw_ground_poses_[target->id()] = clamped;
        if (first_snap) {
            target->park_on_ground(clamped, 1.0f);
            target->clear_trail();
        }
    }
}

void Swarm::set_replay_hardware_pose(int drone_id, const Vec3& pos) {
    hw_real_poses_[drone_id] = pos;
}

bool Swarm::fresh_real_pose(int drone_id, float timeout_s) const {
    auto it = hw_real_stamp_.find(drone_id);
    if (it == hw_real_stamp_.end() || hw_real_poses_.find(drone_id) == hw_real_poses_.end()) return false;
    return (hw_clock_s_ - it->second) <= timeout_s;
}

bool Swarm::is_mirrored(int drone_id) const {
    auto it = hw_mirrored_.find(drone_id);
    return it != hw_mirrored_.end() && it->second;
}

Vec3 Swarm::mirror_cmd_velocity(int drone_id) const {
    if (!is_mirrored(drone_id)) return Vec3{0.0f, 0.0f, 0.0f};
    auto it = hw_cmd_vel_.find(drone_id);
    return (it != hw_cmd_vel_.end()) ? it->second : Vec3{0.0f, 0.0f, 0.0f};
}

Vec3 Swarm::hardware_real_velocity_for(int drone_id) const {
    auto it = hw_real_vel_.find(drone_id);
    return (it != hw_real_vel_.end()) ? it->second : Vec3{0.0f, 0.0f, 0.0f};
}

void Swarm::clear_hardware_ground_poses() {
    hw_ground_poses_.clear();
    hw_real_poses_.clear();
    hw_real_stamp_.clear();
    hw_real_vel_.clear();
    hw_cmd_vel_.clear();
    hw_mirrored_.clear();
    hw_labels_.clear();
    hw_lh_ok_.clear();
    hw_vbats_.clear();
    hw_sync_timer_ = 0.0f;
}

std::string Swarm::hardware_label_for(int drone_id) const {
    auto it = hw_labels_.find(drone_id);
    return (it != hw_labels_.end()) ? it->second : std::string{};
}

bool Swarm::hardware_lh_ok_for(int drone_id) const {
    auto it = hw_lh_ok_.find(drone_id);
    return (it != hw_lh_ok_.end()) ? it->second : false;
}

bool Swarm::has_hardware_real_pose(int drone_id) const {
    return hw_real_poses_.find(drone_id) != hw_real_poses_.end();
}

Vec3 Swarm::hardware_real_pose_for(int drone_id) const {
    auto it = hw_real_poses_.find(drone_id);
    return (it != hw_real_poses_.end()) ? it->second : Vec3{0.0f, 0.0f, 0.0f};
}

float Swarm::hardware_vbat_for(int drone_id) const {
    auto it = hw_vbats_.find(drone_id);
    return (it != hw_vbats_.end()) ? it->second : 0.0f;
}

void Swarm::setup_crossing_pair(DroneType leader_type, DroneType follower_type, const SimulationConfig& config) {
    drones_.clear();
    particles_.clear();
    speed_history_.clear();
    incursion_history_.clear();
    min_dist_history_.clear();
    polarization_history_.clear();
    total_sim_time_ = 0.0f;
    active_incursions_ = 0;
    active_core_violations_ = 0;
    cumulative_incursion_time_ = 0.0f;
    cumulative_core_violation_time_ = 0.0f;
    cumulative_control_effort_ = 0.0f;

    float h_lead = config.crossing_scenario.leader_altitude_m;
    float span = config.crossing_scenario.sweep_span_m;
    float v_sw = config.crossing_scenario.sweep_speed_mps;

    Vec3 leader_pos{0.0f, h_lead, config.crossing_scenario.both_moving_cross ? span : 0.0f};
    Vec3 leader_vel{0.0f, 0.0f, config.crossing_scenario.both_moving_cross ? -v_sw : 0.0f};

    Vec3 follower_pos{0.0f, h_lead, -span};
    if (config.crossing_scenario.mode == ScenarioMode::CROSSING_VERTICAL_CROSSING_1M) {
        follower_pos = Vec3{0.0f, std::clamp(h_lead + config.crossing_scenario.delta_z_m, 0.15f, arena_.config().height - 0.1f), -span};
    } else if (config.crossing_scenario.mode == ScenarioMode::CROSSING_HORIZONTAL_PASS_1M) {
        if (config.crossing_scenario.both_moving_cross) {
            leader_pos.x = -0.5f * config.crossing_scenario.delta_x_m;
            follower_pos = Vec3{+0.5f * config.crossing_scenario.delta_x_m, h_lead, -span};
        } else {
            follower_pos = Vec3{config.crossing_scenario.delta_x_m, h_lead, -span};
        }
    }

    drones_.emplace_back(0, leader_type, leader_pos, leader_vel);
    drones_.emplace_back(1, follower_type, follower_pos, Vec3{0.0f, 0.0f, v_sw});
}

void Swarm::spawn_fleet(const FleetConfig& fleet_cfg) {
    drones_.clear();
    int id = 0;

    std::mt19937 rng(fleet_cfg.spawn_seed);
    bool custom_seed = (fleet_cfg.spawn_seed != 1337u);
    float span_horiz = std::min(arena_.config().width, arena_.config().length) * 0.35f;
    std::uniform_real_distribution<float> jitter(-span_horiz * 0.4f, span_horiz * 0.4f);
    std::uniform_real_distribution<float> vel_jit(-0.5f, 0.5f);
    std::uniform_real_distribution<float> phase_jit(0.0f, 6.28318f);
    float phase0 = custom_seed ? phase_jit(rng) : 0.0f;

    float mid_y = arena_.config().height * 0.55f;

    // 1. Spawn Heavy HEAVY_QUAD leader(s) (spread across arena when multiple heavy drones spawn)
    Vec3 heavy_quad_center{0.0f, mid_y + 0.2f, 0.0f};
    float heavy_quad_ring_r = (fleet_cfg.num_heavy_quad > 1) ? std::min(arena_.config().width, arena_.config().length) * 0.30f : 0.0f;
    for (int i = 0; i < fleet_cfg.num_heavy_quad; ++i) {
        float ang = phase0 + (6.28318f * i) / std::max(1, fleet_cfg.num_heavy_quad);
        float px = (fleet_cfg.num_heavy_quad > 1) ? (std::cos(ang) * heavy_quad_ring_r + jitter(rng) * 0.15f) : (jitter(rng) * 0.3f);
        float pz = (fleet_cfg.num_heavy_quad > 1) ? (std::sin(ang) * heavy_quad_ring_r + jitter(rng) * 0.15f) : (jitter(rng) * 0.3f);
        Vec3 pos{
            std::clamp(px, arena_.min_x() + 0.35f, arena_.max_x() - 0.35f),
            std::clamp(mid_y + ((fleet_cfg.num_heavy_quad > 1) ? ((i % 2 == 0) ? 0.16f : -0.16f) : 0.20f), 0.55f, arena_.config().height - 0.35f),
            std::clamp(pz, arena_.min_z() + 0.35f, arena_.max_z() - 0.35f)
        };
        Vec3 vel{vel_jit(rng) * 0.2f, 0.0f, vel_jit(rng) * 0.2f};
        drones_.emplace_back(id++, DroneType::HEAVY_QUAD, pos, vel);
        if (i == 0) heavy_quad_center = pos;
    }

    // 2. Spawn Mid-tier Bitcraze Bolts
    float bolt_rad = span_horiz * 0.5f;
    for (int i = 0; i < fleet_cfg.num_bolt; ++i) {
        float angle = (float)i * (2.0f * 3.14159f / std::max(1, fleet_cfg.num_bolt));
        Vec3 pos{std::cos(angle) * bolt_rad + jitter(rng) * 0.3f, mid_y, std::sin(angle) * bolt_rad + jitter(rng) * 0.3f};
        Vec3 vel{vel_jit(rng), 0.0f, vel_jit(rng)};
        drones_.emplace_back(id++, DroneType::BOLT, pos, vel);
    }

    // 3. Spawn Micro Crazyflies in escort formation around the HEAVY_QUAD leader (seeded for Monte Carlo runs)
    float cf_escort_r = std::clamp(0.75f, 0.55f, std::min(arena_.config().width, arena_.config().length) * 0.28f);
    for (int i = 0; i < fleet_cfg.num_crazyflie; ++i) {
        float angle = phase0 + (float)i * (6.28318f / std::max(1, fleet_cfg.num_crazyflie));
        float rad = custom_seed ? (cf_escort_r + std::abs(jitter(rng)) * 0.85f) : cf_escort_r;
        float y_off = custom_seed ? (0.12f + vel_jit(rng) * 0.35f) : 0.12f;
        Vec3 base = (fleet_cfg.num_heavy_quad > 0) ? heavy_quad_center : Vec3{0.0f, mid_y, 0.0f};
        Vec3 pos{
            std::clamp(base.x + std::cos(angle) * rad + (custom_seed ? jitter(rng) * 0.35f : 0.0f),
                       arena_.min_x() + 0.25f, arena_.max_x() - 0.25f),
            std::clamp(base.y + y_off, 0.35f, arena_.config().height - 0.25f),
            std::clamp(base.z + std::sin(angle) * rad + (custom_seed ? jitter(rng) * 0.35f : 0.0f),
                       arena_.min_z() + 0.25f, arena_.max_z() - 0.25f)
        };
        Vec3 vel = custom_seed ? Vec3{vel_jit(rng) * 0.3f, 0.0f, vel_jit(rng) * 0.3f} : Vec3{0.0f, 0.0f, 0.0f};
        drones_.emplace_back(id++, DroneType::CRAZYFLIE, pos, vel);
    }
}

void Swarm::set_fleet_counts(int num_heavy_quad, int num_bolt, int num_crazyflie, bool grounded) {
    auto count_type = [this](DroneType t) {
        int c = 0;
        for (const auto& d : drones_) if (d.type() == t) c++;
        return c;
    };

    int cur_heavy_quad = count_type(DroneType::HEAVY_QUAD);
    int cur_bolt = count_type(DroneType::BOLT);
    int cur_cf = count_type(DroneType::CRAZYFLIE);

    std::mt19937 rng(static_cast<unsigned>(drones_.size() + 42));
    float h_max = arena_.config().height;
    float w_max = arena_.config().width * 0.35f;
    float l_max = arena_.config().length * 0.35f;
    std::uniform_real_distribution<float> jit_x(-w_max, w_max);
    std::uniform_real_distribution<float> jit_z(-l_max, l_max);
    std::uniform_real_distribution<float> jit_v(-0.5f, 0.5f);

    int max_id = 0;
    for (const auto& d : drones_) max_id = std::max(max_id, d.id() + 1);

    // Adjust HEAVY_QUAD
    while (cur_heavy_quad < num_heavy_quad) {
        drones_.emplace_back(max_id++, DroneType::HEAVY_QUAD, Vec3{jit_x(rng), std::clamp(h_max * 0.65f, 0.6f, h_max - 0.3f), jit_z(rng)}, Vec3{jit_v(rng), 0.0f, jit_v(rng)});
        cur_heavy_quad++;
    }
    while (cur_heavy_quad > num_heavy_quad) {
        for (auto it = drones_.rbegin(); it != drones_.rend(); ++it) {
            if (it->type() == DroneType::HEAVY_QUAD) {
                drones_.erase(std::next(it).base());
                cur_heavy_quad--;
                break;
            }
        }
    }

    // Adjust BOLT
    while (cur_bolt < num_bolt) {
        drones_.emplace_back(max_id++, DroneType::BOLT, Vec3{jit_x(rng), std::clamp(h_max * 0.5f, 0.5f, h_max - 0.3f), jit_z(rng)}, Vec3{jit_v(rng), 0.0f, jit_v(rng)});
        cur_bolt++;
    }
    while (cur_bolt > num_bolt) {
        for (auto it = drones_.rbegin(); it != drones_.rend(); ++it) {
            if (it->type() == DroneType::BOLT) {
                drones_.erase(std::next(it).base());
                cur_bolt--;
                break;
            }
        }
    }

    // Adjust CRAZYFLIE
    while (cur_cf < num_crazyflie) {
        drones_.emplace_back(max_id++, DroneType::CRAZYFLIE, Vec3{jit_x(rng), std::clamp(h_max * 0.35f, 0.35f, h_max - 0.3f), jit_z(rng)}, Vec3{jit_v(rng) * 1.5f, 0.0f, jit_v(rng) * 1.5f});
        cur_cf++;
    }
    while (cur_cf > num_crazyflie) {
        for (auto it = drones_.rbegin(); it != drones_.rend(); ++it) {
            if (it->type() == DroneType::CRAZYFLIE) {
                drones_.erase(std::next(it).base());
                cur_cf--;
                break;
            }
        }
    }
    if (grounded) {
        park_all_on_ground();
    }
}

void Swarm::update_waypoint(float dt, const SimulationConfig& config) {
    auto mode = config.display.waypoint_mode;
    if (config.leader.is_anchored) {
        if (mode == WaypointMode::MANUAL_CLICK) {
            waypoint_.y = config.leader.anchor_height;
        } else {
            waypoint_ = Vec3{0.0f, config.leader.anchor_height, 0.0f};
        }
        float wp_rate = config.bridge.hardware_synced ? 0.16f : 0.40f;
        waypoint_timer_ += dt * wp_rate;
        return;
    }

    if (mode == WaypointMode::MANUAL_CLICK) {
        waypoint_.x = std::clamp(waypoint_.x, arena_.min_x() + 0.25f, arena_.max_x() - 0.25f);
        waypoint_.y = std::clamp(waypoint_.y, 0.35f, arena_.config().height - 0.25f);
        waypoint_.z = std::clamp(waypoint_.z, arena_.min_z() + 0.25f, arena_.max_z() - 0.25f);
        return;
    }

    float wp_rate = config.bridge.hardware_synced ? 0.16f : 0.40f;
    waypoint_timer_ += dt * wp_rate;

    float scale_x = arena_.config().width * 0.30f;
    float scale_z = arena_.config().length * 0.30f;
    float base_y = arena_.config().height * 0.55f;
    float span_y = arena_.config().height * 0.15f;

    if (mode == WaypointMode::FIGURE_8) {
        waypoint_.x = scale_x * std::sin(waypoint_timer_);
        waypoint_.z = scale_z * std::sin(waypoint_timer_ * 2.0f) * 0.5f;
        waypoint_.y = base_y + span_y * std::cos(waypoint_timer_ * 1.3f);
    } else if (mode == WaypointMode::CIRCLE) {
        waypoint_.x = scale_x * std::cos(waypoint_timer_ * 0.8f);
        waypoint_.z = scale_z * std::sin(waypoint_timer_ * 0.8f);
        waypoint_.y = base_y + span_y * std::sin(waypoint_timer_ * 1.2f);
    } else if (mode == WaypointMode::HOVER_CENTER) {
        waypoint_ = Vec3{0.0f, base_y, 0.0f};
    }
}

void Swarm::reassign_formation_slots(int leader_id, FormationMode mode) {
    active_leader_id_ = leader_id;
    active_formation_mode_ = mode;
    leader_transition_timer_ = 0.0f;

    transition_start_pos_.clear();
    for (const auto& d : drones_) {
        transition_start_pos_[d.id()] = d.position();
    }

    assigned_formation_slots_.clear();

    const Drone* leader = nullptr;
    for (const auto& d : drones_) {
        if (d.id() == leader_id) {
            leader = &d;
            break;
        }
    }
    if (!leader) {
        for (const auto& d : drones_) {
            if (d.type() == DroneType::HEAVY_QUAD) {
                leader = &d;
                break;
            }
        }
    }
    if (!leader && !drones_.empty()) leader = &drones_.front();
    if (!leader) return;

    std::vector<int> follower_ids;
    for (const auto& d : drones_) {
        if (d.id() == leader->id()) continue;
        follower_ids.push_back(d.id());
    }

    int follower_total = static_cast<int>(follower_ids.size());
    if (follower_total == 0) return;

    std::vector<Vec3> candidate_slots(follower_total);

    if (mode == FormationMode::V_FORMATION) {
        Vec3 fwd = leader->velocity().normalized();
        if (fwd.length_sq() < 0.1f) fwd = Vec3{1.0f, 0.0f, 0.0f};
        Vec3 right = fwd.cross(Vec3{0.0f, 1.0f, 0.0f}).normalized();

        for (int k = 0; k < follower_total; ++k) {
            int tier = (k / 2) + 1;
            float side = (k % 2 == 0) ? 1.0f : -1.0f;
            candidate_slots[k] = leader->position() - fwd * (tier * 0.85f) + right * (side * tier * 0.90f);
        }
    } else {
        float escort_radius = 0.85f;
        for (int k = 0; k < follower_total; ++k) {
            float slot_angle = static_cast<float>(k) * (6.2831853f / follower_total) + waypoint_timer_ * 0.32f;
            candidate_slots[k] = leader->position() + Vec3{
                std::cos(slot_angle) * escort_radius,
                0.0f,
                std::sin(slot_angle) * escort_radius
            };
        }
    }

    if (follower_total <= 6) {
        std::vector<int> perm(follower_total);
        for (int i = 0; i < follower_total; ++i) perm[i] = i;

        std::vector<int> best_perm = perm;
        float min_cost = 1e9f;

        do {
            float cost = 0.0f;
            for (int i = 0; i < follower_total; ++i) {
                Vec3 cur_pos = transition_start_pos_[follower_ids[i]];
                cost += cur_pos.distance_sq_to(candidate_slots[perm[i]]);
            }
            if (cost < min_cost) {
                min_cost = cost;
                best_perm = perm;
            }
        } while (std::next_permutation(perm.begin(), perm.end()));

        for (int i = 0; i < follower_total; ++i) {
            assigned_formation_slots_[follower_ids[i]] = best_perm[i];
        }
    } else {
        std::vector<bool> slot_taken(follower_total, false);
        for (int fid : follower_ids) {
            Vec3 cur_pos = transition_start_pos_[fid];
            int best_k = 0;
            float min_dist = 1e9f;
            for (int k = 0; k < follower_total; ++k) {
                if (!slot_taken[k]) {
                    float d = cur_pos.distance_sq_to(candidate_slots[k]);
                    if (d < min_dist) {
                        min_dist = d;
                        best_k = k;
                    }
                }
            }
            slot_taken[best_k] = true;
            assigned_formation_slots_[fid] = best_k;
        }
    }
}

Vec3 Swarm::compute_separation(const Drone& drone, const FlockingConfig& cfg) const {
    Vec3 steer{0.0f, 0.0f, 0.0f};
    int count = 0;

    for (const auto& other : drones_) {
        if (drone.id() == other.id()) continue;

        float dist = drone.position().distance_to(other.position());
        float kappa = std::clamp(cfg.envelope_scale, 0.00f, 2.00f);
        float r_blade_core = (drone.profile().arm_length + drone.profile().prop_radius) +
                             (other.profile().arm_length + other.profile().prop_radius) + 0.04f;
        float extra_buf = (cfg.aerodynamic_avoidance_weight <= 0.05f) ? 0.0f : (0.12f * kappa);
        float r_sep = std::max(0.16f, r_blade_core + extra_buf);

        if (dist > 1e-4f && dist < r_sep) {
            // Avoid double-counting outer aerodynamic repulsion when Aerodynamics::compute_interaction is active
            if (cfg.aerodynamic_avoidance_weight > 0.05f && dist > r_blade_core) continue;
            Vec3 diff = (drone.position() - other.position()).normalized();
            float urgency = (r_sep - dist) / r_sep;
            float force_factor = urgency * urgency * drone.profile().mass_kg * 14.0f * cfg.separation_weight;
            steer += diff * force_factor;
            count++;
        }
    }

    if (count > 0) {
        return steer.clamped(drone.profile().max_force * 1.5f);
    }
    return Vec3{0.0f, 0.0f, 0.0f};
}

Vec3 Swarm::compute_alignment(const Drone& drone, const FlockingConfig& cfg) const {
    Vec3 avg_vel{0.0f, 0.0f, 0.0f};
    int count = 0;

    for (const auto& other : drones_) {
        if (drone.id() == other.id()) continue;

        float dist = drone.position().distance_to(other.position());
        if (dist > 1e-4f && dist < cfg.neighbor_radius) {
            avg_vel += other.velocity();
            count++;
        }
    }

    if (count > 0) {
        avg_vel /= static_cast<float>(count);
        Vec3 steer = (avg_vel - drone.velocity()) * (drone.profile().mass_kg * 3.0f * cfg.alignment_weight);
        return steer.clamped(drone.profile().max_force * 0.70f);
    }
    return Vec3{0.0f, 0.0f, 0.0f};
}

Vec3 Swarm::compute_cohesion(const Drone& drone, const FlockingConfig& cfg) const {
    Vec3 center{0.0f, 0.0f, 0.0f};
    int count = 0;

    for (const auto& other : drones_) {
        if (drone.id() == other.id()) continue;

        float dist = drone.position().distance_to(other.position());
        if (dist > 1e-4f && dist < cfg.neighbor_radius) {
            center += other.position();
            count++;
        }
    }

    if (count > 0) {
        center /= static_cast<float>(count);
        Vec3 to_center = center - drone.position();
        float dist_c = to_center.length();
        float kappa = std::clamp(cfg.envelope_scale, 0.00f, 2.00f);
        float w_ratio = std::clamp(cfg.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
        float eff_scale = (cfg.aerodynamic_avoidance_weight <= 0.01f) ? 0.0f : (kappa * (0.55f + 0.45f * w_ratio));
        float coh_deadzone = 0.22f + 0.42f * eff_scale;
        if (dist_c > coh_deadzone) {
            Vec3 desired = to_center.normalized() * (drone.profile().max_speed * 0.6f);
            Vec3 steer = (desired - drone.velocity()) * (drone.profile().mass_kg * 2.5f * cfg.cohesion_weight);
            return steer.clamped(drone.profile().max_force * 0.65f);
        }
    }
    return Vec3{0.0f, 0.0f, 0.0f};
}

// Bonnefond, Simonin, Guerin-Lassous (IROS 2021) VAT Model (Vasarhelyi + Attraction)
// Updated with Drone-Type-Specific Heterogeneous Avoidance
Vec3 Swarm::compute_bonnefond_vat(const Drone& drone, const FlockingConfig& cfg, int leader_id) const {
    // 1. Self-propulsion term: v_i^spp = v^flock * (v_i / |v_i|)
    Vec3 v_dir = drone.velocity().normalized();
    if (v_dir.length_sq() < 1e-4f) {
        v_dir = (waypoint_ - drone.position()).normalized();
    }
    Vec3 v_spp = v_dir * cfg.vat_v_flock;

    // 2. Half-spring Repulsion (v_i^rep), Half-spring Attraction (v_i^att), and Viscous Friction Alignment (v_i^frict)
    Vec3 v_rep{0.0f, 0.0f, 0.0f};
    Vec3 v_att{0.0f, 0.0f, 0.0f};
    Vec3 v_frict{0.0f, 0.0f, 0.0f};

    for (const auto& other : drones_) {
        if (drone.id() == other.id()) continue;

        Vec3 diff_ij = drone.position() - other.position();
        float q_ij = diff_ij.length();
        if (q_ij < 1e-4f || q_ij > cfg.neighbor_radius) continue;

        Vec3 u_ij = diff_ij / q_ij;

        float kappa = std::clamp(cfg.envelope_scale, 0.00f, 2.00f);
        float w_ratio = std::clamp(cfg.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
        float eff_scale = (cfg.aerodynamic_avoidance_weight <= 0.01f) ? 0.0f : (kappa * (0.55f + 0.45f * w_ratio));

        // Unified repulsion: when aerodynamic avoidance is active, it handles both the inner propeller
        // safety core and scaled wind envelope. When aero avoid is OFF, keep physical propeller core only.
        float r_blade_core = (drone.profile().arm_length + drone.profile().prop_radius) +
                             (other.profile().arm_length + other.profile().prop_radius) + 0.04f;
        if (cfg.aerodynamic_avoidance_weight <= 0.01f) {
            if (q_ij < r_blade_core) {
                v_rep += u_ij * (cfg.vat_p_rep * 1.4f * (r_blade_core - q_ij));
            }
        }

        // Half-spring attraction anchored outside the propeller core + scaled wind bubble
        float r_avoid_base = cfg.use_heterogeneous_avoidance ? other.profile().avoid_radius_xy : 0.32f;
        float r_eff_att = r_blade_core + eff_scale * std::max(0.08f, (r_avoid_base * 1.35f) - r_blade_core);
        float r0_att_j = std::max(cfg.vat_r0_att * (0.35f + 0.65f * eff_scale), r_eff_att + 0.14f);
        if (q_ij > r0_att_j) {
            v_att += (-u_ij) * (cfg.vat_p_att * (q_ij - r0_att_j));
        }

        // Viscous velocity alignment / friction (Vasarhelyi braking curve)
        Vec3 v_diff = other.velocity() - drone.velocity();
        float v_ij = v_diff.length();
        if (v_ij > 1e-4f) {
            float v_allow = std::max(
                cfg.vat_v_frict,
                vel_decay_lin_sqrt(q_ij, cfg.vat_p_frict, cfg.vat_acc_frict, drone.profile().max_speed, cfg.vat_r0_frict)
            );
            if (v_ij > v_allow) {
                v_frict += (v_diff / v_ij) * (cfg.vat_c_frict * (v_ij - v_allow));
            }
        }
    }

    // 3. Soft navigational guidance toward arena waypoint so the flock explores the cage cohesively
    Vec3 to_wp = waypoint_ - drone.position();
    // Heterogeneous altitude stratification: lighter followers bias slightly higher than HEAVY_QUAD/Bolt
    if (drone.type() == DroneType::CRAZYFLIE && cfg.use_heterogeneous_avoidance) {
        to_wp.y += 0.18f;
    } else if (drone.type() == DroneType::HEAVY_QUAD && cfg.use_heterogeneous_avoidance) {
        to_wp.y -= 0.12f;
    }
    Vec3 v_nav = to_wp.clamped(0.55f) * 0.85f;

    // Combine desired VAT velocity (Bonnefond Eq. 8)
    Vec3 v_desired = v_spp + v_rep + v_att + v_frict + v_nav;
    v_desired = v_desired.clamped(drone.profile().max_speed * 0.65f);

    // Relaxation velocity controller (Bonnefond Eq. 4): a_i = (v_i^d - v_i) / tau_CTRL
    constexpr float TAU_CTRL = 0.18f;
    Vec3 accel_cmd = (v_desired - drone.velocity()) / TAU_CTRL;
    Vec3 force_cmd = accel_cmd * drone.profile().mass_kg;
    return force_cmd.clamped(drone.profile().max_force);
}

Vec3 Swarm::compute_escort_formation(const Drone& drone, const FlockingConfig& cfg, int leader_id) const {
    Drone tripod_leader(-99, DroneType::HEAVY_QUAD, tripod_leader_pos_);
    const Drone* leader = nullptr;
    if (tripod_is_leader_ && leader_id == -99) {
        leader = &tripod_leader;
    } else {
        for (const auto& d : drones_) {
            if (d.id() == leader_id) {
                leader = &d;
                break;
            }
        }
    }
    if (!leader) {
        for (const auto& d : drones_) {
            if (d.type() == DroneType::HEAVY_QUAD) {
                leader = &d;
                break;
            }
        }
    }
    if (!leader && !drones_.empty()) leader = &drones_.front();

    if (!leader || drone.id() == leader->id()) {
        Vec3 lead_target = waypoint_;
        if (leader_transition_timer_ < LEADER_TRANSITION_DURATION) {
            float tau = std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.0f, 1.0f);
            float s = tau * tau * tau * (tau * (tau * 6.0f - 15.0f) + 10.0f);
            auto it = transition_start_pos_.find(drone.id());
            Vec3 start_pos = (it != transition_start_pos_.end()) ? it->second : drone.position();
            lead_target = start_pos * (1.0f - s) + waypoint_ * s;
        }

        Vec3 to_wp = lead_target - drone.position();
        float dist = to_wp.length();
        float slowing_dist = 0.65f;
        float s_ratio = std::clamp(dist / slowing_dist, 0.0f, 1.0f);
        float speed_factor = 0.5f * (1.0f - std::cos(3.14159265f * s_ratio));
        float speed = drone.profile().max_speed * speed_factor;
        Vec3 desired = (dist > 1e-4f) ? (to_wp.normalized() * speed) : Vec3{0.0f, 0.0f, 0.0f};
        Vec3 steer = (desired - drone.velocity()) * (drone.profile().mass_kg * 4.5f * cfg.goal_weight);
        return steer.clamped(drone.profile().max_force);
    }

    int follower_total = 0;
    for (const auto& d : drones_) {
        if (d.id() != leader->id()) follower_total++;
    }

    auto slot_it = assigned_formation_slots_.find(drone.id());
    int follower_slot = (slot_it != assigned_formation_slots_.end()) ? slot_it->second : 0;

    float arena_min_dim = std::min(arena_.config().width, arena_.config().length);
    float max_room_radius = arena_min_dim * 0.32f;

    float escort_radius = 0.65f;
    float alt_offset = 0.0f;

    if (drone.type() == DroneType::HEAVY_QUAD) {
        escort_radius = std::clamp(1.15f, 0.85f, max_room_radius);
        alt_offset = -0.22f;
    } else if (drone.type() == DroneType::BOLT) {
        if (leader->type() == DroneType::HEAVY_QUAD) {
            escort_radius = std::clamp(0.85f, 0.65f, max_room_radius);
            alt_offset = 0.14f;
        } else if (leader->type() == DroneType::CRAZYFLIE) {
            escort_radius = std::clamp(0.80f, 0.60f, max_room_radius);
            alt_offset = -0.15f;
        } else {
            escort_radius = std::clamp(0.65f, 0.50f, max_room_radius);
            alt_offset = 0.06f;
        }
    } else {
        if (leader->type() == DroneType::HEAVY_QUAD) {
            escort_radius = std::clamp(0.85f, 0.65f, max_room_radius);
            alt_offset = 0.16f;
        } else if (leader->type() == DroneType::BOLT) {
            escort_radius = std::clamp(0.65f, 0.50f, max_room_radius);
            alt_offset = 0.12f;
        } else {
            escort_radius = std::clamp(0.55f, 0.40f, max_room_radius);
            alt_offset = (follower_slot % 2 == 0) ? 0.05f : -0.05f;
        }
    }

    float slot_angle = static_cast<float>(follower_slot) * (6.2831853f / std::max(1, follower_total)) + waypoint_timer_ * 0.32f;

    float kappa = std::clamp(cfg.envelope_scale, 0.00f, 2.00f);
    float w_ratio = std::clamp(cfg.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
    float eff_scale = kappa * (0.55f + 0.45f * w_ratio);

    // Scale escort standoff radius dynamically with Wind Bubble Scale and Wake Avoidance Gain Weight
    if (cfg.aerodynamic_avoidance_weight <= 0.05f) {
        escort_radius = 0.20f + 0.14f * std::sin(waypoint_timer_ * 1.6f + follower_slot);
        alt_offset = (follower_slot % 2 == 0) ? -0.34f : -0.22f;
    } else {
        escort_radius = std::clamp(escort_radius * (0.40f + 0.60f * eff_scale), 0.22f, max_room_radius * 1.25f);
    }

    Vec3 ideal_slot = leader->position() + Vec3{
        std::cos(slot_angle) * escort_radius,
        alt_offset,
        std::sin(slot_angle) * escort_radius
    };
    ideal_slot.x = std::clamp(ideal_slot.x, arena_.min_x() + 0.30f, arena_.max_x() - 0.30f);
    ideal_slot.y = std::clamp(ideal_slot.y, arena_.min_y() + 0.10f, arena_.max_y() - 0.25f);
    ideal_slot.z = std::clamp(ideal_slot.z, arena_.min_z() + 0.30f, arena_.max_z() - 0.30f);

    Vec3 target_slot = ideal_slot;
    if (leader_transition_timer_ < LEADER_TRANSITION_DURATION) {
        float tau = std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.0f, 1.0f);
        float s = tau * tau * tau * (tau * (tau * 6.0f - 15.0f) + 10.0f);
        auto start_it = transition_start_pos_.find(drone.id());
        Vec3 start_pos = (start_it != transition_start_pos_.end()) ? start_it->second : drone.position();
        target_slot = start_pos * (1.0f - s) + ideal_slot * s;
    }

    Vec3 to_slot = target_slot - drone.position();
    float dist = to_slot.length();
    float slowing_dist = 0.75f;
    float s_ratio = std::clamp(dist / slowing_dist, 0.0f, 1.0f);
    float speed_factor = 0.5f * (1.0f - std::cos(3.14159265f * s_ratio));

    Vec3 desired_vel = (dist > 1e-4f) ? (to_slot.normalized() * (drone.profile().max_speed * speed_factor)) : Vec3{0.0f, 0.0f, 0.0f};

    float v_blend = (leader_transition_timer_ < LEADER_TRANSITION_DURATION) ?
                    std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.2f, 1.0f) : 1.0f;
    desired_vel += leader->velocity() * (0.85f * v_blend);
    desired_vel = desired_vel.clamped(drone.profile().max_speed);

    Vec3 steer = (desired_vel - drone.velocity()) * (drone.profile().mass_kg * 5.0f * cfg.goal_weight);
    float force_scale = (leader_transition_timer_ < LEADER_TRANSITION_DURATION) ? 0.85f : 1.0f;
    return steer.clamped(drone.profile().max_force * force_scale);
}

Vec3 Swarm::compute_v_formation(const Drone& drone, const FlockingConfig& cfg, int leader_id) const {
    Drone tripod_leader(-99, DroneType::HEAVY_QUAD, tripod_leader_pos_);
    const Drone* leader = nullptr;
    if (tripod_is_leader_ && leader_id == -99) {
        leader = &tripod_leader;
    } else {
        for (const auto& d : drones_) {
            if (d.id() == leader_id) {
                leader = &d;
                break;
            }
        }
    }
    if (!leader) {
        for (const auto& d : drones_) {
            if (d.type() == DroneType::HEAVY_QUAD) {
                leader = &d;
                break;
            }
        }
    }
    if (!leader && !drones_.empty()) leader = &drones_.front();

    if (!leader || drone.id() == leader->id()) {
        Vec3 lead_target = waypoint_;
        if (leader_transition_timer_ < LEADER_TRANSITION_DURATION) {
            float tau = std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.0f, 1.0f);
            float s = tau * tau * tau * (tau * (tau * 6.0f - 15.0f) + 10.0f);
            auto it = transition_start_pos_.find(drone.id());
            Vec3 start_pos = (it != transition_start_pos_.end()) ? it->second : drone.position();
            lead_target = start_pos * (1.0f - s) + waypoint_ * s;
        }

        Vec3 to_wp = lead_target - drone.position();
        float dist = to_wp.length();
        float slowing_dist = 0.65f;
        float s_ratio = std::clamp(dist / slowing_dist, 0.0f, 1.0f);
        float speed_factor = 0.5f * (1.0f - std::cos(3.14159265f * s_ratio));
        float speed = drone.profile().max_speed * speed_factor;
        Vec3 desired = (dist > 1e-4f) ? (to_wp.normalized() * speed) : Vec3{0.0f, 0.0f, 0.0f};
        Vec3 steer = (desired - drone.velocity()) * (drone.profile().mass_kg * 4.5f * cfg.goal_weight);
        return steer.clamped(drone.profile().max_force);
    }

    Vec3 fwd = (leader->velocity().length_sq() > 0.04f)
        ? leader->velocity().normalized()
        : (waypoint_ - leader->position()).normalized();
    if (fwd.length_sq() < 0.05f) fwd = Vec3{1.0f, 0.0f, 0.0f};
    Vec3 right = fwd.cross(Vec3{0.0f, 1.0f, 0.0f}).normalized();

    auto slot_it = assigned_formation_slots_.find(drone.id());
    int follower_slot = (slot_it != assigned_formation_slots_.end()) ? slot_it->second : 0;

    float safe_half_span = std::max(0.75f, std::min(arena_.config().width, arena_.config().length) * 0.38f);
    int max_tiers_per_layer = std::max(1, static_cast<int>(std::floor(safe_half_span / 0.50f)));
    int slots_per_layer = 2 * max_tiers_per_layer;
    int layer = follower_slot / slots_per_layer;
    int slot_in_layer = follower_slot % slots_per_layer;

    int tier = (slot_in_layer / 2) + 1;
    float side = (slot_in_layer % 2 == 0) ? 1.0f : -1.0f;
    float kappa = std::clamp(cfg.envelope_scale, 0.00f, 2.00f);
    float w_ratio = std::clamp(cfg.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
    float eff_scale = (cfg.aerodynamic_avoidance_weight <= 0.05f) ? 0.25f : (kappa * (0.55f + 0.45f * w_ratio));
    float spacing_scale = std::clamp(0.40f + 0.60f * eff_scale, 0.28f, 1.55f);
    float spacing_back = std::min(0.85f, safe_half_span / static_cast<float>(max_tiers_per_layer)) * spacing_scale;
    float spacing_side = std::min(0.90f, safe_half_span / static_cast<float>(max_tiers_per_layer)) * spacing_scale;

    float base_alt = (drone.type() == DroneType::HEAVY_QUAD) ? -0.20f : (leader->type() == DroneType::HEAVY_QUAD ? 0.14f : 0.0f);
    float alt_offset = base_alt + static_cast<float>(layer) * 0.24f;
    Vec3 ideal_slot = leader->position() - fwd * (tier * spacing_back) + right * (side * tier * spacing_side) + Vec3{0.0f, alt_offset, 0.0f};
    ideal_slot.x = std::clamp(ideal_slot.x, arena_.min_x() + 0.45f, arena_.max_x() - 0.45f);
    ideal_slot.y = std::clamp(ideal_slot.y, arena_.min_y() + 0.18f, arena_.max_y() - 0.28f);
    ideal_slot.z = std::clamp(ideal_slot.z, arena_.min_z() + 0.45f, arena_.max_z() - 0.45f);

    Vec3 target_slot = ideal_slot;
    if (leader_transition_timer_ < LEADER_TRANSITION_DURATION) {
        float tau = std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.0f, 1.0f);
        float s = tau * tau * tau * (tau * (tau * 6.0f - 15.0f) + 10.0f);
        auto start_it = transition_start_pos_.find(drone.id());
        Vec3 start_pos = (start_it != transition_start_pos_.end()) ? start_it->second : drone.position();
        target_slot = start_pos * (1.0f - s) + ideal_slot * s;
    }

    Vec3 to_slot = target_slot - drone.position();
    float dist = to_slot.length();
    float slowing_dist = 0.75f;
    float s_ratio = std::clamp(dist / slowing_dist, 0.0f, 1.0f);
    float speed_factor = 0.5f * (1.0f - std::cos(3.14159265f * s_ratio));

    Vec3 desired_vel = (dist > 1e-4f) ? (to_slot.normalized() * (drone.profile().max_speed * speed_factor)) : Vec3{0.0f, 0.0f, 0.0f};
    float v_blend = (leader_transition_timer_ < LEADER_TRANSITION_DURATION) ?
                    std::clamp(leader_transition_timer_ / LEADER_TRANSITION_DURATION, 0.2f, 1.0f) : 1.0f;
    desired_vel += leader->velocity() * (0.85f * v_blend);
    desired_vel = desired_vel.clamped(drone.profile().max_speed);

    Vec3 steer = (desired_vel - drone.velocity()) * (drone.profile().mass_kg * 5.0f * cfg.goal_weight);
    float force_scale = (leader_transition_timer_ < LEADER_TRANSITION_DURATION) ? 0.85f : 1.0f;
    return steer.clamped(drone.profile().max_force * force_scale);
}

Vec3 Swarm::compute_goal_seeking(const Drone& drone, const FlockingConfig& cfg, int leader_id) const {
    if (cfg.formation_mode == FormationMode::BONNEFOND_VAT) {
        return compute_bonnefond_vat(drone, cfg, leader_id);
    } else if (cfg.formation_mode == FormationMode::ESCORT_RING) {
        return compute_escort_formation(drone, cfg, leader_id);
    } else if (cfg.formation_mode == FormationMode::V_FORMATION) {
        return compute_v_formation(drone, cfg, leader_id);
    }

    Vec3 target = waypoint_;
    Vec3 to_target = target - drone.position();
    float dist = to_target.length();
    float speed_factor = std::clamp(dist / 0.65f, 0.15f, 1.0f);
    float speed = drone.profile().max_speed * 0.70f * speed_factor;
    if (drone.type() != DroneType::HEAVY_QUAD) speed *= 0.90f;

    Vec3 desired = (dist > 1e-4f) ? (to_target.normalized() * speed) : Vec3{0.0f, 0.0f, 0.0f};
    Vec3 steer = (desired - drone.velocity()) * (drone.profile().mass_kg * 3.5f * cfg.goal_weight);
    return steer.clamped(drone.profile().max_force * 0.85f);
}

void Swarm::update(float dt, const SimulationConfig& config) {
    hw_clock_s_ += dt;  // real frame time (not time-scaled), used only to age live Lighthouse poses
    if (config.state.is_paused) {
        // Never let the bridge keep streaming a stale commanded velocity while the simulator is frozen
        hw_mirrored_.clear();
        return;
    }

    float effective_dt = dt * config.state.time_scale;
    if (config.bridge.hil_cmd == HILFlightCommand::FLY) {
        hw_ground_poses_.clear();
    }
    if (hw_sync_timer_ > 0.0f) {
        hw_sync_timer_ = std::max(0.0f, hw_sync_timer_ - dt);
        if (hw_sync_timer_ <= 0.0f) {
            hw_ground_poses_.clear();
            hw_real_poses_.clear();
            hw_labels_.clear();
            hw_lh_ok_.clear();
            hw_vbats_.clear();
            hw_real_stamp_.clear();
            hw_real_vel_.clear();
            hw_cmd_vel_.clear();
            hw_mirrored_.clear();
        }
    }

    bool is_landing_mode = (config.bridge.hil_cmd != HILFlightCommand::FLY);
    if (!is_landing_mode) {
        total_sim_time_ += effective_dt;
        leader_transition_timer_ += effective_dt;
    }
    const_cast<SimulationConfig&>(config).state.current_time = total_sim_time_;

    tripod_is_leader_ = (config.virtual_obstacle.enabled && config.virtual_obstacle.is_leader);
    tripod_leader_pos_ = Vec3{config.virtual_obstacle.x, config.virtual_obstacle.y, config.virtual_obstacle.z};
    int leader_id = config.display.leader_drone_id;
    if (!drones_.empty()) {
        bool leader_exists = false;
        for (const auto& d : drones_) {
            if (d.id() == leader_id) { leader_exists = true; break; }
        }
        if (!leader_exists) {
            leader_id = drones_.front().id();
            const_cast<SimulationConfig&>(config).display.leader_drone_id = leader_id;
        }
    }
    int eff_leader_id = tripod_is_leader_ ? -99 : leader_id;

    if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
        int follower_count = 0;
        for (const auto& d : drones_) {
            if (d.id() != eff_leader_id) follower_count++;
        }
        if (eff_leader_id != active_leader_id_ ||
            config.flocking.formation_mode != active_formation_mode_ ||
            static_cast<int>(assigned_formation_slots_.size()) != follower_count) {
            reassign_formation_slots(eff_leader_id, config.flocking.formation_mode);
        }
    }

    int sub_steps = (effective_dt > 0.033f) ? 2 : 1;
    float sub_dt = effective_dt / static_cast<float>(sub_steps);

    for (int step = 0; step < sub_steps; ++step) {
        if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
            if (tripod_is_leader_) {
                waypoint_ = tripod_leader_pos_;
            } else {
                update_waypoint(sub_dt, config);
            }
        }

        active_incursions_ = 0;
        active_core_violations_ = 0;
        float step_peak_thrust = 1.0f;
        float step_accel_sq_sum = 0.0f;
        int airborne_count = 0;

        for (auto& drone : drones_) {
            drone.set_in_wake(false);
            drone.set_in_core(false);
            drone.set_local_wind_velocity(Vec3{0.0f, 0.0f, 0.0f});
            hw_mirrored_[drone.id()] = false;

            if (is_landing_mode) {
                if (config.bridge.hil_cmd == HILFlightCommand::ESTOP) {
                    Vec3 pos = drone.position();
                    drone.park_on_ground(Vec3{pos.x, 0.05f, pos.z}, std::min(1.0f, sub_dt * 12.0f));
                } else if (auto hw_it = hw_ground_poses_.find(drone.id()); hw_it != hw_ground_poses_.end()) {
                    drone.park_on_ground(hw_it->second, sub_dt);
                } else {
                    Vec3 pos = drone.position();
                    // Compute horizontal landing deconfliction so no drone ever lands on top of another
                    Vec3 sep_vel{0.0f, 0.0f, 0.0f};
                    bool blocked_below = false;
                    float my_rad = drone.profile().arm_length + drone.profile().prop_radius;
                    for (const auto& other : drones_) {
                        if (other.id() == drone.id()) continue;
                        float oth_rad = other.profile().arm_length + other.profile().prop_radius;
                        float r_sep = my_rad + oth_rad + 0.18f;
                        float dx = pos.x - other.position().x;
                        float dz = pos.z - other.position().z;
                        float d_xz = std::hypot(dx, dz);
                        if (d_xz < r_sep) {
                            float ang = (d_xz > 1e-4f) ? std::atan2(dz, dx) : (static_cast<float>(drone.id() * 11 + other.id() * 7) * 1.05f);
                            float urg = (r_sep - d_xz) / r_sep;
                            // Lighter/upper drone yields faster horizontally so it clears the lower drone's footprint
                            float yield_gain = (drone.profile().mass_kg < other.profile().mass_kg || pos.y > other.position().y + 0.04f) ? 0.65f : 0.35f;
                            sep_vel.x += std::cos(ang) * urg * yield_gain;
                            sep_vel.z += std::sin(ang) * urg * yield_gain;
                            if (pos.y > other.position().y + 0.06f && d_xz < r_sep * 0.85f) {
                                blocked_below = true;
                            }
                        }
                    }

                    if (pos.y > 0.056f || sep_vel.length_sq() > 1e-4f) {
                        Vec3 vel = drone.velocity();
                        float damp = std::max(0.0f, 1.0f - 5.0f * sub_dt);
                        vel.x = vel.x * damp + sep_vel.x;
                        vel.z = vel.z * damp + sep_vel.z;
                        float v_xz = std::hypot(vel.x, vel.z);
                        if (v_xz > 0.45f) {
                            vel.x *= (0.45f / v_xz);
                            vel.z *= (0.45f / v_xz);
                        }

                        if (pos.y > 0.056f) {
                            // Slow, safe powered descent (~0.16 m/s, pausing descent if still directly above another drone)
                            float target_vy = blocked_below ? -0.03f : std::clamp((0.05f - pos.y) * 0.55f, -0.18f, -0.05f);
                            vel.y = vel.y * 0.85f + target_vy * 0.15f;
                            // Keep motors spinning during the entire powered descent until physical touchdown!
                            drone.set_propeller_omega_rad_s(drone.profile().hover_omega_rad_s * 0.88f);
                            drone.spin_rotor_visual(sub_dt);
                        } else {
                            vel.y = 0.0f;
                            pos.y = 0.05f;
                            drone.set_propeller_omega_rad_s(drone.propeller_omega_rad_s() * std::max(0.0f, 1.0f - 6.0f * sub_dt));
                            drone.spin_rotor_visual(sub_dt);
                        }

                        pos += vel * sub_dt;
                        pos.x = std::clamp(pos.x, arena_.min_x() + 0.22f, arena_.max_x() - 0.22f);
                        pos.z = std::clamp(pos.z, arena_.min_z() + 0.22f, arena_.max_z() - 0.22f);
                        if (pos.y < 0.05f) pos.y = 0.05f;
                        drone.set_position(pos);
                        drone.set_velocity(vel);
                        drone.set_orientation(Quat{1.0f, 0.0f, 0.0f, 0.0f});
                        drone.set_reference_position(pos);
                    } else {
                        drone.park_on_ground(Vec3{pos.x, 0.05f, pos.z}, sub_dt);
                    }
                }
                continue;
            }

            if (auto hw_it = hw_ground_poses_.find(drone.id()); hw_it != hw_ground_poses_.end()) {
                drone.park_on_ground(hw_it->second, sub_dt);
                continue;
            }

            // Bridge still running its takeoff sequence (no go_to sent yet): keep the twin on its real drone, so it
            // does not fly ahead and leave a long straight go_to behind it when the sequence ends.
            if (config.bridge.hw_taking_off && has_hardware_real_pose(drone.id()) && hardware_lh_ok_for(drone.id())) {
                Vec3 p = hardware_real_pose_for(drone.id());
                drone.set_position(p);
                drone.set_velocity(Vec3{0.0f, 0.0f, 0.0f});
                drone.set_reference_position(p);
                continue;
            }

            // 0a. Mirror + stream mode: pin the twin to the real drone's latest Lighthouse pose and velocity, so
            // every control and avoidance term below is evaluated where the real drone actually is. The real air
            // flow acts on the real drone, so simulated wind, gusts and ground effect are skipped for this twin.
            const bool mirrored = config.bridge.mirror_stream && config.bridge.hardware_synced &&
                                  hardware_lh_ok_for(drone.id()) &&
                                  fresh_real_pose(drone.id(), config.bridge.mirror_pose_timeout_s);
            if (mirrored) {
                hw_mirrored_[drone.id()] = true;
                drone.set_position(hw_real_poses_.at(drone.id()));
                drone.set_velocity(hardware_real_velocity_for(drone.id()));
            }

            if (drone.is_crashed()) {
                drone.update_physics(sub_dt, arena_);
                continue;
            }

            // 0. Aerodynamic external wind gust disturbance (mass- and susceptibility-scaled: realistic accel across 27g..2kg)
            if (!mirrored && config.state.gust_timer > 0.0f) {
                Vec3 gust_f{config.state.gust_force_x, 0.0f, config.state.gust_force_z};
                float gust_scale = std::clamp(drone.profile().mass_kg * (0.40f + 2.50f * drone.profile().wind_susceptibility), 0.02f, 1.0f);
                drone.apply_force(gust_f * gust_scale);
            }

            // 1. Boundary soft wall forces (mass-normalized cushion acceleration)
            if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
                Vec3 f_boundary = arena_.compute_boundary_force(drone.position(), drone.velocity());
                drone.apply_force(f_boundary * (drone.profile().mass_kg * 0.55f));
            }

            // 1b. Obstacle Pillar Repulsion (Bonnefond & Simonin 2021, mass-normalized acceleration)
            if (config.obstacle.enabled) {
                float dx = drone.position().x - config.obstacle.x;
                float dz = drone.position().z - config.obstacle.z;
                float d_horiz = std::sqrt(dx * dx + dz * dz);
                float d_surf = d_horiz - config.obstacle.radius;
                if (d_horiz > 1e-4f && d_surf < config.obstacle.repulsion_dist) {
                    float factor = 1.0f - std::max(0.0f, d_surf) / config.obstacle.repulsion_dist;
                    float mag = config.obstacle.repulsion_strength * factor * factor * (drone.profile().mass_kg * 0.65f);
                    Vec3 f_obs{ (dx / d_horiz) * mag, 0.0f, (dz / d_horiz) * mag };
                    drone.apply_force(f_obs);
                }
            }

            // 1b2. Virtual Drone Obstacle (HEAVY_QUAD on a Tripod): hard tripod + frame clearance so real drones fly around it
            if (config.virtual_obstacle.enabled) {
                const auto& vo = config.virtual_obstacle;
                float dx = drone.position().x - vo.x;
                float dz = drone.position().z - vo.z;
                float d_horiz = std::sqrt(dx * dx + dz * dz);
                float body_radius = (drone.position().y <= vo.y + 0.35f) ? 0.34f : 0.22f;
                float safe_r = body_radius + std::max(0.25f, vo.clearance_m);
                if (d_horiz < safe_r) {
                    float nx = (d_horiz > 1e-4f) ? (dx / d_horiz) : std::cos(static_cast<float>(drone.id()) * 1.7f);
                    float nz = (d_horiz > 1e-4f) ? (dz / d_horiz) : std::sin(static_cast<float>(drone.id()) * 1.7f);
                    float factor = 1.0f - std::max(0.0f, d_horiz - body_radius) / std::max(0.10f, safe_r - body_radius);
                    factor = std::clamp(factor, 0.0f, 1.5f);
                    float mag = 22.0f * factor * factor * (drone.profile().mass_kg * 0.85f);
                    // Add gentle tangential swirl so drones smoothly curve around the tripod instead of stalling head-on
                    float tx = -nz;
                    float tz = nx;
                    Vec3 f_tripod{ (nx * mag + tx * mag * 0.28f), 0.0f, (nz * mag + tz * mag * 0.28f) };
                    drone.apply_force(f_tripod);
                }
            }

            // 1c. Cheeseman-Bennett Aerodynamic Ground Effect (IGE cushion near floor)
            float h_ground = drone.position().y;
            float r_rotor = drone.profile().visual_radius * 1.5f;
            if (!mirrored && h_ground > 0.03f && h_ground < r_rotor * 3.5f) {
                float ratio = r_rotor / (4.0f * h_ground);
                float ige_factor = std::clamp(ratio * ratio * 0.70f, 0.0f, 0.45f);
                float mg = drone.profile().mass_kg * 9.81f;
                drone.apply_force(Vec3{0.0f, mg * ige_factor, 0.0f});
            }

            // 2. Trajectory or Flocking Control Law
            if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
                // Close-Proximity Experimental Protocol (Scenario A: 1m Over/Under, Scenario B: 1m Side-by-Side)
                // Drones do NOT avoid being close; they follow straight reference trajectories and physically react to each other's wind.
                float h_lead = config.crossing_scenario.leader_altitude_m;
                float span = config.crossing_scenario.sweep_span_m;
                float v_sw = config.crossing_scenario.sweep_speed_mps;
                float period = (2.0f * span) / std::max(0.02f, v_sw);
                float t_cycle = std::fmod(total_sim_time_, 2.0f * period);
                float dir_sign = (t_cycle <= period) ? 1.0f : -1.0f;
                float z_ref = (t_cycle <= period) ? (-span + v_sw * t_cycle) : (span - v_sw * (t_cycle - period));

                if (drone.id() == 0) {
                    if (config.crossing_scenario.both_moving_cross) {
                        // Drone 0 flies in the OPPOSITE direction (-z_ref) so both robots actively cross each other at center!
                        float x0 = (config.crossing_scenario.mode == ScenarioMode::CROSSING_HORIZONTAL_PASS_1M) ?
                                   (-0.5f * config.crossing_scenario.delta_x_m) : 0.0f;
                        Vec3 ref_pos{x0, h_lead, -z_ref};
                        Vec3 ref_vel{0.0f, 0.0f, -v_sw * dir_sign};
                        drone.set_reference_position(ref_pos);
                        Vec3 pos_err = ref_pos - drone.position();
                        Vec3 vel_err = ref_vel - drone.velocity();
                        Vec3 f_pd = (pos_err * 14.0f + vel_err * 6.0f) * drone.profile().mass_kg;
                        drone.apply_force(f_pd.clamped(drone.profile().max_force));
                    } else {
                        // Drone 0 hovers at (0, 1.0m, 0) while Drone 1 passes close over/under/beside it
                        Vec3 ref_pos{0.0f, h_lead, 0.0f};
                        drone.set_reference_position(ref_pos);
                        Vec3 pos_err = ref_pos - drone.position();
                        Vec3 f_pd = (pos_err * 15.0f - drone.velocity() * 6.5f) * drone.profile().mass_kg;
                        drone.apply_force(f_pd.clamped(drone.profile().max_force));
                    }
                } else {
                    // Drone 1 sweeps along +z_ref
                    Vec3 ref_pos{0.0f, h_lead, z_ref};
                    if (config.crossing_scenario.mode == ScenarioMode::CROSSING_VERTICAL_CROSSING_1M) {
                        ref_pos = Vec3{0.0f, std::clamp(h_lead + config.crossing_scenario.delta_z_m, 0.15f, arena_.config().height - 0.1f), z_ref};
                    } else if (config.crossing_scenario.mode == ScenarioMode::CROSSING_HORIZONTAL_PASS_1M) {
                        float x1 = config.crossing_scenario.both_moving_cross ?
                                   (+0.5f * config.crossing_scenario.delta_x_m) : config.crossing_scenario.delta_x_m;
                        ref_pos = Vec3{x1, h_lead, z_ref};
                    }
                    drone.set_reference_position(ref_pos);

                    Vec3 ref_vel{0.0f, 0.0f, v_sw * dir_sign};
                    Vec3 pos_err = ref_pos - drone.position();
                    Vec3 vel_err = ref_vel - drone.velocity();
                    Vec3 f_pd = (pos_err * 14.0f + vel_err * 6.0f) * drone.profile().mass_kg;
                    drone.apply_force(f_pd.clamped(drone.profile().max_force));
                }
            } else {
                // Check if this drone has a custom Per-Drone Line Patrol assigned (like Scenario A/B lines on any drone)
                const DroneLinePatrol* active_lp = nullptr;
                for (const auto& lp : config.line_patrols) {
                    if (lp.active && lp.drone_id == drone.id()) {
                        active_lp = &lp;
                        break;
                    }
                }

                if (active_lp != nullptr) {
                    float span = std::max(0.15f, active_lp->span_m);
                    float v_sw = std::max(0.05f, active_lp->speed_mps);
                    float period = (2.0f * span) / v_sw;
                    float t_cycle = std::fmod(total_sim_time_, 2.0f * period);
                    float dir_sign = (t_cycle <= period) ? 1.0f : -1.0f;
                    float s_pos = (t_cycle <= period) ? (-span + v_sw * t_cycle) : (span - v_sw * (t_cycle - period));

                    float rad = active_lp->angle_deg * (3.14159265f / 180.0f);
                    float prad = active_lp->pitch_deg * (3.14159265f / 180.0f);
                    float cos_p = std::cos(prad);
                    float sin_p = std::sin(prad);
                    float dx_dir = std::sin(rad) * cos_p;
                    float dy_dir = sin_p;
                    float dz_dir = std::cos(rad) * cos_p;

                    float hx = arena_.config().width * 0.5f - 0.30f;
                    float hz = arena_.config().length * 0.5f - 0.30f;
                    float max_y = arena_.config().height - 0.18f;

                    Vec3 ref_pos{
                        std::clamp(active_lp->x + dx_dir * s_pos, -hx, hx),
                        std::clamp(active_lp->y + dy_dir * s_pos, 0.30f, max_y),
                        std::clamp(active_lp->z + dz_dir * s_pos, -hz, hz)
                    };
                    Vec3 ref_vel{ dx_dir * v_sw * dir_sign, dy_dir * v_sw * dir_sign, dz_dir * v_sw * dir_sign };
                    drone.set_reference_position(ref_pos);

                    Vec3 pos_err = ref_pos - drone.position();
                    Vec3 vel_err = ref_vel - drone.velocity();
                    Vec3 f_pd = (pos_err * 14.0f + vel_err * 6.0f) * drone.profile().mass_kg;
                    drone.apply_force(f_pd.clamped(drone.profile().max_force));
                } else {
                    // Interactive Swarm Mode (Escort Ring, V-Formation, Free Flocking, or Bonnefond VAT)
                    if (config.flocking.formation_mode == FormationMode::BONNEFOND_VAT) {
                        Vec3 f_vat = compute_bonnefond_vat(drone, config.flocking, eff_leader_id);
                        drone.apply_force(f_vat);
                    } else {
                        Vec3 f_sep = compute_separation(drone, config.flocking);
                        Vec3 f_ali = (config.flocking.formation_mode == FormationMode::FREE_FLOCKING) ?
                                     compute_alignment(drone, config.flocking) : Vec3{0, 0, 0};
                        Vec3 f_coh = (config.flocking.formation_mode == FormationMode::FREE_FLOCKING) ?
                                     compute_cohesion(drone, config.flocking) : Vec3{0, 0, 0};
                        Vec3 f_goal = compute_goal_seeking(drone, config.flocking, eff_leader_id);

                        drone.apply_force(f_sep);
                        drone.apply_force(f_ali);
                        drone.apply_force(f_coh);
                        drone.apply_force(f_goal);
                    }
                    drone.set_reference_position(drone.position());
                }
            }

            // 3. Explainable Aerodynamic Wind Interactions, Shear Torque & Heterogeneous Avoidance
            for (const auto& other : drones_) {
                if (drone.id() == other.id() || other.is_crashed()) continue;

                auto res = Aerodynamics::compute_interaction(other, drone, config.flocking);
                drone.add_local_wind_velocity(res.wind_velocity);

                if (res.is_inside_wake) {
                    drone.set_in_wake(true);
                    active_incursions_++;
                    float down_f = std::abs(res.physical_force.y);
                    float mg = drone.profile().mass_kg * 9.81f;
                    float demand = 1.0f + (down_f / (mg + 1e-4f));
                    if (demand > step_peak_thrust) step_peak_thrust = demand;
                }
                if (res.is_in_propeller_core) {
                    drone.set_in_core(true);
                    active_core_violations_++;
                    if (!mirrored) {
                        float r_tip_a = other.profile().arm_length + other.profile().prop_radius;
                        float r_tip_b = drone.profile().arm_length + drone.profile().prop_radius;
                        float d_xz = other.position().horizontal_dist_to(drone.position());
                        float dy_c = std::abs(drone.position().y - other.position().y);
                        if (d_xz < (r_tip_a + r_tip_b) * 0.78f && dy_c < 0.095f) {
                            drone.trigger_crash();
                            drone.set_angular_velocity(Vec3{9.0f, -6.5f, 4.0f});
                            Drone& other_mut = const_cast<Drone&>(other);
                            other_mut.trigger_crash();
                            other_mut.set_angular_velocity(Vec3{-9.0f, 6.5f, -4.0f});
                        }
                    }
                }

                // Apply physical wind force and 4-rotor shear torque in all modes
                // (not to a mirrored twin: the real air flow already acts on the real drone)
                if (!mirrored) {
                    drone.apply_force(res.physical_force);
                    drone.apply_torque(res.physical_torque);
                }

                // In fixed-trajectory PIR observation scenarios, avoidance is OFF so we measure raw disturbance
                if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
                    drone.apply_force(res.avoidance_force);
                }
            }

            // 3b. Virtual Heavy Quad on Tripod Aerodynamic Wake & Avoidance (when rotors are active)
            if (config.virtual_obstacle.enabled && config.virtual_obstacle.motors_on) {
                Drone virtual_heavy_quad(-1, DroneType::HEAVY_QUAD, Vec3{config.virtual_obstacle.x, config.virtual_obstacle.y, config.virtual_obstacle.z});
                float thr_scale = std::sqrt(std::clamp(config.virtual_obstacle.tripod_thrust, 0.0f, 38000.0f) / 20000.0f);
                virtual_heavy_quad.set_propeller_omega_rad_s(virtual_heavy_quad.profile().hover_omega_rad_s * thr_scale);
                auto res = Aerodynamics::compute_interaction(virtual_heavy_quad, drone, config.flocking);
                drone.add_local_wind_velocity(res.wind_velocity);
                if (res.is_inside_wake) {
                    drone.set_in_wake(true);
                    active_incursions_++;
                }
                if (res.is_in_propeller_core) {
                    drone.set_in_core(true);
                    active_core_violations_++;
                    if (!mirrored) {
                        float r_tip_rec = drone.profile().arm_length + drone.profile().prop_radius;
                        float d_xz = virtual_heavy_quad.position().horizontal_dist_to(drone.position());
                        float dy_c = std::abs(drone.position().y - virtual_heavy_quad.position().y);
                        if (d_xz < (0.30f + r_tip_rec) * 0.78f && dy_c < 0.11f) {
                            drone.trigger_crash();
                            drone.set_angular_velocity(Vec3{9.5f, 7.0f, -4.0f});
                        }
                    }
                }
                if (!mirrored) {
                    drone.apply_force(res.physical_force);
                    drone.apply_torque(res.physical_torque);
                }
                if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
                    drone.apply_force(res.avoidance_force);
                }
            }

            // 3c. Mirror + stream mode: commanded velocity for the real drone. The pending acceleration holds every
            // control, boundary, tripod-clearance and avoidance term (no simulated wind). With the VAT relaxation
            // controller a = (v_d - v) / TAU_CTRL, so v + a * TAU_CTRL is exactly the VAT desired velocity.
            if (mirrored) {
                float a_max = drone.profile().max_force / drone.profile().mass_kg;
                Vec3 v_cmd = drone.velocity() + drone.acceleration().clamped(a_max) * MIRROR_CMD_HORIZON_S;
                float v_xz = std::hypot(v_cmd.x, v_cmd.z);
                if (v_xz > MIRROR_MAX_SPEED_XZ) {
                    v_cmd.x *= MIRROR_MAX_SPEED_XZ / v_xz;
                    v_cmd.z *= MIRROR_MAX_SPEED_XZ / v_xz;
                }
                v_cmd.y = std::clamp(v_cmd.y, -MIRROR_MAX_SPEED_Y, MIRROR_MAX_SPEED_Y);
                hw_cmd_vel_[drone.id()] = v_cmd;
            }

            // 4. Update 6-DOF kinematics, attitude quaternion, and rotor omega
            drone.update_physics(sub_dt, arena_);

            // Floor-slam crash check (e.g. pushed into floor by HEAVY_QUAD downwash or high-speed impact)
            if (!mirrored && !drone.is_crashed() &&
                drone.position().y <= arena_.min_y() + 0.025f &&
                (drone.velocity().y < -0.30f || drone.is_in_wake())) {
                drone.trigger_crash();
            }

            // 4b. When paired with live Lighthouse hardware, pace digital twin cruise velocity to hardware limit
            // without pinning sim_pos to real_pos (so objectives, waypoints, and wake avoidance sliders move freely!)
            if (config.bridge.hardware_synced && !is_landing_mode &&
                has_hardware_real_pose(drone.id()) && hardware_lh_ok_for(drone.id())) {
                Vec3 v = drone.velocity();
                float v_xz = std::hypot(v.x, v.z);
                constexpr float MAX_HW_SPEED_XZ = 0.45f;
                if (v_xz > MAX_HW_SPEED_XZ && v_xz > 1e-4f) {
                    v.x *= (MAX_HW_SPEED_XZ / v_xz);
                    v.z *= (MAX_HW_SPEED_XZ / v_xz);
                }
                v.y = std::clamp(v.y, -0.30f, 0.30f);
                drone.set_velocity(v);
            }

            step_accel_sq_sum += drone.last_acceleration().length_sq();
            airborne_count++;

            // Stationary tripod anchor ONLY in fixed PIR Scenario A/B benchmark mode (never teleport in Interactive Swarm!)
            if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM &&
                config.leader.is_anchored && drone.id() == 0 && drone.type() == DroneType::HEAVY_QUAD) {
                Vec3 anchor_pos{0.0f, config.crossing_scenario.leader_altitude_m, 0.0f};
                drone.set_velocity(Vec3{0.0f, 0.0f, 0.0f});
                drone.set_position(anchor_pos);
                drone.set_orientation(Quat{1.0f, 0.0f, 0.0f, 0.0f});
            }
        }

        max_thrust_demand_ = max_thrust_demand_ * 0.88f + step_peak_thrust * 0.12f;

        if (active_incursions_ > 0) {
            cumulative_incursion_time_ += sub_dt;
        }
        if (active_core_violations_ > 0) {
            cumulative_core_violation_time_ += sub_dt;
        }
        if (!is_landing_mode && airborne_count > 0) {
            cumulative_control_effort_ += (step_accel_sq_sum / static_cast<float>(airborne_count)) * sub_dt;
        }
        const_cast<SimulationConfig&>(config).state.active_downwash_incursions = active_incursions_;
        const_cast<SimulationConfig&>(config).state.cumulative_incursion_time = cumulative_incursion_time_;

        if (config.state.gust_timer > 0.0f) {
            const_cast<SimulationConfig&>(config).state.gust_timer = std::max(0.0f, config.state.gust_timer - sub_dt);
        }
    }

    // Update Airflow Particles (including active Tripod HEAVY_QUAD when airborne/live)
    if (config.display.show_particles) {
        if (!is_landing_mode && config.virtual_obstacle.enabled && config.virtual_obstacle.motors_on) {
            std::vector<Drone> emitters = drones_;
            Drone virtual_heavy_quad(-1, DroneType::HEAVY_QUAD, Vec3{config.virtual_obstacle.x, config.virtual_obstacle.y, config.virtual_obstacle.z});
            float thr_scale = std::sqrt(std::clamp(config.virtual_obstacle.tripod_thrust, 0.0f, 38000.0f) / 20000.0f);
            virtual_heavy_quad.set_propeller_omega_rad_s(virtual_heavy_quad.profile().hover_omega_rad_s * thr_scale);
            emitters.push_back(virtual_heavy_quad);
            particles_.update(dt, emitters, arena_);
        } else {
            particles_.update(dt, drones_, arena_);
        }
    }

    // Record Telemetry History every ~0.08s
    history_timer_ += dt;
    if (history_timer_ >= 0.08f) {
        history_timer_ = 0.0f;
        speed_history_.push_back(average_speed());
        incursion_history_.push_back(active_incursions_);
        min_dist_history_.push_back(min_inter_drone_distance());
        polarization_history_.push_back(polarization());
        if (speed_history_.size() > MAX_HISTORY_SAMPLES) speed_history_.pop_front();
        if (incursion_history_.size() > MAX_HISTORY_SAMPLES) incursion_history_.pop_front();
        if (min_dist_history_.size() > MAX_HISTORY_SAMPLES) min_dist_history_.pop_front();
        if (polarization_history_.size() > MAX_HISTORY_SAMPLES) polarization_history_.pop_front();

        // If continuous recording is enabled in GUI, append to CSV
        if (config.state.is_recording_log && !config.state.active_log_filepath.empty()) {
            append_timeseries_csv(config.state.active_log_filepath, false);
        }
    }
}

float Swarm::average_speed() const {
    if (drones_.empty()) return 0.0f;
    float total = 0.0f;
    for (const auto& d : drones_) {
        total += d.velocity().length();
    }
    return total / static_cast<float>(drones_.size());
}

float Swarm::polarization() const {
    if (drones_.empty()) return 0.0f;
    Vec3 sum_dir{0.0f, 0.0f, 0.0f};
    int moving = 0;
    for (const auto& d : drones_) {
        float spd = d.velocity().length();
        if (spd > 0.02f) {
            sum_dir += d.velocity() / spd;
            moving++;
        }
    }
    if (moving == 0) return 0.0f;
    return std::clamp(sum_dir.length() / static_cast<float>(drones_.size()), 0.0f, 1.0f);
}

float Swarm::min_inter_drone_distance() const {
    if (drones_.size() < 2) return 5.0f;
    float min_d = 999.0f;
    for (size_t i = 0; i < drones_.size(); ++i) {
        for (size_t j = i + 1; j < drones_.size(); ++j) {
            float d = drones_[i].position().distance_to(drones_[j].position());
            if (d < min_d) {
                min_d = d;
            }
        }
    }
    return min_d;
}

float Swarm::mean_inter_drone_distance() const {
    if (drones_.size() < 2) return 0.0f;
    double total = 0.0;
    int pairs = 0;
    for (size_t i = 0; i < drones_.size(); ++i) {
        for (size_t j = i + 1; j < drones_.size(); ++j) {
            total += drones_[i].position().distance_to(drones_[j].position());
            pairs++;
        }
    }
    return (pairs > 0) ? static_cast<float>(total / pairs) : 0.0f;
}

float Swarm::max_inter_drone_distance() const {
    if (drones_.size() < 2) return 0.0f;
    float max_d = 0.0f;
    for (size_t i = 0; i < drones_.size(); ++i) {
        for (size_t j = i + 1; j < drones_.size(); ++j) {
            float d = drones_[i].position().distance_to(drones_[j].position());
            if (d > max_d) max_d = d;
        }
    }
    return max_d;
}

float Swarm::min_horiz_distance() const {
    if (drones_.size() < 2) return 5.0f;
    float min_d = 999.0f;
    for (size_t i = 0; i < drones_.size(); ++i) {
        for (size_t j = i + 1; j < drones_.size(); ++j) {
            float dx = drones_[i].position().x - drones_[j].position().x;
            float dz = drones_[i].position().z - drones_[j].position().z;
            float d = std::hypot(dx, dz);
            if (d < min_d) min_d = d;
        }
    }
    return min_d;
}

float Swarm::min_vert_distance() const {
    if (drones_.size() < 2) return 5.0f;
    float min_z = 999.0f;
    for (size_t i = 0; i < drones_.size(); ++i) {
        for (size_t j = i + 1; j < drones_.size(); ++j) {
            float dz = std::abs(drones_[i].position().y - drones_[j].position().y);
            if (dz < min_z) min_z = dz;
        }
    }
    return min_z;
}

bool Swarm::append_timeseries_csv(const std::string& filepath, bool write_header) const {
    std::ofstream file(filepath, write_header ? std::ios::trunc : std::ios::app);
    if (!file.is_open()) return false;

    if (write_header) {
        file << "t,drone_id,type,x,y,z,ref_x,ref_y,ref_z,vx,vy,vz,qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,prop_omega_rad_s,prop_rpm,wind_vx,wind_vy,wind_vz,pos_err_m,in_wake,real_x,real_y,real_z,sim_real_err_m,vbat,accel_mag_mps2,cmd_force_ratio,in_core,polarization,min_dist_m,min_dxy_m,mean_spread_m,hw_label,hw_lh_ok\n";
    }
    file << std::fixed << std::setprecision(4);

    float flock_pol = polarization();
    float flock_min_d = min_inter_drone_distance();
    float flock_min_dxy = min_horiz_distance();
    float flock_mean_spread = mean_inter_drone_distance();

    for (const auto& d : drones_) {
        const char* type_str = (d.type() == DroneType::HEAVY_QUAD) ? "HEAVY_QUAD" :
                               (d.type() == DroneType::BOLT)  ? "BOLT" : "CRAZYFLIE";
        const Quat& q = d.orientation();
        Vec3 eul = d.euler_deg();
        const Vec3& w = d.local_wind_velocity();
        const Vec3& ref = d.reference_position();
        float pos_err = d.position().distance_to(ref);
        bool has_real = has_hardware_real_pose(d.id());
        Vec3 rpos = has_real ? hardware_real_pose_for(d.id()) : Vec3{0.0f, 0.0f, 0.0f};
        float sr_err = has_real ? d.position().distance_to(rpos) : 0.0f;
        float vbat = hardware_vbat_for(d.id());

        // Export in standard ENU coordinates: X = sim.x, Y = sim.z (sweep axis), Z = sim.y (altitude)
        file << total_sim_time_ << ","
             << d.id() << ","
             << type_str << ","
             << d.position().x << "," << d.position().z << "," << d.position().y << ","
             << ref.x << "," << ref.z << "," << ref.y << ","
             << d.velocity().x << "," << d.velocity().z << "," << d.velocity().y << ","
             << q.w << "," << q.x << "," << q.y << "," << q.z << ","
             << eul.x << "," << eul.y << "," << eul.z << ","
             << d.propeller_omega_rad_s() << "," << d.propeller_rpm() << ","
             << w.x << "," << w.z << "," << w.y << ","
             << pos_err << ","
             << (d.is_in_wake() ? 1 : 0) << ","
             << rpos.x << "," << rpos.z << "," << rpos.y << ","
             << sr_err << "," << vbat << ","
             << d.last_acceleration().length() << ","
             << (d.last_acceleration().length() / 9.81f) << ","
             << (d.is_in_core() ? 1 : 0) << ","
             << flock_pol << ","
             << flock_min_d << ","
             << flock_min_dxy << ","
             << flock_mean_spread << ","
             << hardware_label_for(d.id()) << ","
             << (hardware_lh_ok_for(d.id()) ? 1 : 0) << "\n";
    }
    return true;
}

bool Swarm::export_csv(const std::string& filepath) const {
    return append_timeseries_csv(filepath, true);
}

} // namespace swarm
