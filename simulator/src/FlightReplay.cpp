#include "FlightReplay.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <unordered_map>

namespace swarm {

namespace {
DroneType parse_replay_type(const std::string& s) {
    if (s == "HEAVY_QUAD" || s == "heavy_quad") return DroneType::HEAVY_QUAD;
    if (s == "BOLT"  || s == "bolt")  return DroneType::BOLT;
    return DroneType::CRAZYFLIE;
}

std::vector<std::string> split_csv_line(const std::string& line) {
    std::vector<std::string> cols;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        if (!item.empty() && item.back() == '\r') item.pop_back();
        cols.push_back(item);
    }
    return cols;
}

float parse_float(const std::vector<std::string>& cols, int idx, float fallback = 0.0f) {
    if (idx < 0 || idx >= static_cast<int>(cols.size()) || cols[idx].empty()) return fallback;
    try {
        return std::stof(cols[idx]);
    } catch (...) {
        return fallback;
    }
}
} // namespace

std::vector<std::string> FlightReplayPlayer::discover_csv_files(const std::string& app_dir) {
    std::vector<std::string> out;
    namespace fs = std::filesystem;

    auto scan_dir = [&](const std::string& dir) {
        std::error_code ec;
        if (!fs::exists(dir, ec) || !fs::is_directory(dir, ec)) return;
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file()) continue;
            if (entry.path().extension() != ".csv") continue;
            std::string fname = entry.path().filename().string();
            if (fname.find("summary") != std::string::npos) continue;
            // Verify header has time-series schema (starts with t,drone_id,type)
            std::ifstream f(entry.path());
            std::string hdr;
            if (std::getline(f, hdr) && hdr.rfind("t,drone_id,type", 0) == 0) {
                out.push_back(entry.path().generic_string());
            }
        }
    };

    if (!app_dir.empty()) {
        fs::path ad(app_dir);
        scan_dir((ad / "exports").generic_string());
        scan_dir((ad / "../exports").generic_string());
        scan_dir((ad / "../../experiments/data").generic_string());
    }
    scan_dir("exports");
    scan_dir("../exports");
    scan_dir("../../exports");
    scan_dir("simulator/build/exports");
    scan_dir(".");
    scan_dir("experiments/data");
    scan_dir("../experiments/data");
    scan_dir("../../experiments/data");

    // Deduplicate by canonical path while keeping clean relative paths
    std::vector<std::string> dedup;
    std::unordered_map<std::string, bool> seen;
    for (const auto& p : out) {
        std::error_code ec;
        std::string key = fs::weakly_canonical(p, ec).generic_string();
        if (key.empty()) key = p;
        if (!seen[key]) {
            seen[key] = true;
            dedup.push_back(p);
        }
    }

    auto rank_of = [](const std::string& p) -> int {
        std::string fn = fs::path(p).filename().string();
        if (p.find("experiments/") == std::string::npos) return 0; // User exports / recordings first
        if (fn.rfind("vat_", 0) == 0) return 1;                   // Multi-drone VAT flocking runs
        return 2;                                                 // PIR 2-drone crossing benchmarks
    };

    std::sort(dedup.begin(), dedup.end(), [&](const std::string& a, const std::string& b) {
        int ra = rank_of(a), rb = rank_of(b);
        if (ra != rb) return ra < rb;
        if (ra == 0) return fs::path(a).filename().string() > fs::path(b).filename().string(); // Newest timestamp first
        return fs::path(a).filename().string() < fs::path(b).filename().string();
    });
    return dedup;
}

void FlightReplayPlayer::clear() {
    filepath_.clear();
    start_time_ = 0.0f;
    duration_ = 0.0f;
    frames_.clear();
}

bool FlightReplayPlayer::load_csv(const std::string& filepath) {
    std::ifstream f(filepath);
    if (!f.is_open()) return false;

    std::string hdr_line;
    if (!std::getline(f, hdr_line)) return false;
    auto hdr = split_csv_line(hdr_line);

    std::unordered_map<std::string, int> col_idx;
    for (size_t i = 0; i < hdr.size(); ++i) {
        col_idx[hdr[i]] = static_cast<int>(i);
    }
    auto idx_of = [&](const char* name) -> int {
        auto it = col_idx.find(name);
        return (it != col_idx.end()) ? it->second : -1;
    };

    int i_t     = idx_of("t");
    int i_id    = idx_of("drone_id");
    int i_type  = idx_of("type");
    int i_x     = idx_of("x");
    int i_y     = idx_of("y");
    int i_z     = idx_of("z");
    if (i_t < 0 || i_id < 0 || i_x < 0 || i_y < 0 || i_z < 0) return false;

    int i_rx    = idx_of("ref_x");
    int i_ry    = idx_of("ref_y");
    int i_rz    = idx_of("ref_z");
    int i_vx    = idx_of("vx");
    int i_vy    = idx_of("vy");
    int i_vz    = idx_of("vz");
    int i_qw    = idx_of("qw");
    int i_qx    = idx_of("qx");
    int i_qy    = idx_of("qy");
    int i_qz    = idx_of("qz");
    int i_omega = idx_of("prop_omega_rad_s");
    int i_wx    = idx_of("wind_vx");
    int i_wy    = idx_of("wind_vy");
    int i_wz    = idx_of("wind_vz");
    int i_wake  = idx_of("in_wake");
    int i_core  = idx_of("in_core");
    int i_rlx   = idx_of("real_x");
    int i_rly   = idx_of("real_y");
    int i_rlz   = idx_of("real_z");

    // Bucket by rounded millisecond timestamp so multi-drone rows share one ReplayFrame
    std::map<long long, ReplayFrame> grouped;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        auto cols = split_csv_line(line);
        if (cols.size() < 6) continue;

        ReplaySample s;
        s.t = parse_float(cols, i_t);
        s.drone_id = static_cast<int>(parse_float(cols, i_id));
        s.type = (i_type >= 0 && i_type < static_cast<int>(cols.size())) ? parse_replay_type(cols[i_type]) : DroneType::CRAZYFLIE;

        // Exported CSV uses ENU (X=sim.x, Y=sim.z, Z=sim.y)
        s.pos = Vec3{ parse_float(cols, i_x), parse_float(cols, i_z), parse_float(cols, i_y) };
        s.ref_pos = (i_rx >= 0 && i_ry >= 0 && i_rz >= 0)
            ? Vec3{ parse_float(cols, i_rx), parse_float(cols, i_rz), parse_float(cols, i_ry) }
            : s.pos;
        s.vel = Vec3{ parse_float(cols, i_vx), parse_float(cols, i_vz), parse_float(cols, i_vy) };
        s.quat = Quat{
            parse_float(cols, i_qw, 1.0f),
            parse_float(cols, i_qx, 0.0f),
            parse_float(cols, i_qy, 0.0f),
            parse_float(cols, i_qz, 0.0f)
        }.normalized();
        s.prop_omega = parse_float(cols, i_omega, 0.0f);
        s.wind = Vec3{ parse_float(cols, i_wx), parse_float(cols, i_wz), parse_float(cols, i_wy) };
        s.in_wake = (parse_float(cols, i_wake) > 0.5f);
        s.in_core = (parse_float(cols, i_core) > 0.5f);

        if (i_rlx >= 0 && i_rly >= 0 && i_rlz >= 0) {
            Vec3 rp{ parse_float(cols, i_rlx), parse_float(cols, i_rlz), parse_float(cols, i_rly) };
            if (rp.length_sq() > 1e-6f) {
                s.has_real_pose = true;
                s.real_pos = rp;
            }
        }

        long long key = static_cast<long long>(std::llround(s.t * 1000.0f));
        auto& frame = grouped[key];
        frame.t = s.t;
        frame.samples.push_back(s);
    }

    if (grouped.empty()) return false;

    clear();
    filepath_ = filepath;
    frames_.reserve(grouped.size());
    for (auto& kv : grouped) {
        frames_.push_back(std::move(kv.second));
    }
    start_time_ = frames_.front().t;
    duration_ = std::max(0.0f, frames_.back().t - start_time_);
    return true;
}

void FlightReplayPlayer::apply_at_time(float rel_t, Swarm& swarm, SimulationConfig& config) const {
    if (frames_.empty()) return;

    float target_t = start_time_ + std::clamp(rel_t, 0.0f, duration_);
    auto it = std::lower_bound(frames_.begin(), frames_.end(), target_t,
        [](const ReplayFrame& fr, float val) { return fr.t < val; });

    const ReplayFrame* f0 = &frames_.front();
    const ReplayFrame* f1 = &frames_.back();
    float alpha = 0.0f;

    if (it == frames_.begin()) {
        f0 = f1 = &frames_.front();
    } else if (it == frames_.end()) {
        f0 = f1 = &frames_.back();
    } else {
        f1 = &(*it);
        f0 = &(*(it - 1));
        float span = f1->t - f0->t;
        alpha = (span > 1e-5f) ? std::clamp((target_t - f0->t) / span, 0.0f, 1.0f) : 0.0f;
    }

    // Rebuild Swarm::drones() cleanly if drone IDs/types don't match the replay frame
    auto& drones = swarm.drones();
    bool matches = (drones.size() == f0->samples.size());
    if (matches) {
        for (size_t i = 0; i < drones.size(); ++i) {
            if (drones[i].id() != f0->samples[i].drone_id || drones[i].type() != f0->samples[i].type) {
                matches = false;
                break;
            }
        }
    }
    if (!matches) {
        drones.clear();
        for (const auto& s : f0->samples) {
            drones.emplace_back(s.drone_id, s.type, s.pos, s.vel);
        }
    }

    std::unordered_map<int, const ReplaySample*> s1_by_id;
    for (const auto& s1 : f1->samples) {
        s1_by_id[s1.drone_id] = &s1;
    }

    int wake_cnt = 0;
    for (size_t i = 0; i < f0->samples.size(); ++i) {
        const auto& s0 = f0->samples[i];
        const ReplaySample* s1 = s1_by_id.count(s0.drone_id) ? s1_by_id[s0.drone_id] : &s0;
        Drone& d = drones[i];

        Vec3 p = s0.pos * (1.0f - alpha) + s1->pos * alpha;
        Vec3 rp = s0.ref_pos * (1.0f - alpha) + s1->ref_pos * alpha;
        Vec3 v = s0.vel * (1.0f - alpha) + s1->vel * alpha;
        Vec3 w = s0.wind * (1.0f - alpha) + s1->wind * alpha;
        Quat q0 = s0.quat;
        Quat q1 = s1->quat;
        if (q0.w * q1.w + q0.x * q1.x + q0.y * q1.y + q0.z * q1.z < 0.0f) {
            q1 = Quat{-q1.w, -q1.x, -q1.y, -q1.z};
        }
        Quat q{
            q0.w * (1.0f - alpha) + q1.w * alpha,
            q0.x * (1.0f - alpha) + q1.x * alpha,
            q0.y * (1.0f - alpha) + q1.y * alpha,
            q0.z * (1.0f - alpha) + q1.z * alpha
        };
        float omega = s0.prop_omega * (1.0f - alpha) + s1->prop_omega * alpha;

        d.set_position(p);
        d.set_reference_position(rp);
        d.set_velocity(v);
        d.set_orientation(q);
        d.set_propeller_omega_rad_s(omega);
        d.spin_rotor_visual(0.016f);
        d.set_local_wind_velocity(w);
        bool in_w = (alpha < 0.5f) ? s0.in_wake : s1->in_wake;
        bool in_c = (alpha < 0.5f) ? s0.in_core : s1->in_core;
        d.set_in_wake(in_w);
        d.set_in_core(in_c);
        if (in_w) wake_cnt++;

        if (s0.has_real_pose) {
            Vec3 r_p = s0.real_pos * (1.0f - alpha) + (s1->has_real_pose ? s1->real_pos : s0.real_pos) * alpha;
            swarm.set_replay_hardware_pose(d.id(), r_p);
        }
    }
    config.state.active_downwash_incursions = wake_cnt;
    config.state.current_time = target_t;
}

} // namespace swarm
