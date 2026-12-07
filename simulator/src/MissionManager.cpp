#include "MissionManager.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>

namespace swarm {
namespace {

bool find_json_float(const std::string& s, const char* key, float& out) {
    std::string pat = std::string("\"") + key + "\":";
    size_t p = s.find(pat);
    if (p == std::string::npos) return false;
    p += pat.size();
    while (p < s.size() && (s[p] == ' ' || s[p] == '\t')) ++p;
    try {
        size_t consumed = 0;
        out = std::stof(s.substr(p), &consumed);
        return consumed > 0;
    } catch (...) {
        return false;
    }
}

bool find_json_int(const std::string& s, const char* key, int& out) {
    float f = 0.0f;
    if (!find_json_float(s, key, f)) return false;
    out = static_cast<int>(std::lround(f));
    return true;
}

bool find_json_bool(const std::string& s, const char* key, bool& out) {
    std::string pat = std::string("\"") + key + "\":";
    size_t p = s.find(pat);
    if (p == std::string::npos) return false;
    p += pat.size();
    while (p < s.size() && (s[p] == ' ' || s[p] == '\t')) ++p;
    if (s.compare(p, 4, "true") == 0 || (p < s.size() && s[p] == '1')) {
        out = true;
        return true;
    }
    if (s.compare(p, 5, "false") == 0 || (p < s.size() && s[p] == '0')) {
        out = false;
        return true;
    }
    return false;
}

} // anonymous namespace

std::string MissionManager::default_mission_path() {
    namespace fs = std::filesystem;
    fs::path dir("missions");
    std::error_code ec;
    fs::create_directories(dir, ec);
    return (dir / "custom_mission.json").string();
}

bool MissionManager::save_mission(const SimulationConfig& config, const std::string& filepath) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path p(filepath);
    if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec);

    std::ofstream f(filepath, std::ios::trunc);
    if (!f.is_open()) return false;

    f << std::fixed << std::setprecision(4);
    f << "{\n";
    f << "  \"arena_preset\": " << static_cast<int>(config.arena.cage_preset) << ",\n";
    f << "  \"arena_w\": " << config.arena.width << ",\n";
    f << "  \"arena_l\": " << config.arena.length << ",\n";
    f << "  \"arena_h\": " << config.arena.height << ",\n";
    f << "  \"formation_mode\": " << static_cast<int>(config.flocking.formation_mode) << ",\n";
    f << "  \"use_hetero\": " << (config.flocking.use_heterogeneous_avoidance ? "true" : "false") << ",\n";
    f << "  \"avoid_weight\": " << config.flocking.aerodynamic_avoidance_weight << ",\n";
    f << "  \"envelope_scale\": " << config.flocking.envelope_scale << ",\n";
    f << "  \"waypoint_mode\": " << static_cast<int>(config.display.waypoint_mode) << ",\n";
    f << "  \"rth_land\": " << (config.bridge.return_to_home_land ? "true" : "false") << ",\n";
    f << "  \"pillar_enabled\": " << (config.obstacle.enabled ? "true" : "false") << ",\n";
    f << "  \"pillar_range\": " << config.obstacle.repulsion_dist << ",\n";
    f << "  \"tripod_enabled\": " << (config.virtual_obstacle.enabled ? "true" : "false") << ",\n";
    f << "  \"tripod_leader\": " << (config.virtual_obstacle.is_leader ? "true" : "false") << ",\n";
    f << "  \"tripod_motors\": " << (config.virtual_obstacle.motors_on ? "true" : "false") << ",\n";
    f << "  \"tripod_x\": " << config.virtual_obstacle.x << ",\n";
    f << "  \"tripod_y\": " << config.virtual_obstacle.y << ",\n";
    f << "  \"tripod_z\": " << config.virtual_obstacle.z << ",\n";
    f << "  \"tripod_clearance\": " << config.virtual_obstacle.clearance_m << ",\n";
    f << "  \"tripod_thrust\": " << config.virtual_obstacle.tripod_thrust << ",\n";
    f << "  \"line_patrols\": [\n";
    bool first = true;
    for (const auto& lp : config.line_patrols) {
        if (!lp.active) continue;
        if (!first) f << ",\n";
        first = false;
        f << "    {\"id\":" << lp.drone_id
          << ",\"x\":" << lp.x
          << ",\"y\":" << lp.y
          << ",\"z\":" << lp.z
          << ",\"ang\":" << lp.angle_deg
          << ",\"pitch\":" << lp.pitch_deg
          << ",\"span\":" << lp.span_m
          << ",\"spd\":" << lp.speed_mps << "}";
    }
    f << "\n  ]\n";
    f << "}\n";
    return true;
}

bool MissionManager::load_mission(SimulationConfig& config, const std::string& filepath) {
    std::ifstream f(filepath);
    if (!f.is_open()) return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    std::string content = ss.str();
    if (content.empty()) return false;

    int iv = 0;
    if (find_json_int(content, "arena_preset", iv)) config.arena.cage_preset = static_cast<CagePreset>(std::clamp(iv, 0, 1));
    find_json_float(content, "arena_w", config.arena.width);
    find_json_float(content, "arena_l", config.arena.length);
    find_json_float(content, "arena_h", config.arena.height);
    if (find_json_int(content, "formation_mode", iv)) config.flocking.formation_mode = static_cast<FormationMode>(std::clamp(iv, 0, 3));
    find_json_bool(content, "use_hetero", config.flocking.use_heterogeneous_avoidance);
    find_json_float(content, "avoid_weight", config.flocking.aerodynamic_avoidance_weight);
    find_json_float(content, "envelope_scale", config.flocking.envelope_scale);
    if (find_json_int(content, "waypoint_mode", iv)) config.display.waypoint_mode = static_cast<WaypointMode>(std::clamp(iv, 0, 3));
    find_json_bool(content, "rth_land", config.bridge.return_to_home_land);
    find_json_bool(content, "pillar_enabled", config.obstacle.enabled);
    find_json_float(content, "pillar_range", config.obstacle.repulsion_dist);
    find_json_bool(content, "tripod_enabled", config.virtual_obstacle.enabled);
    find_json_bool(content, "tripod_leader", config.virtual_obstacle.is_leader);
    find_json_bool(content, "tripod_motors", config.virtual_obstacle.motors_on);
    find_json_float(content, "tripod_x", config.virtual_obstacle.x);
    find_json_float(content, "tripod_y", config.virtual_obstacle.y);
    find_json_float(content, "tripod_z", config.virtual_obstacle.z);
    find_json_float(content, "tripod_clearance", config.virtual_obstacle.clearance_m);
    find_json_float(content, "tripod_thrust", config.virtual_obstacle.tripod_thrust);

    config.line_patrols.clear();
    size_t lp_key = content.find("\"line_patrols\"");
    if (lp_key != std::string::npos) {
        size_t arr_s = content.find('[', lp_key);
        size_t arr_e = (arr_s != std::string::npos) ? content.find(']', arr_s) : std::string::npos;
        if (arr_s != std::string::npos && arr_e != std::string::npos) {
            size_t pos = arr_s + 1;
            while (pos < arr_e) {
                size_t o_s = content.find('{', pos);
                if (o_s == std::string::npos || o_s > arr_e) break;
                size_t o_e = content.find('}', o_s);
                if (o_e == std::string::npos || o_e > arr_e) break;
                std::string obj = content.substr(o_s, o_e - o_s + 1);
                DroneLinePatrol lp;
                lp.active = true;
                if (find_json_int(obj, "id", lp.drone_id)) {
                    find_json_float(obj, "x", lp.x);
                    find_json_float(obj, "y", lp.y);
                    find_json_float(obj, "z", lp.z);
                    find_json_float(obj, "ang", lp.angle_deg);
                    find_json_float(obj, "pitch", lp.pitch_deg);
                    find_json_float(obj, "span", lp.span_m);
                    find_json_float(obj, "spd", lp.speed_mps);
                    config.line_patrols.push_back(lp);
                }
                pos = o_e + 1;
            }
        }
    }
    return true;
}

} // namespace swarm
