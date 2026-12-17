#include "SettingsManager.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <regex>

namespace swarm {

namespace {
bool extract_float(const std::string& json, const char* key, float& out) {
    std::regex re(std::string("\"") + key + "\"\\s*:\\s*([-+]?[0-9]*\\.?[0-9]+)");
    std::smatch m;
    if (std::regex_search(json, m, re)) {
        out = std::stof(m[1].str());
        return true;
    }
    return false;
}

bool extract_int(const std::string& json, const char* key, int& out) {
    std::regex re(std::string("\"") + key + "\"\\s*:\\s*([-+]?[0-9]+)");
    std::smatch m;
    if (std::regex_search(json, m, re)) {
        out = std::stoi(m[1].str());
        return true;
    }
    return false;
}

bool extract_bool(const std::string& json, const char* key, bool& out) {
    std::regex re(std::string("\"") + key + "\"\\s*:\\s*(true|false)");
    std::smatch m;
    if (std::regex_search(json, m, re)) {
        out = (m[1].str() == "true");
        return true;
    }
    return false;
}

bool extract_string(const std::string& json, const char* key, std::string& out) {
    std::regex re(std::string("\"") + key + "\"\\s*:\\s*\"([^\"]*)\"");
    std::smatch m;
    if (std::regex_search(json, m, re)) {
        out = m[1].str();
        return true;
    }
    return false;
}
} // namespace

std::string SettingsManager::resolve_settings_path(const std::string& override_path) {
    if (!override_path.empty()) return override_path;
    return "swarmlab_settings.json";
}

bool SettingsManager::load(SimulationConfig& config, const std::string& path) {
    std::string target = resolve_settings_path(path);
    std::ifstream in(target);
    if (!in.is_open()) return false;

    std::string json((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (json.empty()) return false;

    extract_float(json, "vat_v_flock", config.flocking.vat_v_flock);
    extract_float(json, "vat_r0_att", config.flocking.vat_r0_att);
    extract_float(json, "vat_p_att", config.flocking.vat_p_att);
    extract_float(json, "vat_c_frict", config.flocking.vat_c_frict);
    extract_float(json, "vat_v_frict", config.flocking.vat_v_frict);
    extract_float(json, "vat_acc_frict", config.flocking.vat_acc_frict);
    extract_float(json, "vat_r0_frict", config.flocking.vat_r0_frict);
    extract_float(json, "envelope_scale", config.flocking.envelope_scale);
    extract_float(json, "aerodynamic_avoidance_weight", config.flocking.aerodynamic_avoidance_weight);

    extract_float(json, "anchor_height", config.leader.anchor_height);
    extract_float(json, "leader_altitude_m", config.crossing_scenario.leader_altitude_m);
    extract_float(json, "sweep_span_m", config.crossing_scenario.sweep_span_m);

    extract_string(json, "bridge_target_ip", config.bridge.target_ip);
    extract_int(json, "bridge_target_port", config.bridge.target_port);
    extract_int(json, "bridge_feedback_port", config.bridge.feedback_port);
    extract_float(json, "bridge_rate_hz", config.bridge.broadcast_rate_hz);

    bool inria_default = (config.arena.cage_preset == CagePreset::MOTION_CAPTURE_CAGE);
    if (extract_bool(json, "default_inria_cage", inria_default)) {
        if (inria_default) {
            config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
            config.arena.width = 4.6f;
            config.arena.length = 3.46f;
            config.arena.height = 1.9f;
        } else {
            config.arena.cage_preset = CagePreset::STANDARD_ROOM;
            config.arena.width = 3.0f;
            config.arena.length = 3.0f;
            config.arena.height = 3.0f;
        }
    }

    extract_bool(json, "skip_opening_animation", config.display.skip_opening_animation);
    extract_bool(json, "show_particles", config.display.show_particles);
    extract_bool(json, "show_trajectories", config.display.show_trajectories);
    extract_bool(json, "camera_orbit_auto", config.display.camera_orbit_auto);
    extract_float(json, "ui_scale", config.display.ui_scale);
    config.display.ui_scale = std::clamp(config.display.ui_scale, 0.85f, 1.65f);
    extract_bool(json, "auto_record_on_launch", config.display.auto_record_on_launch);
    return true;
}

bool SettingsManager::save(const SimulationConfig& config, const std::string& path) {
    std::string target = resolve_settings_path(path);
    std::filesystem::path p(target);
    if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());
    }

    std::ofstream out(target, std::ios::trunc);
    if (!out.is_open()) return false;

    out << std::fixed << std::setprecision(4);
    out << "{\n"
        << "  \"vat_v_flock\": " << config.flocking.vat_v_flock << ",\n"
        << "  \"vat_r0_att\": " << config.flocking.vat_r0_att << ",\n"
        << "  \"vat_p_att\": " << config.flocking.vat_p_att << ",\n"
        << "  \"vat_c_frict\": " << config.flocking.vat_c_frict << ",\n"
        << "  \"vat_v_frict\": " << config.flocking.vat_v_frict << ",\n"
        << "  \"vat_acc_frict\": " << config.flocking.vat_acc_frict << ",\n"
        << "  \"vat_r0_frict\": " << config.flocking.vat_r0_frict << ",\n"
        << "  \"envelope_scale\": " << config.flocking.envelope_scale << ",\n"
        << "  \"aerodynamic_avoidance_weight\": " << config.flocking.aerodynamic_avoidance_weight << ",\n"
        << "  \"anchor_height\": " << config.leader.anchor_height << ",\n"
        << "  \"leader_altitude_m\": " << config.crossing_scenario.leader_altitude_m << ",\n"
        << "  \"sweep_span_m\": " << config.crossing_scenario.sweep_span_m << ",\n"
        << "  \"bridge_target_ip\": \"" << config.bridge.target_ip << "\",\n"
        << "  \"bridge_target_port\": " << config.bridge.target_port << ",\n"
        << "  \"bridge_feedback_port\": " << config.bridge.feedback_port << ",\n"
        << "  \"bridge_rate_hz\": " << config.bridge.broadcast_rate_hz << ",\n"
        << "  \"default_inria_cage\": " << ((config.arena.cage_preset == CagePreset::MOTION_CAPTURE_CAGE) ? "true" : "false") << ",\n"
        << "  \"skip_opening_animation\": " << (config.display.skip_opening_animation ? "true" : "false") << ",\n"
        << "  \"show_particles\": " << (config.display.show_particles ? "true" : "false") << ",\n"
        << "  \"show_trajectories\": " << (config.display.show_trajectories ? "true" : "false") << ",\n"
        << "  \"camera_orbit_auto\": " << (config.display.camera_orbit_auto ? "true" : "false") << ",\n"
        << "  \"auto_record_on_launch\": " << (config.display.auto_record_on_launch ? "true" : "false") << ",\n"
        << "  \"ui_scale\": " << config.display.ui_scale << "\n"
        << "}\n";
    return true;
}

void SettingsManager::reset_defaults(SimulationConfig& config) {
    FlockingConfig def_flocking;
    def_flocking.aerodynamic_avoidance_weight = 4.5f;
    def_flocking.separation_weight = 2.5f;
    def_flocking.formation_mode = config.flocking.formation_mode;
    config.flocking = def_flocking;

    config.leader.anchor_height = 1.0f;
    config.crossing_scenario.leader_altitude_m = 1.0f;
    config.crossing_scenario.sweep_span_m = 1.15f;

    config.bridge.target_ip = "127.0.0.1";
    config.bridge.target_port = 9090;
    config.bridge.feedback_port = 9091;
    config.bridge.broadcast_rate_hz = 30.0f;

    config.display.skip_opening_animation = false;
    config.display.show_particles = true;
    config.display.show_trajectories = true;
    config.display.camera_orbit_auto = false;
}

} // namespace swarm
