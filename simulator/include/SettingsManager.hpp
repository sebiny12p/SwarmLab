#pragma once

#include <string>
#include "SimulationConfig.hpp"

namespace swarm {

class SettingsManager {
public:
    // Resolves default settings file path next to executable or fallback CWD.
    static std::string resolve_settings_path(const std::string& override_path = "");

    // Loads persisted settings into SimulationConfig if file exists (preserves defaults otherwise).
    static bool load(SimulationConfig& config, const std::string& path = "");

    // Persists tunable VAT gains, bridge settings, default arena/fleet, and UI prefs to JSON.
    static bool save(const SimulationConfig& config, const std::string& path = "");

    // Restores factory calibrated defaults for settings-controlled fields.
    static void reset_defaults(SimulationConfig& config);
};

} // namespace swarm
