#pragma once

#include <string>
#include "SimulationConfig.hpp"

namespace swarm {

class MissionManager {
public:
    static std::string default_mission_path();
    static bool save_mission(const SimulationConfig& config, const std::string& filepath);
    static bool load_mission(SimulationConfig& config, const std::string& filepath);
};

} // namespace swarm
